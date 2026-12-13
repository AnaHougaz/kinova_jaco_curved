import _path  # noqa: F401
import argparse
import json
import sys
import time
from dataclasses import asdict
from pathlib import Path
from typing import Optional, Tuple

import numpy as np
import torch

import config as cfg
from core.nbv_decision import NBVController
from core.pointcloud_3d import load_hand_eye_matrix, rotation_matrix_to_quaternion_xyzw
from core.run_active_perception import (
    MedicationOcrRunner,
    detect_objects,
    load_detector_from_checkpoint,
    save_annotated_2d,
)

try:
    import rospy
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Image as RosImage
    import tf2_ros
except ImportError as exc:
    raise RuntimeError(
        "rospy/tf2_ros não encontrados. Rode 'source /opt/ros/<distro>/setup.bash' antes de executar."
    ) from exc


def ros_image_to_numpy(msg: RosImage) -> np.ndarray:
    """Converte sensor_msgs/Image para NumPy sem depender de cv_bridge."""
    enc = msg.encoding.lower()
    h, w = msg.height, msg.width

    if enc in ("rgb8", "bgr8"):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3))
        return arr[:, :, ::-1].copy() if enc == "bgr8" else arr.copy()
    if enc in ("rgba8", "bgra8"):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 4))
        return arr[:, :, [2, 1, 0]].copy() if enc == "bgra8" else arr[:, :, :3].copy()
    if enc in ("mono8", "8uc1"):
        gray = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w))
        return np.stack([gray, gray, gray], axis=-1)
    if enc in ("16uc1", "mono16"):
        return np.frombuffer(msg.data, dtype=np.uint16).reshape((h, w)).astype(np.float32) / 1000.0
    if enc == "32fc1":
        return np.frombuffer(msg.data, dtype=np.float32).reshape((h, w)).copy()

    raise ValueError(f"Encoding ROS Image não suportado: {msg.encoding}")


def quat_to_matrix_4x4(tx: float, ty: float, tz: float, qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    T = np.eye(4, dtype=np.float32)
    T[0, 3], T[1, 3], T[2, 3] = tx, ty, tz
    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz
    T[:3, :3] = np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float32,
    )
    return T


class GazeboNBVRunner:
    def __init__(
        self,
        weights_path: Path,
        rgb_topic: str,
        depth_topic: str,
        base_frame: str,
        camera_frame: str,
        ee_frame: str,
        move_group_name: str,
        dry_run: bool = False,
        use_wbf: bool = False,
    ) -> None:
        self.rgb_topic = rgb_topic
        self.depth_topic = depth_topic
        self.base_frame = base_frame
        self.camera_frame = camera_frame
        self.ee_frame = ee_frame
        self.dry_run = dry_run
        self.use_wbf = use_wbf

        self.latest_rgb: Optional[np.ndarray] = None
        self.latest_depth: Optional[np.ndarray] = None

        self.device = torch.device(cfg.DEVICE if (cfg.DEVICE == "cuda" and torch.cuda.is_available()) else "cpu")
        self.model, self.class_names = load_detector_from_checkpoint(weights_path, self.device)
        self.ocr_runner = MedicationOcrRunner()
        self.controller = NBVController()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.sub_rgb = rospy.Subscriber(self.rgb_topic, RosImage, self._cb_rgb, queue_size=1)
        self.sub_depth = rospy.Subscriber(self.depth_topic, RosImage, self._cb_depth, queue_size=1)

        self.move_group = None
        if not self.dry_run:
            try:
                import moveit_commander
                moveit_commander.roscpp_initialize(sys.argv)
                self.move_group = moveit_commander.MoveGroupCommander(move_group_name)
                self.move_group.set_planning_time(5.0)
                self.move_group.set_num_planning_attempts(5)
                self.move_group.set_goal_position_tolerance(0.015)
                self.move_group.set_goal_orientation_tolerance(0.08)
                rospy.loginfo(f"[MoveIt] Conectado ao grupo '{move_group_name}' (EE={self.move_group.get_end_effector_link()})")
            except Exception as exc:
                rospy.logwarn(f"[MoveIt] Indisponível ({exc}). Ativando modo --dry-run.")
                self.dry_run = True

    def _cb_rgb(self, msg: RosImage) -> None:
        self.latest_rgb = ros_image_to_numpy(msg)

    def _cb_depth(self, msg: RosImage) -> None:
        self.latest_depth = ros_image_to_numpy(msg)

    def wait_for_frames(self, timeout_s: float = 10.0) -> Tuple[np.ndarray, np.ndarray]:
        self.latest_rgb = None
        self.latest_depth = None
        t0 = time.time()
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            if self.latest_rgb is not None and self.latest_depth is not None:
                return self.latest_rgb.copy(), self.latest_depth.copy()
            if (time.time() - t0) > timeout_s:
                raise TimeoutError(
                    f"Timeout aguardando frames em {self.rgb_topic} e {self.depth_topic}."
                )
            rate.sleep()
        raise RuntimeError("ROS encerrado.")

    def lookup_transforms(self) -> Tuple[np.ndarray, np.ndarray]:
        """Retorna (T_base_cam, T_ee_cam) via TF2 ou fallback do config.py."""
        try:
            tf_bc = self.tf_buffer.lookup_transform(
                self.base_frame, self.camera_frame, rospy.Time(0), rospy.Duration(1.0)
            )
            t = tf_bc.transform.translation
            q = tf_bc.transform.rotation
            T_base_cam = quat_to_matrix_4x4(t.x, t.y, t.z, q.x, q.y, q.z, q.w)
        except Exception as exc:
            rospy.logwarn_once(f"[TF2] Usando T_base_cam estática de config.py ({exc})")
            T_base_cam = load_hand_eye_matrix()

        try:
            tf_ec = self.tf_buffer.lookup_transform(
                self.ee_frame, self.camera_frame, rospy.Time(0), rospy.Duration(0.5)
            )
            t = tf_ec.transform.translation
            q = tf_ec.transform.rotation
            T_ee_cam = quat_to_matrix_4x4(t.x, t.y, t.z, q.x, q.y, q.z, q.w)
        except Exception:
            T_ee_cam = np.eye(4, dtype=np.float32)

        return T_base_cam, T_ee_cam

    def move_camera_to_pose(self, target_T_base_cam: np.ndarray, T_ee_cam: np.ndarray) -> bool:
        """Converte pose alvo da câmera para o end-effector e executa via MoveIt."""
        target_T_base_ee = target_T_base_cam @ np.linalg.inv(T_ee_cam)
        pos = target_T_base_ee[:3, 3]
        quat = rotation_matrix_to_quaternion_xyzw(target_T_base_ee[:3, :3])

        rospy.loginfo(
            f"[NBV Move] Alvo EE em {self.base_frame}: "
            f"xyz=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) | quat={quat}"
        )

        if self.dry_run or self.move_group is None:
            rospy.loginfo("[Dry-Run] Movimento simulado no log (MoveIt não acionado).")
            return True

        pose_goal = PoseStamped()
        pose_goal.header.frame_id = self.base_frame
        pose_goal.header.stamp = rospy.Time.now()
        pose_goal.pose.position.x = float(pos[0])
        pose_goal.pose.position.y = float(pos[1])
        pose_goal.pose.position.z = float(pos[2])
        pose_goal.pose.orientation.x = float(quat[0])
        pose_goal.pose.orientation.y = float(quat[1])
        pose_goal.pose.orientation.z = float(quat[2])
        pose_goal.pose.orientation.w = float(quat[3])

        self.move_group.set_pose_target(pose_goal)
        success = self.move_group.go(wait=True)
        self.move_group.stop()
        self.move_group.clear_pose_targets()
        rospy.sleep(0.5)  # Estabiliza câmera no Gazebo antes da próxima captura
        return bool(success)

    def run_episode(self) -> None:
        self.controller.reset()
        episode_log = []

        for step_idx in range(1, cfg.NBV_MAX_STEPS + 1):
            if rospy.is_shutdown():
                break

            rospy.loginfo(f"\n==================== PASSO NBV {step_idx}/{cfg.NBV_MAX_STEPS} ====================")
            rgb, depth = self.wait_for_frames()
            T_base_cam, T_ee_cam = self.lookup_transforms()
            self.controller.T_base_cam = T_base_cam

            detections = detect_objects(
                self.model, rgb, self.class_names, self.device, use_wbf=self.use_wbf
            )
            ocr_results = []
            for det in detections:
                x1, y1, x2, y2 = [int(round(v)) for v in det.bbox_xyxy]
                crop = rgb[max(0, y1):min(rgb.shape[0], y2), max(0, x1):min(rgb.shape[1], x2)]
                ocr_results.append(self.ocr_runner.read_crop(crop))

            decision = self.controller.step(
                step_idx=step_idx,
                rgb=rgb,
                depth=depth,
                detections=detections,
                ocr_results=ocr_results,
                current_cam_pos_base=T_base_cam[:3, 3],
                save_ply=True,
                ply_frame="base",
            )
            episode_log.append(asdict(decision))

            img_out = cfg.NBV_OUTPUT_DIR / f"gazebo_step{step_idx:02d}_2d.png"
            save_annotated_2d(rgb, detections, ocr_results, decision, img_out)

            rospy.loginfo(
                f"[Decisão] action={decision.action} | U={decision.total_uncertainty:.3f} | "
                f"classe={decision.target_class} | OCR={decision.matched_drug} | motivo={decision.reason}"
            )

            if decision.action == "PROCEED_TO_GRASP":
                rospy.loginfo(
                    f"[SUCESSO] Medicamento '{decision.matched_drug}' confirmado! "
                    f"Centroide 3D para pega ({self.base_frame}): {decision.target_centroid_base_3d}"
                )
                break

            if decision.action == "TRIGGER_NBV" and decision.next_best_view is not None:
                target_cam_4x4 = np.asarray(decision.next_best_view["pose_base_4x4"], dtype=np.float32)
                moved = self.move_camera_to_pose(target_cam_4x4, T_ee_cam)
                if not moved:
                    rospy.logwarn("[MoveIt] Falha ao planejar para #1 candidata; tentando #2 candidata...")
                    if len(decision.top_candidates) > 1:
                        alt_4x4 = np.asarray(decision.top_candidates[1]["pose_base_4x4"], dtype=np.float32)
                        self.move_camera_to_pose(alt_4x4, T_ee_cam)
                if self.dry_run:
                    rospy.loginfo("[Dry-Run] Encerrando após 1 passo simulado.")
                    break
            else:
                rospy.logwarn(f"[Encerrado] Ação={decision.action} ({decision.reason})")
                break

        log_path = cfg.NBV_OUTPUT_DIR / "gazebo_nbv_episode.json"
        with open(log_path, "w", encoding="utf-8") as f:
            json.dump(episode_log, f, indent=2, ensure_ascii=False)
        rospy.loginfo(f"Log completo do episódio salvo em: {log_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Executa loop fechado Detector + OCR + NBV no Gazebo.")
    parser.add_argument("--weights", type=Path, default=None, help="Caminho do checkpoint .pth.")
    parser.add_argument("--rgb-topic", type=str, default="/camera/color/image_raw")
    parser.add_argument("--depth-topic", type=str, default="/camera/depth/image_raw")
    parser.add_argument("--base-frame", type=str, default="j2n6s300_link_base")
    parser.add_argument("--camera-frame", type=str, default="camera_color_optical_frame")
    parser.add_argument("--ee-frame", type=str, default="j2n6s300_end_effector")
    parser.add_argument("--move-group", type=str, default="arm")
    parser.add_argument("--dry-run", action="store_true", help="Não movimenta o braço via MoveIt.")
    parser.add_argument("--use-wbf", action="store_true", help="Ativa WBF/TTA na detecção.")
    args, _ = parser.parse_known_args()

    rospy.init_node("med_detector_gazebo_nbv", anonymous=True)
    weights = args.weights or cfg.get_checkpoint_paths()["best_weights"]
    if not weights.exists():
        fallback = cfg.OUTPUT_DIR / "best_model.pth"
        if fallback.exists():
            weights = fallback

    runner = GazeboNBVRunner(
        weights_path=weights,
        rgb_topic=args.rgb_topic,
        depth_topic=args.depth_topic,
        base_frame=args.base_frame,
        camera_frame=args.camera_frame,
        ee_frame=args.ee_frame,
        move_group_name=args.move_group,
        dry_run=args.dry_run,
        use_wbf=args.use_wbf,
    )
    runner.run_episode()


if __name__ == "__main__":
    main()
