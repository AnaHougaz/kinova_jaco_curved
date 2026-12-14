import _path  # noqa: F401
import argparse
import json
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, List, Optional, Sequence, Tuple

import numpy as np
import torch

import config as cfg
from core.nbv_decision import NBVController
from core.nbv_melhorias import NBVMelhorias, ViewCand
from core.pointcloud_3d import (
    extract_roi_pointcloud,
    load_hand_eye_matrix,
    look_at_pose_base,
    rotation_matrix_to_quaternion_xyzw,
)
from core.run_active_perception import (
    MedicationOcrRunner,
    detect_objects,
    load_detector_from_checkpoint,
    save_annotated_2d,
)

try:
    import rospy
    from geometry_msgs.msg import Pose, PoseStamped
    from moveit_msgs.srv import GetPositionIK, GetPositionIKRequest
    from sensor_msgs.msg import Image as RosImage
    import tf2_ros
except ImportError as exc:
    raise RuntimeError(
        "rospy/tf2_ros/moveit_msgs não encontrados. Rode 'source /opt/ros/<distro>/setup.bash' antes de executar."
    ) from exc


@dataclass
class WorkspaceBBox:
    """Caixa delimitadora 3D da bancada útil no referencial base do manipulador."""
    x_min: float = -0.62
    x_max: float = 0.05
    y_min: float = -0.45
    y_max: float = -0.05
    z_min: float = -0.05
    z_max: float = 0.30
    min_radius_xy: float = 0.22
    max_radius_xy: float = 0.82

    def contains(self, pt: Optional[Sequence[float]]) -> bool:
        if pt is None or len(pt) < 3:
            return False
        x, y, z = float(pt[0]), float(pt[1]), float(pt[2])
        r_xy = float(np.hypot(x, y))
        return (
            self.x_min <= x <= self.x_max
            and self.y_min <= y <= self.y_max
            and self.z_min <= z <= self.z_max
            and self.min_radius_xy <= r_xy <= self.max_radius_xy
        )


@dataclass
class GuardPose:
    """Pose de vigia gerada em grade e pré-validada via IK sobre a bancada."""
    name: str
    cam_pos: np.ndarray
    look_target: np.ndarray
    joint_values: List[float]
    roll_deg: float
    sigma_min: float = 0.0


@dataclass
class NBVViewCandidate:
    """Vista candidata NBV avaliada por SVD (sigma_min), custo articular e score normalizado."""
    name: str
    theta_deg: float
    dist: float
    cam_pos: np.ndarray
    joint_values: List[float]
    roll_deg: float
    utility: float
    kinematic_cost: float
    sigma_min: float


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


def compute_laplacian_variance(rgb: np.ndarray) -> float:
    """Mede nitidez da imagem via variância do Laplaciano 2D (detecta motion blur)."""
    gray = (
        0.299 * rgb[:, :, 0].astype(np.float32)
        + 0.587 * rgb[:, :, 1].astype(np.float32)
        + 0.114 * rgb[:, :, 2].astype(np.float32)
    )
    lap = (
        gray[:-2, 1:-1]
        + gray[2:, 1:-1]
        + gray[1:-1, :-2]
        + gray[1:-1, 2:]
        - 4.0 * gray[1:-1, 1:-1]
    )
    return float(np.var(lap))


def derotate_image_for_detector(
    rgb: np.ndarray,
    T_base_cam: np.ndarray,
    min_angle_deg: float = 10.0,
) -> Tuple[np.ndarray, Optional[np.ndarray], float]:
    """
    Calcula o roll da câmera em torno do eixo óptico (+Z_cam) em relação à vertical
    do mundo (+Z_base) e desfaz essa rotação na imagem por software antes do Faster R-CNN,
    retornando (rgb_nivelada, M_inv_2x3, angle_deg).
    """
    R = T_base_cam[:3, :3]
    z_cam = R[:, 2] / (np.linalg.norm(R[:, 2]) + 1e-8)
    up_world = np.array([0.0, 0.0, 1.0], dtype=np.float32)
    up_proj = up_world - float(np.dot(up_world, z_cam)) * z_cam
    norm_up = float(np.linalg.norm(up_proj))
    if norm_up < 1e-4:
        return rgb, None, 0.0
    up_proj /= norm_up

    x_cam = R[:, 0]
    y_cam = R[:, 1]
    du = float(np.dot(up_proj, x_cam))
    dv = float(np.dot(up_proj, y_cam))
    angle_deg = float(np.degrees(np.arctan2(du, -dv)))
    if abs(angle_deg) < min_angle_deg:
        return rgb, None, angle_deg

    h, w = rgb.shape[:2]
    cx, cy = 0.5 * w, 0.5 * h
    rad = np.radians(angle_deg)
    cos_a, sin_a = abs(float(np.cos(rad))), abs(float(np.sin(rad)))
    new_w = int(np.ceil(h * sin_a + w * cos_a))
    new_h = int(np.ceil(h * cos_a + w * sin_a))

    c, s = float(np.cos(rad)), float(np.sin(rad))
    M = np.array(
        [
            [c, s, (1.0 - c) * cx - s * cy + (new_w - w) * 0.5],
            [-s, c, s * cx + (1.0 - c) * cy + (new_h - h) * 0.5],
        ],
        dtype=np.float32,
    )
    M_inv = np.array(
        [
            [c, -s, cx - c * (new_w * 0.5) + s * (new_h * 0.5)],
            [s, c, cy - s * (new_w * 0.5) - c * (new_h * 0.5)],
        ],
        dtype=np.float32,
    )
    try:
        import cv2
        border_val = tuple(int(v) for v in np.median(rgb.reshape(-1, 3), axis=0))
        rgb_rot = cv2.warpAffine(rgb, M, (new_w, new_h), flags=cv2.INTER_LINEAR, borderValue=border_val)
    except Exception:
        from PIL import Image as PilImage
        rgb_rot = np.asarray(
            PilImage.fromarray(rgb).rotate(angle_deg, resample=PilImage.BILINEAR, expand=True)
        )
    return rgb_rot, M_inv, angle_deg


def map_bbox_back_to_raw(
    bbox_xyxy: Sequence[float],
    M_inv: Optional[np.ndarray],
    orig_w: int,
    orig_h: int,
) -> List[float]:
    """Reprojeta uma bounding box da imagem nivelada de volta para o frame bruto."""
    if M_inv is None:
        return [float(v) for v in bbox_xyxy]
    x1, y1, x2, y2 = [float(v) for v in bbox_xyxy]
    corners = np.array(
        [[x1, y1, 1.0], [x2, y1, 1.0], [x2, y2, 1.0], [x1, y2, 1.0]],
        dtype=np.float32,
    )
    orig_pts = corners @ M_inv.T
    ox1 = float(np.clip(np.min(orig_pts[:, 0]), 0.0, max(orig_w - 1, 1)))
    oy1 = float(np.clip(np.min(orig_pts[:, 1]), 0.0, max(orig_h - 1, 1)))
    ox2 = float(np.clip(np.max(orig_pts[:, 0]), 0.0, max(orig_w - 1, 1)))
    oy2 = float(np.clip(np.max(orig_pts[:, 1]), 0.0, max(orig_h - 1, 1)))
    return [ox1, oy1, ox2, oy2]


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


def compensate_ik_pose(pose: Pose) -> Pose:
    """
    Compensa o offset fixo de -90° em Z entre o plugin IKFast (j2n6s300_arm_kinematics)
    e o link j2n6s300_end_effector do URDF: equivale a T_pose @ R_z(+90°).
    """
    out = Pose()
    out.position.x = pose.position.x
    out.position.y = pose.position.y
    out.position.z = pose.position.z
    x, y, z, w = pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w
    s = float(np.sqrt(0.5))  # sin(45°) = cos(45°)
    out.orientation.x = (x + y) * s
    out.orientation.y = (-x + y) * s
    out.orientation.z = (w + z) * s
    out.orientation.w = (w - z) * s
    return out


def matrix_to_ros_pose(T: np.ndarray) -> Pose:
    p = Pose()
    p.position.x = float(T[0, 3])
    p.position.y = float(T[1, 3])
    p.position.z = float(T[2, 3])
    q = rotation_matrix_to_quaternion_xyzw(T[:3, :3])
    p.orientation.x = float(q[0])
    p.orientation.y = float(q[1])
    p.orientation.z = float(q[2])
    p.orientation.w = float(q[3])
    return p


def top_down_quaternion_xyzw(yaw_deg: float) -> List[float]:
    """Retorna quaternion [qx, qy, qz, qw] apontando o end-effector para baixo (-Z_base)."""
    rad = np.radians(yaw_deg)
    c, s = float(np.cos(rad)), float(np.sin(rad))
    R = np.array(
        [
            [c, s, 0.0],
            [s, -c, 0.0],
            [0.0, 0.0, -1.0],
        ],
        dtype=np.float32,
    )
    return rotation_matrix_to_quaternion_xyzw(R)


def minimal_gaze_lock_rotation(
    R_current: np.ndarray,
    cam_pos: np.ndarray,
    target_pos: np.ndarray,
) -> np.ndarray:
    """
    Rotaciona R_current pelo menor ângulo possível (geodésica de Rodrigues)
    para que o eixo óptico (+Z_cam) aponte exatamente de cam_pos para target_pos.
    """
    z_curr = R_current[:, 2] / (np.linalg.norm(R_current[:, 2]) + 1e-8)
    z_des = np.asarray(target_pos, dtype=np.float32) - np.asarray(cam_pos, dtype=np.float32)
    norm_d = float(np.linalg.norm(z_des))
    if norm_d < 1e-6:
        return R_current.copy()
    z_des = z_des / norm_d

    v = np.cross(z_curr, z_des)
    s = float(np.linalg.norm(v))
    c = float(np.clip(np.dot(z_curr, z_des), -1.0, 1.0))

    if s < 1e-6:
        if c > 0.0:
            return R_current.copy()
        axis = R_current[:, 0]
        K = np.array(
            [[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]],
            dtype=np.float32,
        )
        R_delta = np.eye(3, dtype=np.float32) + 2.0 * (K @ K)
        return R_delta @ R_current

    vx = np.array(
        [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]],
        dtype=np.float32,
    )
    R_delta = np.eye(3, dtype=np.float32) + vx + (vx @ vx) * ((1.0 - c) / (s * s))
    R_new = R_delta @ R_current
    u, _, vt = np.linalg.svd(R_new)
    return (u @ vt).astype(np.float32)


def shortest_angular_distance(from_angle: float, to_angle: float) -> float:
    """Retorna a menor diferença angular em [-pi, +pi] entre dois ângulos."""
    return float((to_angle - from_angle + np.pi) % (2.0 * np.pi) - np.pi)


class GazeboNBVRunner(NBVMelhorias):
    def __init__(
        self,
        weights_path: Path,
        rgb_topic: str,
        depth_topic: str,
        base_frame: str,
        camera_frame: str,
        ee_frame: str,
        move_group_name: str,
        gripper_group_name: str = "gripper",
        workspace: Optional[WorkspaceBBox] = None,
        grid_nx: int = 3,
        grid_ny: int = 3,
        confirm_frames: int = 3,
        ocr_conf_thresh: float = 0.65,
        max_nbv_views: int = 2,
        sigma_hard: Optional[float] = None,
        sigma_soft: Optional[float] = None,
        sigma_ref: Optional[float] = None,
        min_laplacian_var: float = 18.0,
        randomize_target: bool = False,
        grasp_z_offset: float = 0.02,
        score_thresh: float = 0.20,
        require_ocr: bool = False,
        dry_run: bool = False,
        use_wbf: bool = False,
    ) -> None:
        self.init_nbv_params()
        if sigma_hard is not None:
            self.sigma_hard = float(sigma_hard)
        if sigma_soft is not None:
            self.sigma_soft = float(sigma_soft)
        if sigma_ref is not None:
            self.sigma_ref = float(sigma_ref)

        self.rgb_topic = rgb_topic
        self.depth_topic = depth_topic
        self.base_frame = base_frame
        self.camera_frame = camera_frame
        self.ee_frame = ee_frame
        self.move_group_name = move_group_name
        self.gripper_group_name = gripper_group_name
        self.workspace = workspace or WorkspaceBBox()
        self.grid_nx = max(1, int(grid_nx))
        self.grid_ny = max(1, int(grid_ny))
        self.confirm_frames = max(1, int(confirm_frames))
        self.ocr_conf_thresh = float(ocr_conf_thresh)
        self.max_nbv_views = max(0, int(max_nbv_views))
        self.min_laplacian_var = float(min_laplacian_var)
        self.randomize_target = bool(randomize_target)
        self.grasp_z_offset = grasp_z_offset
        self.score_thresh = score_thresh
        self.require_ocr = require_ocr
        self.dry_run = dry_run
        self.use_wbf = use_wbf

        self.latest_rgb: Optional[np.ndarray] = None
        self.latest_depth: Optional[np.ndarray] = None
        self.memorized_target_3d: Optional[np.ndarray] = None
        self.estimated_label_normal: Optional[np.ndarray] = None
        self.estimated_box_size: Tuple[float, float, float] = (0.08, 0.06, 0.08)
        self.moveit_box_id = "caixa_micofenolato"
        self.workbench_id = "workbench_surface"
        self.validated_guard_poses: List[GuardPose] = []
        self.last_ocr_confidence: float = 0.0
        self.last_matched_drug: Optional[str] = None
        self.best_episode_ocr_conf: float = 0.0
        self.best_episode_drug: Optional[str] = None

        self.device = torch.device(cfg.DEVICE if (cfg.DEVICE == "cuda" and torch.cuda.is_available()) else "cpu")
        self.model, self.class_names = load_detector_from_checkpoint(weights_path, self.device)
        self.ocr_runner = MedicationOcrRunner()
        self.controller = NBVController(
            max_steps=2 + self.max_nbv_views,
            min_det_score=self.score_thresh,
        )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.sub_rgb = rospy.Subscriber(self.rgb_topic, RosImage, self._cb_rgb, queue_size=1)
        self.sub_depth = rospy.Subscriber(self.depth_topic, RosImage, self._cb_depth, queue_size=1)

        self.robot_commander = None
        self.scene = None
        self.move_group = None
        self.gripper_group = None
        self.ik_srv = None

        if not self.dry_run:
            try:
                import moveit_commander
                moveit_commander.roscpp_initialize(sys.argv)
                rospy.set_param("/robot_description_kinematics/arm/kinematics_solver_timeout", 0.05)
                self.robot_commander = moveit_commander.RobotCommander()
                self.scene = moveit_commander.PlanningSceneInterface()
                rospy.sleep(0.25)
                self.scene.remove_attached_object(self.ee_frame, name=self.moveit_box_id)
                self.scene.remove_world_object(self.moveit_box_id)
                self.sync_workbench_in_moveit()

                self.move_group = moveit_commander.MoveGroupCommander(move_group_name)
                self.move_group.set_planner_id("RRTConnectkConfigDefault")
                self.move_group.set_planning_time(5.0)
                self.move_group.set_num_planning_attempts(5)
                self.move_group.set_goal_position_tolerance(0.02)
                self.move_group.set_goal_orientation_tolerance(0.20)
                self.move_group.set_max_velocity_scaling_factor(0.90)
                self.move_group.set_max_acceleration_scaling_factor(0.90)
                rospy.loginfo(
                    f"[MoveIt] Braço conectado ao grupo '{move_group_name}' "
                    f"(EE={self.move_group.get_end_effector_link()} | "
                    f"juntas={self.move_group.get_active_joints()})"
                )
            except Exception as exc:
                rospy.logwarn(f"[MoveIt] Grupo '{move_group_name}' indisponível ({exc}). Ativando modo --dry-run.")
                self.dry_run = True

            if not self.dry_run:
                try:
                    rospy.wait_for_service("/compute_ik", timeout=2.0)
                    self.ik_srv = rospy.ServiceProxy("/compute_ik", GetPositionIK)
                    rospy.loginfo("[MoveIt] Serviço /compute_ik conectado.")
                except Exception:
                    rospy.logwarn("[MoveIt] Serviço /compute_ik indisponível; usando planejador padrão.")

                try:
                    import moveit_commander
                    self.gripper_group = moveit_commander.MoveGroupCommander(gripper_group_name)
                    self.gripper_group.set_planning_time(3.0)
                    self.gripper_group.set_max_velocity_scaling_factor(1.0)
                    self.gripper_group.set_max_acceleration_scaling_factor(1.0)
                    rospy.loginfo(
                        f"[MoveIt] Garra conectada ao grupo '{gripper_group_name}' "
                        f"(juntas={self.gripper_group.get_active_joints()})"
                    )
                except Exception as exc:
                    rospy.logwarn(f"[MoveIt] Grupo da garra '{gripper_group_name}' indisponível ({exc}).")

    def _cb_rgb(self, msg: RosImage) -> None:
        self.latest_rgb = ros_image_to_numpy(msg)

    def _cb_depth(self, msg: RosImage) -> None:
        self.latest_depth = ros_image_to_numpy(msg)

    def wait_for_frames(self, timeout_s: float = 10.0, check_blur: bool = True) -> Tuple[np.ndarray, np.ndarray]:
        """Aguarda par RGB-D novo e descarta até 3 quadros com motion blur (variância do Laplaciano)."""
        blur_retries = 0
        while not rospy.is_shutdown():
            self.latest_rgb = None
            self.latest_depth = None
            t0 = time.time()
            rate = rospy.Rate(25)
            while not rospy.is_shutdown():
                if self.latest_rgb is not None and self.latest_depth is not None:
                    rgb = self.latest_rgb.copy()
                    depth = self.latest_depth.copy()
                    if check_blur and blur_retries < 3:
                        lap_var = compute_laplacian_variance(rgb)
                        if lap_var < self.min_laplacian_var:
                            blur_retries += 1
                            rospy.sleep(0.06)
                            break
                    return rgb, depth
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

        if getattr(self, "_T_ee_cam", None) is None:
            if not self.tf_buffer.can_transform(
                self.ee_frame, self.camera_frame, rospy.Time(0), rospy.Duration(10.0)
            ):
                raise RuntimeError(f"TF {self.ee_frame} -> {self.camera_frame} indisponivel")
            tf_ec = self.tf_buffer.lookup_transform(
                self.ee_frame, self.camera_frame, rospy.Time(0), rospy.Duration(1.0)
            )
            t, q = tf_ec.transform.translation, tf_ec.transform.rotation
            self._T_ee_cam = quat_to_matrix_4x4(t.x, t.y, t.z, q.x, q.y, q.z, q.w)
            rospy.loginfo("[TF] T_ee_cam carregado: t=%s", np.round(self._T_ee_cam[:3, 3], 3))
        T_ee_cam = self._T_ee_cam

        return T_base_cam, T_ee_cam

    def inspect_or_randomize_gazebo_target(self) -> None:
        """
        Inspeciona os modelos ativos no Gazebo (sem sobrescrever o cenário de sync_gazebo_lab.py);
        se --randomize-target estiver ativo, sorteia posição inicial aleatória na bancada.
        """
        try:
            from gazebo_msgs.msg import ModelState, ModelStates
            from gazebo_msgs.srv import SetModelState

            states = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=2.0)
            ignore = {"ground_plane", "sun", "j2n6s300", "jaco", "table", "cafe_table", "workbench", "desk"}
            box_models = [n for n in states.name if n.lower() not in ignore]
            rospy.loginfo(f"[Gazebo] Modelos de objeto encontrados na cena: {box_models}")

            if not self.randomize_target or not box_models:
                return

            target_name = self.moveit_box_id if self.moveit_box_id in box_models else box_models[0]
            ws = self.workspace
            rng = np.random.default_rng()
            for _ in range(30):
                tx = float(rng.uniform(ws.x_min + 0.08, ws.x_max - 0.08))
                ty = float(rng.uniform(ws.y_min + 0.08, ws.y_max - 0.08))
                if ws.min_radius_xy + 0.05 <= np.hypot(tx, ty) <= ws.max_radius_xy - 0.08:
                    break
            else:
                tx, ty = -0.45, -0.26
            tz = max(ws.z_min + 0.09, 0.042)
            yaw = float(rng.uniform(-np.pi, np.pi))
            msg = ModelState()
            msg.model_name = target_name
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = tx, ty, tz
            msg.pose.orientation.z, msg.pose.orientation.w = float(np.sin(0.5 * yaw)), float(np.cos(0.5 * yaw))
            msg.reference_frame = "world"
            rospy.wait_for_service("/gazebo/set_model_state", timeout=2.0)
            rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)(msg)
            rospy.loginfo(
                f"[Gazebo Randomize] '{target_name}' sorteado em xyz=({tx:.3f}, {ty:.3f}, {tz:.3f}), yaw={np.degrees(yaw):+.1f}°"
            )
            rospy.sleep(0.25)
        except Exception as exc:
            rospy.logwarn(f"[Gazebo] Aviso ao consultar /gazebo/model_states: {exc}")

    def sync_workbench_in_moveit(self) -> None:
        """Adiciona a superfície da bancada como colisão no MoveIt."""
        if self.dry_run or self.scene is None:
            return
        ws = self.workspace
        slab_thickness = 0.04
        pose = PoseStamped()
        pose.header.frame_id = self.base_frame
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x = 0.5 * (ws.x_min + ws.x_max)
        pose.pose.position.y = 0.5 * (ws.y_min + ws.y_max)
        pose.pose.position.z = ws.z_min - 0.5 * slab_thickness
        pose.pose.orientation.w = 1.0
        size = (
            max(ws.x_max - ws.x_min + 0.16, 0.30),
            max(ws.y_max - ws.y_min + 0.16, 0.30),
            slab_thickness,
        )
        self.scene.add_box(self.workbench_id, pose, size=size)
        rospy.sleep(0.10)

    def _estimate_box_dimensions(self, pc: Any) -> Tuple[float, float, float]:
        pts = getattr(pc, "points_base", None)
        if pts is not None and len(pts) >= 15:
            p10 = np.percentile(pts, 10, axis=0)
            p90 = np.percentile(pts, 90, axis=0)
            spans = np.clip(p90 - p10, 0.04, 0.14)
            return float(spans[0]), float(spans[1]), float(spans[2])
        return self.estimated_box_size

    def _estimate_surface_normal(self, pc: Any, cam_pos: np.ndarray) -> Optional[np.ndarray]:
        existing = getattr(pc, "normal_base", None)
        if existing is not None:
            n = np.asarray(existing, dtype=np.float64)
            norm_n = float(np.linalg.norm(n))
            if norm_n > 1e-6:
                n /= norm_n
                centroid = np.asarray(getattr(pc, "centroid_base", np.zeros(3)), dtype=np.float64)
                if np.dot(n, np.asarray(cam_pos, dtype=np.float64) - centroid) < 0.0:
                    n = -n
                return n.astype(np.float32)

        pts = getattr(pc, "points_base", None)
        if pts is None or len(pts) < 25:
            return None

        pts_f = np.asarray(pts, dtype=np.float64)
        mean_pt = np.mean(pts_f, axis=0)
        centered = pts_f - mean_pt
        try:
            _, s, vt = np.linalg.svd(centered, full_matrices=False)
            if s[1] < 1e-4 or (s[2] / s[1]) > 0.65:
                return None
            n = vt[-1]
            n /= np.linalg.norm(n) + 1e-9
            if np.dot(n, np.asarray(cam_pos, dtype=np.float64) - mean_pt) < 0.0:
                n = -n
            return n.astype(np.float32)
        except Exception:
            return None

    def sync_target_box_in_moveit(
        self,
        center_xyz: Sequence[float],
        size_xyz: Optional[Tuple[float, float, float]] = None,
    ) -> None:
        if size_xyz is not None:
            self.estimated_box_size = size_xyz
        dx, dy, dz = self.estimated_box_size

        if self.dry_run or self.scene is None:
            rospy.loginfo(
                f"[Dry-Run][MoveIt Scene] Caixa '{self.moveit_box_id}' em "
                f"({center_xyz[0]:.3f}, {center_xyz[1]:.3f}, {center_xyz[2]:.3f}) "
                f"tamanho=({dx:.3f}, {dy:.3f}, {dz:.3f}) m"
            )
            return

        box_pose = PoseStamped()
        box_pose.header.frame_id = self.base_frame
        box_pose.header.stamp = rospy.Time.now()
        box_pose.pose.position.x = float(center_xyz[0])
        box_pose.pose.position.y = float(center_xyz[1])
        box_pose.pose.position.z = float(center_xyz[2])
        box_pose.pose.orientation.w = 1.0

        self.scene.add_box(self.moveit_box_id, box_pose, size=(dx, dy, dz))
        rospy.sleep(0.12)
        rospy.loginfo(
            f"[MoveIt Scene] Caixa '{self.moveit_box_id}' atualizada em "
            f"({center_xyz[0]:.3f}, {center_xyz[1]:.3f}, {center_xyz[2]:.3f}) "
            f"com tamanho ({dx * 100:.1f} x {dy * 100:.1f} x {dz * 100:.1f} cm)."
        )

    def attach_target_box_to_gripper(self, attach: bool = True) -> None:
        if self.dry_run or self.scene is None:
            return
        try:
            if attach:
                touch_links = [self.ee_frame]
                if self.robot_commander is not None:
                    try:
                        touch_links.extend(self.robot_commander.get_link_names(group=self.gripper_group_name))
                    except Exception:
                        pass
                self.scene.attach_box(self.ee_frame, self.moveit_box_id, touch_links=list(set(touch_links)))
                rospy.loginfo(f"[MoveIt Scene] Caixa '{self.moveit_box_id}' anexada à garra ({self.ee_frame}).")
            else:
                self.scene.remove_attached_object(self.ee_frame, name=self.moveit_box_id)
                rospy.loginfo(f"[MoveIt Scene] Caixa '{self.moveit_box_id}' desanexada da garra.")
            rospy.sleep(0.12)
        except Exception as exc:
            rospy.logwarn(f"[MoveIt Scene] Aviso ao anexar/desanexar caixa: {exc}")

    def _unwrap_and_clamp_joints(
        self,
        target_joints: Sequence[float],
        ref_joints: Optional[Sequence[float]] = None,
    ) -> List[float]:
        out = list(target_joints)
        if self.robot_commander is None or self.move_group is None:
            return out

        curr = list(ref_joints) if ref_joints is not None else self.move_group.get_current_joint_values()
        names = self.move_group.get_active_joints()

        for i, name in enumerate(names):
            try:
                j = self.robot_commander.get_joint(name)
                low, high = float(j.min_bound()), float(j.max_bound())
                is_limited = np.isfinite(low) and np.isfinite(high) and (0.2 < (high - low) < 6.20)
                if is_limited:
                    out[i] = float(np.clip(out[i], low + 0.06, high - 0.06))
                elif i < len(curr):
                    delta = shortest_angular_distance(float(curr[i]), float(out[i]))
                    out[i] = float(curr[i]) + delta
            except Exception:
                pass
        return out

    def _solve_ik_fast(
        self,
        pose_goal: PoseStamped,
        seed_joints: Optional[Sequence[float]] = None,
    ) -> Optional[List[float]]:
        if self.ik_srv is None or self.robot_commander is None or self.move_group is None:
            return None

        req = GetPositionIKRequest()
        req.ik_request.group_name = self.move_group_name
        state = self.robot_commander.get_current_state()
        if seed_joints is not None:
            active_names = self.move_group.get_active_joints()
            state_names = list(state.joint_state.name)
            state_pos = list(state.joint_state.position)
            for name, val in zip(active_names, seed_joints):
                if name in state_names:
                    state_pos[state_names.index(name)] = float(val)
            state.joint_state.position = state_pos

        req.ik_request.robot_state = state
        req.ik_request.avoid_collisions = True
        pose_comp = PoseStamped()
        pose_comp.header = pose_goal.header
        pose_comp.pose = compensate_ik_pose(pose_goal.pose)
        req.ik_request.pose_stamped = pose_comp
        req.ik_request.timeout = rospy.Duration(0.05)
        try:
            resp = self.ik_srv(req)
            if resp.error_code.val == 1:
                active_names = self.move_group.get_active_joints()
                name_to_val = dict(zip(resp.solution.joint_state.name, resp.solution.joint_state.position))
                return [float(name_to_val[n]) for n in active_names if n in name_to_val]
        except Exception:
            pass
        return None

    def run_detector_level_aware(
        self,
        rgb: np.ndarray,
        T_base_cam: np.ndarray,
        score_thresh: float,
    ) -> Tuple[List[Any], float]:
        """
        Nivela a imagem pelo roll atual da câmera (T_base_cam), executa o Faster R-CNN
        e reprojeta as bounding boxes de volta para o frame bruto da câmera.
        """
        h, w = rgb.shape[:2]
        rgb_level, M_inv, roll_deg = derotate_image_for_detector(rgb, T_base_cam)
        dets = detect_objects(
            self.model, rgb_level, self.class_names, self.device,
            score_thresh=score_thresh, use_wbf=self.use_wbf
        )
        for det in dets:
            det.bbox_xyxy = map_bbox_back_to_raw(det.bbox_xyxy, M_inv, w, h)
        return dets, roll_deg

    def detect_workspace_targets(
        self,
        rgb: np.ndarray,
        depth: Optional[np.ndarray],
        T_base_cam: np.ndarray,
    ) -> List[Tuple[Any, np.ndarray, Tuple[float, float, float], Optional[np.ndarray]]]:
        """
        Nivela a imagem pelo roll da câmera, roda o detector 2D e projeta cada caixa
        em 3D no base_frame usando a profundidade original, filtrando pela bancada.
        """
        dets, _ = self.run_detector_level_aware(rgb, T_base_cam, score_thresh=self.score_thresh)
        if not dets:
            return []

        if depth is None:
            return [(d, np.zeros(3, dtype=np.float32), self.estimated_box_size, None) for d in dets]

        cam_pos = T_base_cam[:3, 3]
        valid_items: List[Tuple[Any, np.ndarray, Tuple[float, float, float], Optional[np.ndarray]]] = []
        for det in dets:
            try:
                pc = extract_roi_pointcloud(
                    rgb=rgb,
                    depth=depth,
                    bbox_xyxy=det.bbox_xyxy,
                    T_base_cam=T_base_cam,
                )
                if self.workspace.contains(pc.centroid_base):
                    dims = self._estimate_box_dimensions(pc)
                    normal = self._estimate_surface_normal(pc, cam_pos)
                    valid_items.append((det, pc.centroid_base, dims, normal))
            except Exception:
                continue

        valid_items.sort(key=lambda item: item[0].score, reverse=True)
        return valid_items

    def _log_cell_diagnostics(self, guard: GuardPose, rgb: np.ndarray, depth: np.ndarray) -> None:
        """
        Registra o maior score bruto do detector na célula (mesmo abaixo de --score-thresh)
        e salva captura anotada para inspeção.
        """
        T_base_cam, _ = self.lookup_transforms()
        raw_dets, roll_deg = self.run_detector_level_aware(rgb, T_base_cam, score_thresh=0.02)
        if raw_dets:
            top = max(raw_dets, key=lambda d: float(d.score))
            c_str = "sem_3d"
            try:
                pc = extract_roi_pointcloud(rgb=rgb, depth=depth, bbox_xyxy=top.bbox_xyxy, T_base_cam=T_base_cam)
                c_str = f"{np.round(pc.centroid_base, 3)} (na_bancada={self.workspace.contains(pc.centroid_base)})"
            except Exception as exc:
                c_str = f"erro_depth={exc}"
            rospy.loginfo(
                f"[Diag {guard.name}] roll_cam={roll_deg:+.1f}° | max_score={top.score:.3f} "
                f"(classe={top.label_name}) | 3D={c_str}"
            )
        else:
            rospy.loginfo(
                f"[Diag {guard.name}] roll_cam={roll_deg:+.1f}° | nenhuma caixa acima de 0.02."
            )

        try:
            from PIL import Image as PilImage
            safe_name = guard.name.split()[0].replace("[", "_").replace("]", "").replace(",", "_")
            out_path = cfg.NBV_OUTPUT_DIR / f"diag_{safe_name}.png"
            PilImage.fromarray(rgb).save(out_path)
        except Exception:
            pass

    def confirm_target_temporal_filter(
        self,
        max_spatial_spread_m: float = 0.07,
    ) -> Optional[Tuple[Any, np.ndarray, Tuple[float, float, float], Optional[np.ndarray]]]:
        rospy.loginfo(
            f"[Filtro Temporal] Validando candidato em {self.confirm_frames} frames consecutivos..."
        )
        sampled_centroids: List[np.ndarray] = []
        sampled_dims: List[Tuple[float, float, float]] = []
        sampled_normals: List[np.ndarray] = []
        best_det: Any = None
        best_score = -1.0

        for frame_idx in range(1, self.confirm_frames + 1):
            rgb, depth = self.wait_for_frames()
            T_base_cam, _ = self.lookup_transforms()
            valid = self.detect_workspace_targets(rgb, depth, T_base_cam)

            if not valid:
                rospy.logwarn(
                    f"[Filtro Temporal] Frame {frame_idx}/{self.confirm_frames}: "
                    f"alvo não confirmado na caixa delimitadora. Descartando falso alarme."
                )
                return None

            det, c3d, dims, normal = valid[0]
            sampled_centroids.append(np.asarray(c3d, dtype=np.float32))
            sampled_dims.append(dims)
            if normal is not None:
                sampled_normals.append(normal)
            if float(det.score) > best_score:
                best_score = float(det.score)
                best_det = det

            rospy.loginfo(
                f"[Filtro Temporal] Frame {frame_idx}/{self.confirm_frames}: "
                f"classe={det.label_name} (score={det.score:.3f}) | pos={np.round(c3d, 3)}"
            )

        pts = np.stack(sampled_centroids, axis=0)
        median_centroid = np.median(pts, axis=0).astype(np.float32)
        median_dims_arr = np.median(np.asarray(sampled_dims, dtype=np.float32), axis=0)
        median_dims = (float(median_dims_arr[0]), float(median_dims_arr[1]), float(median_dims_arr[2]))

        median_normal: Optional[np.ndarray] = None
        if sampled_normals:
            n_sum = np.sum(np.stack(sampled_normals, axis=0), axis=0)
            n_norm = float(np.linalg.norm(n_sum))
            if n_norm > 1e-6:
                median_normal = (n_sum / n_norm).astype(np.float32)

        dists = np.linalg.norm(pts - median_centroid[None, :], axis=1)
        max_dev = float(np.max(dists))

        if max_dev > max_spatial_spread_m:
            rospy.logwarn(
                f"[Filtro Temporal] Dispersão espacial alta entre os {self.confirm_frames} frames "
                f"(max_dev={max_dev:.3f} m > {max_spatial_spread_m:.3f} m). Descartando."
            )
            return None

        rospy.loginfo(
            f"[Filtro Temporal] CONFIRMADO ({self.confirm_frames}/{self.confirm_frames} frames) -> "
            f"centroide={np.round(median_centroid, 4)} (dispersão={max_dev * 100:.1f} cm, "
            f"normal={np.round(median_normal, 2) if median_normal is not None else None})"
        )
        return best_det, median_centroid, median_dims, median_normal

    def generate_grid_guard_poses(self) -> List[GuardPose]:
        ws = self.workspace
        span_x = max(ws.x_max - ws.x_min, 0.05)
        span_y = max(ws.y_max - ws.y_min, 0.05)

        margin_x = min(0.08, 0.25 * span_x) if self.grid_nx > 1 else 0.5 * span_x
        margin_y = min(0.08, 0.25 * span_y) if self.grid_ny > 1 else 0.5 * span_y

        xs = (
            [0.5 * (ws.x_min + ws.x_max)]
            if self.grid_nx == 1
            else list(np.linspace(ws.x_min + margin_x, ws.x_max - margin_x, self.grid_nx))
        )
        ys = (
            [0.5 * (ws.y_min + ws.y_max)]
            if self.grid_ny == 1
            else list(np.linspace(ws.y_min + margin_y, ws.y_max - margin_y, self.grid_ny))
        )

        z_surface = float(np.clip(0.5 * (max(ws.z_min, 0.0) + min(ws.z_max, 0.10)), 0.02, 0.08))
        x_center = 0.5 * (ws.x_min + ws.x_max)
        y_center = 0.5 * (ws.y_min + ws.y_max)

        raw_cells: List[Tuple[float, int, int, float, float]] = []
        for ix, gx in enumerate(xs):
            for iy, gy in enumerate(ys):
                r_xy = float(np.hypot(gx, gy))
                if not (ws.min_radius_xy <= r_xy <= ws.max_radius_xy):
                    continue
                dist_center = float(np.hypot(gx - x_center, gy - y_center))
                raw_cells.append((dist_center, ix, iy, float(gx), float(gy)))

        raw_cells.sort(key=lambda item: item[0])

        candidates: List[Tuple[str, np.ndarray, np.ndarray]] = []
        z_cam_guard = max(ws.z_max + 0.16, 0.45)

        for _, ix, iy, gx, gy in raw_cells:
            look_target = np.array([gx, gy, z_surface], dtype=np.float32)
            r_tgt = float(np.hypot(gx, gy))
            r_cam = float(np.clip(r_tgt - 0.22, 0.15, 0.44))
            scale = r_cam / max(r_tgt, 1e-4)
            cam_pos = np.array([gx * scale, gy * scale, z_cam_guard], dtype=np.float32)
            name = f"Grid[{ix},{iy}] ({gx:.2f},{gy:+.2f})"
            candidates.append((name, cam_pos, look_target))

        if self.dry_run or self.move_group is None or self.ik_srv is None:
            self.validated_guard_poses = [
                GuardPose(name=n, cam_pos=cp, look_target=lt, joint_values=[], roll_deg=0.0, sigma_min=0.15)
                for n, cp, lt in candidates
            ]
            return self.validated_guard_poses

        _, T_ee_cam = self.lookup_transforms()
        T_cam_ee = np.linalg.inv(T_ee_cam)
        seed_q = list(self.move_group.get_current_joint_values())
        roll_candidates = tuple(np.arange(-180.0, 180.0, 15.0))

        validated: List[GuardPose] = []
        rospy.loginfo(
            f"\n==================== GRADE DINÂMICA + FILTRO IK/SVD ({self.grid_nx}x{self.grid_ny}) ====================\n"
            f"Bancada ({self.base_frame}): X=[{ws.x_min:.2f}, {ws.x_max:.2f}], "
            f"Y=[{ws.y_min:.2f}, {ws.y_max:.2f}], Z=[{ws.z_min:.2f}, {ws.z_max:.2f}] | "
            f"sigma_hard={self.sigma_hard:.3f}, sigma_soft={self.sigma_soft:.3f}"
        )

        for name, cam_pos, look_target in candidates:
            T_look_cam = look_at_pose_base(cam_pos, look_target)
            best_q_adj: Optional[List[float]] = None
            best_cost = float("inf")
            best_roll = 0.0
            best_sigma = 0.0

            for roll_deg in roll_candidates:
                rad = np.radians(roll_deg)
                c, s = float(np.cos(rad)), float(np.sin(rad))
                R_z = np.array(
                    [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
                    dtype=np.float32,
                )
                T_ee = (T_look_cam @ R_z) @ T_cam_ee
                pg = PoseStamped()
                pg.header.frame_id = self.base_frame
                pg.header.stamp = rospy.Time.now()
                pg.pose = matrix_to_ros_pose(T_ee)

                ik_joints = self._solve_ik_fast(pg, seed_joints=seed_q)
                if ik_joints is not None:
                    ok_anti, sigma_min, cost, q_adj = self.evaluate_ik_anti_contortion(ik_joints, seed_q)
                    if ok_anti and cost < best_cost:
                        best_cost = cost
                        best_q_adj = [float(v) for v in q_adj]
                        best_roll = float(roll_deg)
                        best_sigma = sigma_min

            if best_q_adj is None:
                for yaw_deg in (0.0, 45.0, -45.0, 90.0, -90.0, 135.0, -135.0, 180.0):
                    quat = top_down_quaternion_xyzw(yaw_deg)
                    pg = PoseStamped()
                    pg.header.frame_id = self.base_frame
                    pg.header.stamp = rospy.Time.now()
                    pg.pose.position.x = float(look_target[0])
                    pg.pose.position.y = float(look_target[1])
                    pg.pose.position.z = float(z_cam_guard)
                    pg.pose.orientation.x = float(quat[0])
                    pg.pose.orientation.y = float(quat[1])
                    pg.pose.orientation.z = float(quat[2])
                    pg.pose.orientation.w = float(quat[3])
                    ik_joints = self._solve_ik_fast(pg, seed_joints=seed_q)
                    if ik_joints is not None:
                        ok_anti, sigma_min, _, q_adj = self.evaluate_ik_anti_contortion(ik_joints, seed_q)
                        if ok_anti:
                            best_q_adj = [float(v) for v in q_adj]
                            best_roll = float(yaw_deg)
                            best_sigma = sigma_min
                            cam_pos = np.array([look_target[0], look_target[1], z_cam_guard], dtype=np.float32)
                            break

            if best_q_adj is not None:
                validated.append(
                    GuardPose(
                        name=name,
                        cam_pos=cam_pos,
                        look_target=look_target,
                        joint_values=best_q_adj,
                        roll_deg=best_roll,
                        sigma_min=best_sigma,
                    )
                )
                seed_q = best_q_adj
                rospy.loginfo(
                    f"  [OK] {name}: cam={np.round(cam_pos, 2)} -> célula={np.round(look_target, 2)} "
                    f"(roll={best_roll:+.0f}°, sigma_min={best_sigma:.3f})"
                )
            else:
                rospy.logwarn(f"  [SKIP] {name}: descartada por limite IK ou sigma_min < {self.sigma_hard:.3f}.")

        self.validated_guard_poses = validated
        return validated

    def move_joints_safe(self, target_joints: Sequence[float], label: str = "Joint Move") -> bool:
        if self.dry_run or self.move_group is None:
            rospy.loginfo(f"[Dry-Run] {label} simulado em espaço de juntas.")
            return True

        safe_joints = self._unwrap_and_clamp_joints(target_joints)
        rospy.loginfo(f"[{label}] Juntas alvo: {[round(float(v), 3) for v in safe_joints]}")
        self.move_group.set_start_state_to_current_state()
        self.move_group.set_joint_value_target(safe_joints)
        ok = self.move_group.go(wait=True)
        self.move_group.stop()
        rospy.sleep(0.12)
        return bool(ok)

    def go_to_home_ready_pose(self) -> bool:
        if self.dry_run or self.move_group is None:
            return True

        ws = self.workspace
        x_mid = 0.5 * (ws.x_min + ws.x_max)
        y_mid = 0.5 * (ws.y_min + ws.y_max)
        r_mid = float(np.hypot(x_mid, y_mid))
        r_cam = float(np.clip(r_mid - 0.24, 0.16, 0.42))
        scale = r_cam / max(r_mid, 1e-4)

        cam_home = np.array([x_mid * scale, y_mid * scale, max(ws.z_max + 0.18, 0.48)], dtype=np.float32)
        look_home = np.array([x_mid, y_mid, 0.04], dtype=np.float32)
        T_look_cam = look_at_pose_base(cam_home, look_home)

        _, T_ee_cam = self.lookup_transforms()
        T_cam_ee = np.linalg.inv(T_ee_cam)
        curr_q = list(self.move_group.get_current_joint_values())

        best_q_adj: Optional[List[float]] = None
        best_cost = float("inf")
        best_sigma = 0.0

        for roll_deg in np.arange(-180.0, 180.0, 15.0):
            rad = np.radians(roll_deg)
            c, s = float(np.cos(rad)), float(np.sin(rad))
            R_z = np.array(
                [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
                dtype=np.float32,
            )
            T_ee = (T_look_cam @ R_z) @ T_cam_ee
            pg = PoseStamped()
            pg.header.frame_id = self.base_frame
            pg.header.stamp = rospy.Time.now()
            pg.pose = matrix_to_ros_pose(T_ee)
            ik_joints = self._solve_ik_fast(pg, seed_joints=curr_q)
            if ik_joints is not None:
                ok_anti, sigma_min, cost, q_adj = self.evaluate_ik_anti_contortion(ik_joints, curr_q)
                if ok_anti and cost < best_cost:
                    best_cost = cost
                    best_q_adj = [float(v) for v in q_adj]
                    best_sigma = sigma_min

        if best_q_adj is not None:
            rospy.loginfo(
                f"\n==================== ETAPA 0: POSTURA HOME / READY ELEVADA (sigma_min={best_sigma:.3f}) ===================="
            )
            return self.move_joints_safe(best_q_adj, label="Home/Ready Pose")
        return False

    def _move_to_guard_pose_with_preemption(
        self,
        guard: GuardPose,
        timeout_s: float = 12.0,
    ) -> bool:
        if self.dry_run or self.move_group is None:
            return False

        safe_joints = self._unwrap_and_clamp_joints(guard.joint_values)
        rospy.loginfo(
            f"[Busca] Indo para {guard.name} -> inspecionando {np.round(guard.look_target, 2)}..."
        )
        self.move_group.set_start_state_to_current_state()
        self.move_group.set_joint_value_target(safe_joints)
        self.move_group.go(wait=False)

        t0 = time.time()
        prev_q = None
        still_since = None

        while not rospy.is_shutdown():
            if self.latest_rgb is not None and self.latest_depth is not None:
                frame = self.latest_rgb.copy()
                depth = self.latest_depth.copy()
                T_base_cam, _ = self.lookup_transforms()
                valid = self.detect_workspace_targets(frame, depth, T_base_cam)
                if valid:
                    self.move_group.stop()
                    self.move_group.clear_pose_targets()
                    best_det, best_c3d, _, _ = valid[0]
                    rospy.loginfo(
                        f"[{guard.name}] Candidato detectado na caixa delimitadora "
                        f"(classe={best_det.label_name}, score={best_det.score:.3f}, "
                        f"pos={np.round(best_c3d, 3)})! Parando braço para filtro de {self.confirm_frames} frames."
                    )
                    rospy.sleep(0.12)
                    return True

            curr_q = np.asarray(self.move_group.get_current_joint_values(), dtype=np.float32)
            elapsed = time.time() - t0
            if elapsed > 0.4 and prev_q is not None:
                if float(np.max(np.abs(curr_q - prev_q))) < 2e-3:
                    if still_since is None:
                        still_since = time.time()
                    elif (time.time() - still_since) >= 0.30:
                        break
                else:
                    still_since = None
            prev_q = curr_q

            if elapsed > timeout_s:
                self.move_group.stop()
                break

            rospy.sleep(0.04)

        self.move_group.stop()
        self.move_group.clear_pose_targets()
        rospy.sleep(0.12)
        cur = np.array(self.move_group.get_current_joint_values()[:6])
        goal = np.array(guard.joint_values[:6])
        d = np.degrees(np.arctan2(np.sin(cur - goal), np.cos(cur - goal)))
        rospy.loginfo("[JointErr %s] max=%.1f deg | dq=%s", guard.name, np.abs(d).max(), np.round(d, 1))

        rgb, depth = self.wait_for_frames()
        T_base_cam, _ = self.lookup_transforms()
        valid = self.detect_workspace_targets(rgb, depth, T_base_cam)
        if not valid:
            self._log_cell_diagnostics(guard, rgb, depth)
        return len(valid) > 0

    def search_with_guard_poses(self) -> bool:
        guard_poses = self.generate_grid_guard_poses()
        if not guard_poses and not self.dry_run:
            rospy.logerr("[Search] Nenhuma célula da grade válida encontrada pelo IK.")
            return False

        rospy.loginfo("\n==================== ETAPA 1: VARREDURA GLOBAL EM GRADE ====================")
        if self.move_group is not None:
            self.move_group.set_max_velocity_scaling_factor(0.65)
            self.move_group.set_max_acceleration_scaling_factor(0.65)

        try:
            rgb, depth = self.wait_for_frames()
            T_base_cam, _ = self.lookup_transforms()
            if self.detect_workspace_targets(rgb, depth, T_base_cam):
                confirmed = self.confirm_target_temporal_filter()
                if confirmed is not None:
                    self.memorized_target_3d = confirmed[1].copy()
                    self.estimated_box_size = confirmed[2]
                    self.estimated_label_normal = confirmed[3]
                    return True

            if self.dry_run or self.move_group is None:
                return False

            for guard in guard_poses:
                if rospy.is_shutdown():
                    return False

                if self._move_to_guard_pose_with_preemption(guard):
                    confirmed = self.confirm_target_temporal_filter()
                    if confirmed is not None:
                        self.memorized_target_3d = confirmed[1].copy()
                        self.estimated_box_size = confirmed[2]
                        self.estimated_label_normal = confirmed[3]
                        return True
                    rospy.loginfo(
                        f"[{guard.name}] Candidato não passou no filtro temporal de "
                        f"{self.confirm_frames} frames. Prosseguindo na grade..."
                    )

            return False
        finally:
            if self.move_group is not None:
                self.move_group.set_max_velocity_scaling_factor(0.90)
                self.move_group.set_max_acceleration_scaling_factor(0.90)

    def lock_gaze_and_reconfigure_arm(self, target_3d: Sequence[float]) -> bool:
        if self.dry_run or self.move_group is None:
            return True

        T_base_cam, T_ee_cam = self.lookup_transforms()
        T_cam_ee = np.linalg.inv(T_ee_cam)
        cam_pos = T_base_cam[:3, 3].copy()
        R_locked = minimal_gaze_lock_rotation(T_base_cam[:3, :3], cam_pos, np.asarray(target_3d, dtype=np.float32))

        curr_q = list(self.move_group.get_current_joint_values())
        best_q_adj: Optional[List[float]] = None
        best_score = float("inf")
        best_roll = 0.0
        best_sigma = 0.0

        for roll_deg in np.arange(-180.0, 180.0, 15.0):
            rad = np.radians(roll_deg)
            c, s = float(np.cos(rad)), float(np.sin(rad))
            R_roll = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)

            T_cam_cand = np.eye(4, dtype=np.float32)
            T_cam_cand[:3, :3] = R_locked @ R_roll
            T_cam_cand[:3, 3] = cam_pos
            T_ee_cand = T_cam_cand @ T_cam_ee

            pose_goal = PoseStamped()
            pose_goal.header.frame_id = self.base_frame
            pose_goal.header.stamp = rospy.Time.now()
            pose_goal.pose = matrix_to_ros_pose(T_ee_cand)

            ik_joints = self._solve_ik_fast(pose_goal, seed_joints=curr_q)
            if ik_joints is not None:
                ok_anti, sigma_min, kin_cost, q_adj = self.evaluate_ik_anti_contortion(ik_joints, curr_q)
                if ok_anti:
                    q_arr = np.asarray(q_adj, dtype=np.float32)
                    joint_comfort = float(np.sum(np.abs(q_arr[1:])))
                    score = 0.4 * joint_comfort + 0.6 * kin_cost
                    if score < best_score:
                        best_score = score
                        best_q_adj = [float(v) for v in q_adj]
                        best_roll = float(roll_deg)
                        best_sigma = sigma_min

        if best_q_adj is not None:
            rospy.loginfo(
                f"[Gaze Lock] Câmera travada em ({cam_pos[0]:.3f}, {cam_pos[1]:.3f}, {cam_pos[2]:.3f}) "
                f"apontada para {np.round(target_3d, 3)} (roll={best_roll:+.0f}°, sigma_min={best_sigma:.3f})."
            )
            return self.move_joints_safe(best_q_adj, label="Gaze-Lock Reconfig")

        return False

    def move_camera_lookat_trajectory(
        self,
        target_3d: Sequence[float],
        p_goal: np.ndarray,
        fallback_joints: Optional[Sequence[float]] = None,
        num_waypoints: int = 8,
        label: str = "Look-At Trajectory",
    ) -> bool:
        if self.dry_run or self.move_group is None:
            return True

        T_base_cam, T_ee_cam = self.lookup_transforms()
        T_cam_ee = np.linalg.inv(T_ee_cam)

        p_start = T_base_cam[:3, 3].copy()
        R_prev = T_base_cam[:3, :3].copy()
        tgt = np.asarray(target_3d, dtype=np.float32)
        goal_pt = np.asarray(p_goal, dtype=np.float32)

        waypoints: List[Pose] = []
        for alpha in np.linspace(0.0, 1.0, num_waypoints):
            p_i = (1.0 - float(alpha)) * p_start + float(alpha) * goal_pt
            R_i = minimal_gaze_lock_rotation(R_prev, p_i, tgt)
            R_prev = R_i

            T_cam_i = np.eye(4, dtype=np.float32)
            T_cam_i[:3, :3] = R_i
            T_cam_i[:3, 3] = p_i
            T_ee_i = T_cam_i @ T_cam_ee
            waypoints.append(compensate_ik_pose(matrix_to_ros_pose(T_ee_i)))

        rospy.loginfo(
            f"[{label}] Trajetória contínua Look-At ({p_start[0]:.3f}, {p_start[1]:.3f}, {p_start[2]:.3f}) -> "
            f"({goal_pt[0]:.3f}, {goal_pt[1]:.3f}, {goal_pt[2]:.3f})..."
        )

        self.move_group.set_start_state_to_current_state()
        try:
            plan, fraction = self.move_group.compute_cartesian_path(waypoints, 0.015, True)
        except Exception:
            plan, fraction = self.move_group.compute_cartesian_path(waypoints, 0.015, 0.0)
        rospy.loginfo(f"[{label}] Fração cartesiana com olhar travado: {fraction * 100:.1f}%")

        if fraction >= 0.30 and len(plan.joint_trajectory.points) > 1:
            try:
                plan = self.move_group.retime_trajectory(
                    self.robot_commander.get_current_state(),
                    plan,
                    velocity_scaling_factor=0.85,
                    acceleration_scaling_factor=0.85,
                )
            except Exception:
                pass
            self.move_group.execute(plan, wait=True)
            self.move_group.stop()
            rospy.sleep(0.12)

        if fraction >= 0.90:
            return True

        if fallback_joints is not None:
            rospy.loginfo(f"[{label}] Completando trecho final via q_ajustado pré-validado...")
            return self.move_joints_safe(fallback_joints, label=f"{label} (IK Final)")

        return self.move_ee_topdown(goal_pt, label=f"{label} (TopDown Final)")

    def gaze_locked_cartesian_approach(
        self,
        target_3d: Sequence[float],
        stop_height_above_target: float = 0.26,
        num_waypoints: int = 8,
    ) -> bool:
        tgt = np.asarray(target_3d, dtype=np.float32)
        if self.dry_run or self.move_group is None or self.ik_srv is None:
            p_goal = np.array([tgt[0], tgt[1], max(tgt[2] + stop_height_above_target, 0.28)], dtype=np.float32)
            return self.move_camera_lookat_trajectory(
                target_3d=tgt,
                p_goal=p_goal,
                num_waypoints=num_waypoints,
                label="Gaze-Locked Approach",
            )

        _, T_ee_cam = self.lookup_transforms()
        T_cam_ee = np.linalg.inv(T_ee_cam)
        curr_q = list(self.move_group.get_current_joint_values())

        to_base = np.array([-float(tgt[0]), -float(tgt[1])], dtype=float)
        front_az = float(np.arctan2(to_base[1], to_base[0])) if np.linalg.norm(to_base) > 1e-4 else 0.0

        best_q_adj: Optional[List[float]] = None
        best_cam_pos: Optional[np.ndarray] = None
        best_score = float("inf")
        best_desc = ""

        for dist in (0.32, 0.36, 0.28):
            for el_deg in (50.0, 62.0, 40.0):
                el_rad = np.radians(el_deg)
                horiz = dist * float(np.cos(el_rad))
                for az_off in (0.0, 25.0, -25.0, 50.0, -50.0):
                    az = front_az + np.radians(az_off)
                    cam_pos = np.array(
                        [
                            float(tgt[0]) + horiz * float(np.cos(az)),
                            float(tgt[1]) + horiz * float(np.sin(az)),
                            float(tgt[2]) + dist * float(np.sin(el_rad)),
                        ],
                        dtype=np.float32,
                    )
                    r_xy = float(np.hypot(cam_pos[0], cam_pos[1]))
                    if not (0.18 <= r_xy <= 0.78) or cam_pos[2] < 0.20:
                        continue

                    T_look = look_at_pose_base(cam_pos, tgt)
                    for roll_deg in (0.0, -30.0, 30.0, -60.0, 60.0, -90.0, 90.0):
                        rad = np.radians(roll_deg)
                        c, s = float(np.cos(rad)), float(np.sin(rad))
                        R_z = np.array(
                            [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
                            dtype=np.float32,
                        )
                        T_ee = (T_look @ R_z) @ T_cam_ee
                        pg = PoseStamped()
                        pg.header.frame_id = self.base_frame
                        pg.header.stamp = rospy.Time.now()
                        pg.pose = matrix_to_ros_pose(T_ee)

                        ik_joints = self._solve_ik_fast(pg, seed_joints=curr_q)
                        if ik_joints is None:
                            continue
                        ok_anti, sigma_min, kin_cost, q_adj = self.evaluate_ik_anti_contortion(ik_joints, curr_q)
                        if not ok_anti:
                            continue

                        score = kin_cost + 0.015 * abs(roll_deg) + 0.5 * abs(az_off) / 25.0
                        if score < best_score:
                            best_score = score
                            best_q_adj = [float(v) for v in q_adj]
                            best_cam_pos = cam_pos
                            best_desc = f"d={dist:.2f}m, elev={el_deg:.0f}°, az_off={az_off:+.0f}°, roll={roll_deg:+.0f}°, sigma={sigma_min:.3f}"
                if best_q_adj is not None and dist == 0.32:
                    break

        if best_q_adj is None or best_cam_pos is None:
            rospy.logerr("[Approach] Nenhuma pose de aproximação viável encontrada pelo IK/SVD.")
            return False

        rospy.loginfo(f"[Gaze-Locked Approach] Pose alvo validada ({best_desc}) -> cam={np.round(best_cam_pos, 3)}")
        return self.move_camera_lookat_trajectory(
            target_3d=tgt,
            p_goal=best_cam_pos,
            fallback_joints=best_q_adj,
            num_waypoints=num_waypoints,
            label="Gaze-Locked Approach",
        )

    def _fallback_frontal_hemisphere_viewcands(
        self,
        target_3d: Sequence[float],
        dists=(0.30, 0.38),
        roll_offsets_deg=(-30.0, 0.0, 30.0),
    ) -> List[ViewCand]:
        tgt = np.asarray(target_3d, float)
        to_base_xy = np.array([-tgt[0], -tgt[1]], dtype=float)
        norm_xy = float(np.linalg.norm(to_base_xy))
        front_az = float(np.arctan2(to_base_xy[1], to_base_xy[0])) if norm_xy > 1e-4 else 0.0

        out: List[ViewCand] = []
        for el_deg in (35.0, 50.0):
            el_rad = np.radians(el_deg)
            for az_off in (-45.0, -22.5, 0.0, 22.5, 45.0):
                az_rad = front_az + np.radians(az_off)
                for dist in dists:
                    horiz = dist * np.cos(el_rad)
                    cam = np.array(
                        [
                            tgt[0] + horiz * np.cos(az_rad),
                            tgt[1] + horiz * np.sin(az_rad),
                            tgt[2] + dist * np.sin(el_rad),
                        ],
                        dtype=float,
                    )
                    theta_proxy = float(np.hypot(az_off, 90.0 - el_deg - 40.0))
                    for r in roll_offsets_deg:
                        out.append(ViewCand(cam, self.look_at_quat(cam, tgt, r), theta_proxy, float(dist), float(r)))
        return out

    def generate_ranked_nbv_candidates(
        self,
        target_3d: Sequence[float],
        visited_cam_positions: Sequence[np.ndarray],
        label_normal: Optional[Sequence[float]] = None,
    ) -> List[NBVViewCandidate]:
        if self.dry_run or self.move_group is None or self.ik_srv is None:
            return []

        tgt = np.asarray(target_3d, dtype=float)
        rolls_nbv = (0.0, -30.0, 30.0, -60.0, 60.0, -90.0, 90.0)
        raw_cands = self._fallback_frontal_hemisphere_viewcands(
            tgt, dists=(0.28, 0.34), roll_offsets_deg=rolls_nbv
        )
        mode_tag = "NBV_Vista"
        if label_normal is not None and float(np.linalg.norm(label_normal)) > 1e-4:
            cone_cands = self.generate_cone_candidates(
                target_3d=tgt,
                label_normal=label_normal,
                dists=(0.28, 0.34),
                thetas_deg=(20.0, 40.0, 55.0),
                n_phi=8,
                roll_offsets_deg=rolls_nbv,
            )
            raw_cands = cone_cands + raw_cands
            mode_tag = "ConeNormal"

        visited_rays: List[np.ndarray] = []
        for p_vis in visited_cam_positions:
            v = np.asarray(p_vis, dtype=float) - tgt
            nv = float(np.linalg.norm(v))
            if nv > 1e-4:
                visited_rays.append(v / nv)

        pre_scored: List[Tuple[float, ViewCand]] = []
        for c in raw_cands:
            r_base = float(np.hypot(c.cam_pos[0], c.cam_pos[1]))
            if not (0.18 <= r_base <= 0.78):
                continue
            if float(c.cam_pos[2]) < self.workspace.z_min + 0.14:
                continue
            if any(float(np.linalg.norm(c.cam_pos - np.asarray(pv, float))) < 0.055 for pv in visited_cam_positions):
                continue

            ray = np.asarray(c.cam_pos, float) - tgt
            ray /= np.linalg.norm(ray) + 1e-9
            min_sep = (
                min(float(np.arccos(np.clip(np.dot(ray, vr), -1.0, 1.0))) for vr in visited_rays)
                if visited_rays else 0.8
            )
            novelty = 1.0 - np.exp(-min_sep / 0.35)
            prior_info = self.ocr_prior(c.theta_deg, c.dist) * (0.5 + 0.5 * novelty)
            pre_scored.append((prior_info, c))

        pre_scored.sort(key=lambda item: item[0], reverse=True)
        top_10 = [c for _, c in pre_scored[:24]]

        _, T_ee_cam = self.lookup_transforms()
        T_cam_ee = np.linalg.inv(T_ee_cam)
        curr_q = list(self.move_group.get_current_joint_values())

        evaluated: List[NBVViewCandidate] = []
        for c in top_10:
            T_cam = quat_to_matrix_4x4(
                float(c.cam_pos[0]), float(c.cam_pos[1]), float(c.cam_pos[2]),
                float(c.quat[0]), float(c.quat[1]), float(c.quat[2]), float(c.quat[3]),
            )
            T_ee = T_cam @ T_cam_ee

            pg = PoseStamped()
            pg.header.frame_id = self.base_frame
            pg.header.stamp = rospy.Time.now()
            pg.pose = matrix_to_ros_pose(T_ee)

            ik_joints = self._solve_ik_fast(pg, seed_joints=curr_q)
            if ik_joints is None:
                continue

            ok_anti, sigma_min, kin_cost, q_adj = self.evaluate_ik_anti_contortion(ik_joints, curr_q)
            if not ok_anti:
                continue

            utility = float(self.score_candidate(c, tgt, sigma_min, kin_cost, visited_rays))
            evaluated.append(
                NBVViewCandidate(
                    name=f"{mode_tag}(th={c.theta_deg:.0f}°,d={c.dist:.2f}m,r={c.roll_off_deg:+.0f}°)",
                    theta_deg=float(c.theta_deg),
                    dist=float(c.dist),
                    cam_pos=np.asarray(c.cam_pos, dtype=np.float32),
                    joint_values=[float(v) for v in q_adj],
                    roll_deg=float(c.roll_off_deg),
                    utility=utility,
                    kinematic_cost=float(kin_cost),
                    sigma_min=float(sigma_min),
                )
            )

        evaluated.sort(key=lambda item: item.utility, reverse=True)
        return evaluated

    def _is_ocr_confident(self, decision: Any) -> bool:
        drug = getattr(decision, "matched_drug", None) or self.last_matched_drug or self.best_episode_drug
        conf = max(
            float(getattr(decision, "ocr_confidence", self.last_ocr_confidence) or 0.0),
            self.best_episode_ocr_conf,
        )
        if drug is not None and conf >= self.ocr_conf_thresh:
            return True
        if getattr(decision, "action", "") == "PROCEED_TO_GRASP" and drug is not None and self.ocr_conf_thresh <= 0.0:
            return True
        return False

    def run_frontal_nbv_inspection(
        self,
        target_3d: np.ndarray,
        visited_cam_positions: List[np.ndarray],
        start_step_idx: int,
        episode_log: List[dict],
    ) -> Tuple[np.ndarray, Optional[Any]]:
        if self.max_nbv_views <= 0 or self.dry_run or self.move_group is None:
            return target_3d, None

        rospy.loginfo(
            f"\n==================== ETAPA 3.5: NBV CONE NORMAL (OCR conf={self.best_episode_ocr_conf:.2f} < {self.ocr_conf_thresh:.2f}) ===================="
        )
        curr_target = target_3d.copy()
        latest_decision = None

        T_bc_now, _ = self.lookup_transforms()
        cam_now = T_bc_now[:3, 3]
        q_now = list(self.move_group.get_current_joint_values())
        sigma_now, _ = self.jacobian_metrics(q_now)
        dist_now = float(np.linalg.norm(cam_now - curr_target))
        if self.estimated_label_normal is not None:
            ray_now = (cam_now - curr_target) / max(dist_now, 1e-6)
            theta_now = float(np.degrees(np.arccos(np.clip(np.dot(ray_now, self.estimated_label_normal), -1.0, 1.0))))
        else:
            theta_now = 35.0
        curr_cand = ViewCand(cam_now, self.look_at_quat(cam_now, curr_target, 0.0), theta_now, dist_now, 0.0)
        current_utility: Optional[float] = float(
            self.score_candidate(curr_cand, curr_target, sigma_now, kin_cost=0.0, visited_rays=[])
        )

        for view_iter in range(self.max_nbv_views):
            candidates = self.generate_ranked_nbv_candidates(
                curr_target, visited_cam_positions, label_normal=self.estimated_label_normal
            )
            if not candidates:
                rospy.logwarn("[NBV] Nenhuma vista candidata válida encontrada no top-10 IK/SVD.")
                break

            best_view = candidates[0]
            if not self.should_switch_view(best_view.utility, current_utility):
                rospy.loginfo(
                    f"[NBV Histerese] Melhor candidata {best_view.name} (U={best_view.utility:.3f}) "
                    f"não supera vista atual (U={current_utility:.3f}) + margem ({self.switch_margin:.2f}). Encerrando."
                )
                break

            rospy.loginfo(
                f"[NBV {view_iter + 1}/{self.max_nbv_views}] Selecionada {best_view.name} | "
                f"U={best_view.utility:.3f} (sigma_min={best_view.sigma_min:.3f}, "
                f"custo_kin={best_view.kinematic_cost:.2f}) | cam={np.round(best_view.cam_pos, 3)}"
            )

            moved = self.move_camera_lookat_trajectory(
                target_3d=curr_target,
                p_goal=best_view.cam_pos,
                fallback_joints=best_view.joint_values,
                num_waypoints=6,
                label=best_view.name,
            )
            if not moved:
                rospy.logwarn(f"[NBV] Falha ao alcançar {best_view.name}; tentando próxima vista.")
                visited_cam_positions.append(best_view.cam_pos.copy())
                continue

            current_utility = best_view.utility
            T_base_cam, _ = self.lookup_transforms()
            visited_cam_positions.append(T_base_cam[:3, 3].copy())

            step_idx = start_step_idx + view_iter
            decision_nbv = self.observe_and_decide(step_idx=step_idx)
            episode_log.append(asdict(decision_nbv))
            latest_decision = decision_nbv

            rospy.loginfo(
                f"[NBV Vista #{view_iter + 1}] classe={decision_nbv.target_class} | "
                f"OCR_quadro={decision_nbv.matched_drug} (conf={self.last_ocr_confidence:.2f}) | "
                f"OCR_fundido={self.best_episode_drug} (conf={self.best_episode_ocr_conf:.2f})"
            )

            if self.workspace.contains(decision_nbv.target_centroid_base_3d):
                c_new = np.asarray(decision_nbv.target_centroid_base_3d, dtype=np.float32)
                if np.linalg.norm(c_new[:2] - curr_target[:2]) < 0.12:
                    curr_target = c_new
                    self.sync_target_box_in_moveit(curr_target, self.estimated_box_size)

            if self._is_ocr_confident(decision_nbv):
                rospy.loginfo(
                    f"[NBV] Rótulo confirmado ({self.best_episode_drug}, "
                    f"conf={self.best_episode_ocr_conf:.2f} >= {self.ocr_conf_thresh:.2f})! Encerrando NBV."
                )
                break

        return curr_target, latest_decision

    def move_ee_topdown(self, pos: Sequence[float], label: str = "EE TopDown") -> bool:
        if self.dry_run or self.move_group is None:
            rospy.loginfo(
                f"[Dry-Run] [{label}] Alvo EE em {self.base_frame}: "
                f"xyz=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})"
            )
            return True
        if self.ik_srv is None:
            rospy.logerr(f"[{label}] /compute_ik indisponivel; nao ha como resolver a pega.")
            return False

        from scipy.spatial.transform import Rotation as Rot

        curr_q = list(self.move_group.get_current_joint_values())
        yaws = (0.0, 45.0, -45.0, 90.0, -90.0, 135.0, -135.0, 180.0)
        tilts_deg = (0.0, 5.0, 10.0, 15.0, 20.0, 25.0)
        phi = float(np.arctan2(pos[1], pos[0]))
        tang = np.array([-np.sin(phi), np.cos(phi), 0.0])  # eixo tangencial na base

        best = None  # (cost, q_adj, tilt, sign, yaw)
        for tilt in tilts_deg:
            signs = (1.0,) if tilt == 0.0 else (1.0, -1.0)
            for sign in signs:
                for yaw in yaws:
                    q_top = top_down_quaternion_xyzw(yaw)
                    R = Rot.from_rotvec(np.radians(sign * tilt) * tang) * Rot.from_quat(q_top)
                    quat = R.as_quat()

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

                    ik_joints = self._solve_ik_fast(pose_goal, seed_joints=curr_q)
                    if ik_joints is None:
                        continue
                    ok, _, cost, q_adj = self.evaluate_ik_anti_contortion(ik_joints, curr_q)
                    if ok and (best is None or cost < best[0]):
                        best = (cost, [float(v) for v in q_adj], tilt, sign, yaw)
            if best is not None:
                break  # menor inclinacao que funcionou; nao procura inclinacoes maiores

        if best is None:
            rospy.logerr(
                f"[{label}] Nenhuma orientacao com tilt <= 25 graus alcanca "
                f"xyz=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})"
            )
            return False

        rospy.loginfo(
            f"[{label}] tilt={best[2]:.0f} graus (lado {best[3]:+.0f}), "
            f"yaw={best[4]:+.0f} graus, custo={best[0]:.2f} -> "
            f"xyz=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})"
        )
        return self.move_joints_safe(best[1], label=label)

    def set_gripper(self, open_gripper: bool) -> bool:
        state_str = "ABRIR" if open_gripper else "FECHAR"
        named_target = "Open" if open_gripper else "Close"

        if self.dry_run or self.gripper_group is None:
            rospy.loginfo(f"[Dry-Run] Garra: {state_str} (alvo nomeado='{named_target}').")
            return True

        try:
            self.gripper_group.set_start_state_to_current_state()
            self.gripper_group.set_named_target(named_target)
            ok = bool(self.gripper_group.go(wait=True))
            self.gripper_group.stop()
            self.gripper_group.clear_pose_targets()
            rospy.sleep(0.20)

            final_vals = list(self.gripper_group.get_current_joint_values())
            mean_angle = sum(final_vals) / max(len(final_vals), 1)
            # Ao fechar sobre a caixa no Gazebo, o contato físico trava os dedos (~0.55-0.95 rad)
            # antes de 1.20 rad; isso já configura preensão válida mesmo se go() retornar False.
            if not open_gripper and not ok and mean_angle >= 0.45:
                ok = True

            rospy.loginfo(
                f"[Grasp] Garra {state_str} ('{named_target}'): {'OK' if ok else 'FALHOU'} "
                f"(juntas={[round(v, 3) for v in final_vals]})"
            )
            return ok
        except Exception as exc:
            rospy.logwarn(f"[Grasp] Erro ao acionar garra ({state_str}): {exc}")
            return False

    def observe_and_decide(self, step_idx: int):
        rgb, depth = self.wait_for_frames()
        T_base_cam, _ = self.lookup_transforms()
        self.controller.T_base_cam = T_base_cam

        valid_items = self.detect_workspace_targets(rgb, depth, T_base_cam)
        detections = [item[0] for item in valid_items]
        if valid_items:
            self.estimated_box_size = valid_items[0][2]
            if valid_items[0][3] is not None:
                self.estimated_label_normal = valid_items[0][3]

        rgb_upright, _, _ = derotate_image_for_detector(rgb, T_base_cam)
        ocr_results = []
        best_conf = 0.0
        best_drug = None
        for det in detections:
            x1, y1, x2, y2 = [int(round(v)) for v in det.bbox_xyxy]
            pad_x = int(0.10 * max(1, x2 - x1))
            pad_y = int(0.10 * max(1, y2 - y1))
            crop = rgb_upright[
                max(0, y1 - pad_y):min(rgb_upright.shape[0], y2 + pad_y),
                max(0, x1 - pad_x):min(rgb_upright.shape[1], x2 + pad_x),
            ]
            ocr_res = self.ocr_runner.read_crop(crop)
            c0 = float(getattr(ocr_res, "confidence", getattr(ocr_res, "score", getattr(ocr_res, "match_score", 0.0))) or 0.0)
            if c0 < self.ocr_conf_thresh and crop.size > 0:
                for k_rot in (1, 2, 3):
                    rot_crop = np.ascontiguousarray(np.rot90(crop, k=k_rot))
                    cand_res = self.ocr_runner.read_crop(rot_crop)
                    c_rot = float(getattr(cand_res, "confidence", getattr(cand_res, "score", getattr(cand_res, "match_score", 0.0))) or 0.0)
                    if c_rot > c0:
                        ocr_res = cand_res
                        c0 = c_rot
            ocr_results.append(ocr_res)

            conf_val = float(
                getattr(
                    ocr_res,
                    "confidence",
                    getattr(ocr_res, "score", getattr(ocr_res, "match_score", 0.0)),
                )
                or 0.0
            )
            drug_val = getattr(ocr_res, "matched_drug", getattr(ocr_res, "drug_name", None))
            if conf_val >= best_conf:
                best_conf = conf_val
                best_drug = drug_val

        self.last_ocr_confidence = best_conf
        self.last_matched_drug = best_drug
        if best_drug is not None and best_conf >= self.best_episode_ocr_conf:
            self.best_episode_ocr_conf = best_conf
            self.best_episode_drug = best_drug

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
        if getattr(decision, "matched_drug", None) and not self.last_matched_drug:
            self.last_matched_drug = decision.matched_drug
            if self.best_episode_drug is None:
                self.best_episode_drug = decision.matched_drug
        img_out = cfg.NBV_OUTPUT_DIR / f"gazebo_step{step_idx:02d}_2d.png"
        save_annotated_2d(rgb, detections, ocr_results, decision, img_out)
        return decision

    def run_episode(self) -> None:
        self.controller.reset()
        self.best_episode_ocr_conf = 0.0
        self.best_episode_drug = None
        episode_log = []
        visited_cam_positions: List[np.ndarray] = []

        self.inspect_or_randomize_gazebo_target()
        self.set_gripper(open_gripper=False)
        self.go_to_home_ready_pose()

        if not self.search_with_guard_poses() or self.memorized_target_3d is None:
            rospy.logwarn("[Search] Nenhum alvo confirmado na caixa delimitadora da bancada.")
            return

        T_bc_1, _ = self.lookup_transforms()
        visited_cam_positions.append(T_bc_1[:3, 3].copy())
        decision_1 = self.observe_and_decide(step_idx=1)
        episode_log.append(asdict(decision_1))

        cx, cy, cz = [float(v) for v in self.memorized_target_3d]
        rospy.loginfo(
            f"[Alvo Confirmado 3-Frames] classe={decision_1.target_class} | OCR={decision_1.matched_drug} "
            f"(conf={self.last_ocr_confidence:.2f}) | centroid_base=({cx:.3f}, {cy:.3f}, {cz:.3f})"
        )

        self.sync_target_box_in_moveit([cx, cy, cz], self.estimated_box_size)

        rospy.loginfo("\n==================== ETAPA 2: TRAVAMENTO DO OLHAR (GAZE LOCK) ====================")
        self.lock_gaze_and_reconfigure_arm([cx, cy, cz])

        rospy.loginfo("\n==================== ETAPA 3: APROXIMAÇÃO COM CÂMERA TRAVADA ====================")
        if not self.gaze_locked_cartesian_approach([cx, cy, cz], stop_height_above_target=0.26):
            rospy.logerr("[Approach] Falha ao aproximar-se do alvo mantendo o olhar travado.")
            return

        T_bc_2, _ = self.lookup_transforms()
        visited_cam_positions.append(T_bc_2[:3, 3].copy())

        decision_latest = self.observe_and_decide(step_idx=2)
        episode_log.append(asdict(decision_latest))
        rospy.loginfo(
            f"[Visão Aproximada] classe={decision_latest.target_class} | OCR={decision_latest.matched_drug} "
            f"(conf={self.last_ocr_confidence:.2f}) | OCR_fundido={self.best_episode_drug} "
            f"(conf={self.best_episode_ocr_conf:.2f}) | centroid_base={decision_latest.target_centroid_base_3d}"
        )

        if self.workspace.contains(decision_latest.target_centroid_base_3d):
            c2 = decision_latest.target_centroid_base_3d
            if np.hypot(c2[0] - cx, c2[1] - cy) < 0.12:
                cx, cy, cz = float(c2[0]), float(c2[1]), float(c2[2])
                self.sync_target_box_in_moveit([cx, cy, cz], self.estimated_box_size)

        if not self._is_ocr_confident(decision_latest) and self.max_nbv_views > 0:
            refined_target, decision_nbv = self.run_frontal_nbv_inspection(
                target_3d=np.array([cx, cy, cz], dtype=np.float32),
                visited_cam_positions=visited_cam_positions,
                start_step_idx=3,
                episode_log=episode_log,
            )
            cx, cy, cz = float(refined_target[0]), float(refined_target[1]), float(refined_target[2])
            if decision_nbv is not None:
                decision_latest = decision_nbv

        if self.require_ocr and not self._is_ocr_confident(decision_latest):
            rospy.logwarn(
                f"[Encerrado] --require-ocr ativo e rótulo não confirmado após NBV "
                f"(OCR_fundido={self.best_episode_drug}, conf={self.best_episode_ocr_conf:.2f} < {self.ocr_conf_thresh:.2f})."
            )
        else:
            rospy.loginfo("\n==================== ETAPA 4: PEGA E ELEVAÇÃO (GRASP & LIFT) ====================")
            pre_grasp_pos = [cx, cy, max(cz + 0.16, 0.20)]
            grasp_pos = [cx, cy, max(cz + self.grasp_z_offset, 0.045)]
            lift_pos = [cx, cy, max(cz + 0.22, 0.26)]

            self.set_gripper(open_gripper=True)
            if self.move_ee_topdown(pre_grasp_pos, label="Pré-Pega (Pre-Grasp)"):
                if not self.dry_run and self.scene is not None:
                    self.scene.remove_world_object(self.moveit_box_id)
                    rospy.sleep(0.10)
                if self.move_ee_topdown(grasp_pos, label="Descida Final (Grasp)"):
                    self.set_gripper(open_gripper=False)
                    self.sync_target_box_in_moveit([cx, cy, cz], self.estimated_box_size)
                    self.attach_target_box_to_gripper(attach=True)
                    if self.move_ee_topdown(lift_pos, label="Elevação (Lift)"):
                        rospy.loginfo(
                            f"[SUCESSO] Objeto capturado e elevado em ({cx:.3f}, {cy:.3f}, {cz:.3f}) | "
                            f"Medicamento={self.best_episode_drug} (conf={self.best_episode_ocr_conf:.2f})!"
                        )
                else:
                    self.sync_target_box_in_moveit([cx, cy, cz], self.estimated_box_size)

        log_path = cfg.NBV_OUTPUT_DIR / "gazebo_nbv_episode.json"
        with open(log_path, "w", encoding="utf-8") as f:
            json.dump(episode_log, f, indent=2, ensure_ascii=False)
        rospy.loginfo(f"Log completo do episódio salvo em: {log_path}")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Percepção ativa com nivelamento de roll, SVD sigma_min e cone NBV."
    )
    parser.add_argument("--weights", type=Path, default=None, help="Caminho do checkpoint .pth.")
    parser.add_argument("--rgb-topic", type=str, default="/camera/color/image_raw")
    parser.add_argument("--depth-topic", type=str, default="/camera/depth/image_rect_raw")
    parser.add_argument("--base-frame", type=str, default="j2n6s300_link_base")
    parser.add_argument("--camera-frame", type=str, default="camera_color_optical_frame")
    parser.add_argument("--ee-frame", type=str, default="j2n6s300_end_effector")
    parser.add_argument("--move-group", type=str, default="arm")
    parser.add_argument("--gripper-group", type=str, default="gripper")
    parser.add_argument("--ws-x-min", type=float, default=-0.62, help="Limite X mínimo da bancada (m).")
    parser.add_argument("--ws-x-max", type=float, default=0.05, help="Limite X máximo da bancada (m).")
    parser.add_argument("--ws-y-min", type=float, default=-0.45, help="Limite Y mínimo da bancada (m).")
    parser.add_argument("--ws-y-max", type=float, default=-0.05, help="Limite Y máximo da bancada (m).")
    parser.add_argument("--ws-z-min", type=float, default=-0.05, help="Limite Z mínimo da bancada (m).")
    parser.add_argument("--ws-z-max", type=float, default=0.30, help="Limite Z máximo da bancada (m).")
    parser.add_argument("--grid-nx", type=int, default=3, help="Número de divisões da grade no eixo X.")
    parser.add_argument("--grid-ny", type=int, default=3, help="Número de divisões da grade no eixo Y.")
    parser.add_argument("--confirm-frames", type=int, default=3, help="Número de frames consecutivos para confirmar alvo.")
    parser.add_argument("--ocr-conf-thresh", type=float, default=0.65, help="Limiar mínimo de confiança OCR antes de acionar NBV.")
    parser.add_argument("--max-nbv-views", type=int, default=2, help="Máximo de vistas adicionais via NBV.")
    parser.add_argument("--sigma-hard", type=float, default=0.02, help="Limiar rígido sigma_min.")
    parser.add_argument("--sigma-soft", type=float, default=0.05, help="Limiar suave sigma_min.")
    parser.add_argument("--sigma-ref", type=float, default=0.10, help="Valor saudável sigma_min.")
    parser.add_argument("--calibrate-sigma", action="store_true", help="Roda calibrate_sigma(2000) para exibir percentis de sigma_min e encerra.")
    parser.add_argument("--randomize-target", action="store_true", help="Sorteia posição inicial aleatória do alvo na bancada.")
    parser.add_argument("--grasp-z-offset", type=float, default=0.02, help="Offset vertical (m) acima do centroide na pega.")
    parser.add_argument("--score-thresh", type=float, default=0.20, help="Limiar mínimo de detecção no Gazebo.")
    parser.add_argument("--require-ocr", action="store_true", help="Exige confirmação do nome no OCR antes de fechar a garra.")
    parser.add_argument("--dry-run", action="store_true", help="Não movimenta o braço nem a garra via MoveIt.")
    parser.add_argument("--use-wbf", action="store_true", help="Ativa WBF/TTA na detecção.")
    args, _ = parser.parse_known_args()

    rospy.init_node("med_detector_gazebo_nbv", anonymous=True)
    weights = args.weights or cfg.get_checkpoint_paths()["best_weights"]
    if not weights.exists():
        fallback = cfg.OUTPUT_DIR / "best_model.pth"
        if fallback.exists():
            weights = fallback

    workspace = WorkspaceBBox(
        x_min=args.ws_x_min,
        x_max=args.ws_x_max,
        y_min=args.ws_y_min,
        y_max=args.ws_y_max,
        z_min=args.ws_z_min,
        z_max=args.ws_z_max,
    )

    runner = GazeboNBVRunner(
        weights_path=weights,
        rgb_topic=args.rgb_topic,
        depth_topic=args.depth_topic,
        base_frame=args.base_frame,
        camera_frame=args.camera_frame,
        ee_frame=args.ee_frame,
        move_group_name=args.move_group,
        gripper_group_name=args.gripper_group,
        workspace=workspace,
        grid_nx=args.grid_nx,
        grid_ny=args.grid_ny,
        confirm_frames=args.confirm_frames,
        ocr_conf_thresh=args.ocr_conf_thresh,
        max_nbv_views=args.max_nbv_views,
        sigma_hard=args.sigma_hard,
        sigma_soft=args.sigma_soft,
        sigma_ref=args.sigma_ref,
        randomize_target=args.randomize_target,
        grasp_z_offset=args.grasp_z_offset,
        score_thresh=args.score_thresh,
        require_ocr=args.require_ocr,
        dry_run=args.dry_run,
        use_wbf=args.use_wbf,
    )

    if args.calibrate_sigma:
        runner.calibrate_sigma(n=2000)
        return

    runner.run_episode()


if __name__ == "__main__":
    main()
