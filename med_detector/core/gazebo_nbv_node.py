import _path  # noqa: F401
import argparse
import json
import os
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
        if pt is None or np.ndim(pt) != 1 or len(pt) < 3:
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


# O IKFast do Kinova resolve para um frame girado -90 graus em Z em relacao ao
# j2n6s300_end_effector do URDF; KDL/TRAC-IK resolvem direto no frame do URDF.
# O no detecta qual e o caso no inicio (calibrate_ik_frame_compensation).
IK_COMPENSATE_Z90 = os.environ.get("IK_COMPENSATE_Z90", "1") != "0"  # scripts diag_*: defina 0 p/ KDL/TRAC-IK


def compensate_ik_pose(pose: Pose) -> Pose:
    """
    Compensa o offset fixo de -90° em Z entre o plugin IKFast (j2n6s300_arm_kinematics)
    e o link j2n6s300_end_effector do URDF: equivale a T_pose @ R_z(+90°).
    Sem efeito quando IK_COMPENSATE_Z90 = False (solver numerico no frame do URDF).
    """
    out = Pose()
    out.position.x = pose.position.x
    out.position.y = pose.position.y
    out.position.z = pose.position.z
    if not IK_COMPENSATE_Z90:
        out.orientation = pose.orientation
        return out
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


# rad: maior variacao aceita por junta no gaze lock e na aproximacao (calibrar)
MAX_JOINT_STEP = 1.2
BOX_DIMS_MODEL = (0.06, 0.13, 0.09)  # caixa_micofenolato no frame do proprio modelo (model.sdf)
# NBV: orbitar a caixa exige girar mais as juntas; o MoveIt planeja o trajeto checando colisao
NBV_MAX_JOINT_STEP = 2.0
# Etapa 3.5: com TRAC-IK o envelope nao e mais limitado a 0.48..0.58 m (isso era o IKFast
# descartando solucoes com j2/j3 > pi). Vistas mais proximas favorecem o OCR.
NBV_DISTS = (0.36, 0.42, 0.48)
NBV_MIN_DZ = 0.12  # altura minima da camera acima do centroide do alvo
# Etapa 4: busca do menor tilt (pega por cima) ao maior; lateral/inclinada so como fallback
GRASP_TILT_PRIMARY = (0.0, 60.0)
GRASP_TILT_FALLBACK = (65.0, 95.0)
GRASP_LATERAL_TILT = 65.0
# rad (media dos 3 dedos): parados entre esses valores = travados pela caixa.
# ~0 = empurrados de volta / nao fecharam; ~1.2 = fecharam no vazio
FINGER_HOLD_RANGE = (0.12, 1.10)
GRASP_TIP_ABOVE_CENTER = 0.005  # m: pontas dos dedos logo acima do centro da caixa
GRASP_EE_ABOVE_TOP = 0.015  # m: EE acima da tampa (no contato a junta do meio fica ~no nivel do EE)
FINGERTIP_SWEEP_DROP = 0.042  # m: ponto mais baixo da ponta do dedo abaixo do EE ao fechar (FK)
GRASP_TABLE_CLEARANCE = 0.010  # m: folga das pontas sobre a mesa
# Aperto = alvo ALEM do ponto de contato. O controlador dos dedos e P puro (p=10, esforco
# max 2 N.m): com alvo 1.2 os 3 saturam e o dedo 1 (sozinho) perde para os dedos 2+3 juntos,
# e a caixa empurra o dedo 1 para fora. Com alvo = contato + delta o esforco fica abaixo da
# saturacao e o dedo 1 recua so ate equilibrar (e1 ~ 2*e23).
FINGER_GRIP_DELTA = 0.12  # rad -> ~1.2 N.m por dedo
FINGER_CLOSE_RAMP_S = 4.0  # fechamento lento: o primeiro dedo a tocar nao arremessa a caixa
PLACE_XY_DEFAULT = (-0.40, 0.05)  # m (frame da base): lado livre da bancada, r~0.40 m
PLACE_TABLE_CLEARANCE = 0.012  # m: caixa solta ~1 cm acima da mesa
PLACE_MAX_ERR = 0.03  # m: erro maximo do centro da caixa no destino para contar como colocada
LIFT_MIN_RISE = 0.05
CONFIRM_MIN_SCORE = 0.70  # confianca minima do detector para confirmar um alvo (caixa real: ~0.97)
GRASP_CENTER_MAX_SHIFT = 0.04  # m: centro da tampa so substitui o centroide da ROI se estiver perto
NBV_TARGET_MAX_SHIFT_XY = 0.05  # m: vista do NBV so atualiza o alvo se o centroide novo estiver perto
NBV_TARGET_MAX_SHIFT_Z = 0.04  # m: a caixa real (Gazebo) precisa subir isso para contar como sucesso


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
        grasp_only: bool = False,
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
        self.grasp_only = grasp_only
        self.do_place = True
        self.place_xy = PLACE_XY_DEFAULT
        self._ep: dict = {}
        self._last_grasp = None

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
                if self.ik_srv is not None:
                    self.calibrate_ik_frame_compensation()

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
                tx, ty = -0.385, -0.24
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

    def _estimate_pinch_axis(self, pts: np.ndarray) -> None:
        """Eixo MENOR da tampa (PCA 2D dos pontos do topo, frame da base): os dedos fecham ao longo dele.
        Mais robusto que as extensoes p10-p90 da ROI, que misturam pontos da mesa."""
        try:
            z_top = float(np.percentile(pts[:, 2], 95))
            top = pts[pts[:, 2] > z_top - 0.012][:, :2]
            if len(top) < 30:
                return
            # Retangulo de area minima com extensoes por percentil (3..97): a PCA pura era puxada
            # pelos pixels "voadores" da borda de tras, que se espalham ao longo do raio de visao
            # da camera (no episodio real o eixo saiu ~70 graus errado e a caixa girou 54 graus).
            minor, ratio = self._min_area_rect_minor_axis(top)
            if minor is None:
                return
            # centro da TAMPA: o centroide da ROI e puxado para as faces laterais visiveis
            # (no loop 'lado' ficou ~2.5 cm deslocado para o lado da camera, em 5/5 episodios)
            self._box_center_xy_est = self._min_area_rect_center(top, minor)
            if ratio < 1.15:  # tampa quase quadrada: sem eixo preferencial
                return
            self._pinch_axis_pca = np.array([minor[0], minor[1], 0.0])
            self._pinch_axis_ratio = ratio
        except Exception:
            pass

    @staticmethod
    def _min_area_rect_minor_axis(xy: np.ndarray) -> Tuple[Optional[np.ndarray], float]:
        """Direcao do lado MENOR do retangulo de area minima (extensoes robustas p3..p97)."""
        c = xy - np.median(xy, axis=0)
        best = None
        for ang in np.radians(np.arange(0.0, 90.0, 2.0)):
            u = np.array([np.cos(ang), np.sin(ang)])
            v = np.array([-u[1], u[0]])
            pu, pv = c @ u, c @ v
            eu = float(np.percentile(pu, 97) - np.percentile(pu, 3))
            ev = float(np.percentile(pv, 97) - np.percentile(pv, 3))
            if best is None or eu * ev < best[0]:
                best = (eu * ev, u, v, eu, ev)
        if best is None:
            return None, 0.0
        _, u, v, eu, ev = best
        short, long_ = (u, ev / max(eu, 1e-6)) if eu < ev else (v, eu / max(ev, 1e-6))
        return short / (float(np.linalg.norm(short)) + 1e-9), float(long_)

    @staticmethod
    def _min_area_rect_center(xy: np.ndarray, minor: np.ndarray) -> np.ndarray:
        """Centro do retangulo (meio das extensoes p3..p97 ao longo dos eixos menor e maior)."""
        u = np.asarray(minor[:2], dtype=float)
        v = np.array([-u[1], u[0]])
        pu, pv = xy @ u, xy @ v
        cu = 0.5 * (np.percentile(pu, 3) + np.percentile(pu, 97))
        cv = 0.5 * (np.percentile(pv, 3) + np.percentile(pv, 97))
        return cu * u + cv * v

    def _estimate_box_dimensions(self, pc: Any) -> Tuple[float, float, float]:
        pts = getattr(pc, "points_base", None)
        if pts is not None and len(pts) >= 15:
            self._estimate_pinch_axis(np.asarray(pts, dtype=float))
            # altura da TAMPA medida direto nos pontos (o centroide da ROI fica puxado para as
            # faces laterais visiveis: no cenario 'lado' cz+sz/2 deu 6.8 cm, tampa real 9.0 cm)
            self._box_top_z_est = float(np.percentile(np.asarray(pts, dtype=float)[:, 2], 97))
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
                    try:
                        # mao inteira (palma = link_6, dedos e pontas): a caixa agarrada encosta neles
                        touch_links.extend(
                            n for n in self.robot_commander.get_link_names()
                            if "finger" in n or n.endswith("link_6") or "end_effector" in n
                        )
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

    def _wrap_joints_to_pi(self, joints: Sequence[float]) -> List[float]:
        wrapped = [float(v) for v in joints]
        if self.robot_commander is None or self.move_group is None:
            return wrapped
        for i, name in enumerate(self.move_group.get_active_joints()):
            try:
                j = self.robot_commander.get_joint(name)
                low, high = float(j.min_bound()), float(j.max_bound())
                if np.isfinite(low) and np.isfinite(high) and (high - low) >= 6.20:
                    wrapped[i] = float((wrapped[i] + np.pi) % (2.0 * np.pi) - np.pi)
                    wrapped[i] = float(np.clip(wrapped[i], low + 0.015, high - 0.015))
            except Exception:
                pass
        return wrapped

    def _unwrap_and_clamp_joints(
        self,
        target_joints: Sequence[float],
        ref_joints: Optional[Sequence[float]] = None,
    ) -> List[float]:
        out = [float(v) for v in target_joints]
        if self.robot_commander is None or self.move_group is None:
            return out

        curr = self._wrap_joints_to_pi(
            list(ref_joints) if ref_joints is not None else self.move_group.get_current_joint_values()
        )
        names = self.move_group.get_active_joints()

        for i, name in enumerate(names):
            try:
                j = self.robot_commander.get_joint(name)
                low, high = float(j.min_bound()), float(j.max_bound())
                is_limited = np.isfinite(low) and np.isfinite(high) and (0.2 < (high - low) < 6.20)
                if is_limited:
                    out[i] = float(np.clip(out[i], low + 0.06, high - 0.06))
                else:
                    # Juntas continuas no URDF sao limitadas a [-pi, pi] pelo MoveIt
                    v_pi = float((out[i] + np.pi) % (2.0 * np.pi) - np.pi)
                    if i < len(curr):
                        cand = float(curr[i]) + shortest_angular_distance(float(curr[i]), v_pi)
                        if (low + 0.015) <= cand <= (high - 0.015):
                            v_pi = cand
                    out[i] = float(np.clip(v_pi, low + 0.015, high - 0.015))
            except Exception:
                pass
        return out

    def calibrate_ik_frame_compensation(self) -> None:
        """Descobre se o solver de IK precisa da rotacao de 90 graus (IKFast) ou nao (KDL/TRAC-IK).

        Pega a pose atual do efetuador por FK, pede o IK com e sem a compensacao e
        aplica FK na solucao: a opcao correta reproduz a orientacao pedida.
        """
        global IK_COMPENSATE_Z90
        try:
            from moveit_msgs.srv import GetPositionFK, GetPositionFKRequest

            rospy.wait_for_service("/compute_fk", timeout=2.0)
            fk_srv = rospy.ServiceProxy("/compute_fk", GetPositionFK)
            ee_link = self.move_group.get_end_effector_link()

            def fk(state):
                req = GetPositionFKRequest()
                req.header.frame_id = self.base_frame
                req.fk_link_names = [ee_link]
                req.robot_state = state
                resp = fk_srv(req)
                return resp.pose_stamped[0].pose if resp.error_code.val == 1 and resp.pose_stamped else None

            state = self.robot_commander.get_current_state()
            target = fk(state)
            if target is None:
                raise RuntimeError("FK da pose atual falhou")
            q_t = np.array([target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w])
            curr_q = list(self.move_group.get_current_joint_values()[:6])

            errors = {}
            for flag in (True, False):
                IK_COMPENSATE_Z90 = flag
                pg = PoseStamped()
                pg.header.frame_id = self.base_frame
                pg.pose = target
                sol = self._solve_ik_fast(pg, seed_joints=curr_q, avoid_collisions=False)
                if sol is None:
                    continue
                st = self.robot_commander.get_current_state()
                names = list(st.joint_state.name)
                pos = list(st.joint_state.position)
                for n, v in zip(self.move_group.get_active_joints(), sol):
                    pos[names.index(n)] = float(v)
                st.joint_state.position = pos
                got = fk(st)
                if got is None:
                    continue
                q_g = np.array([got.orientation.x, got.orientation.y, got.orientation.z, got.orientation.w])
                errors[flag] = float(np.degrees(2.0 * np.arccos(min(1.0, abs(float(np.dot(q_t, q_g)))))))

            if not errors:
                IK_COMPENSATE_Z90 = True
                rospy.logwarn("[IK Calib] Nenhuma opcao resolveu a pose atual; mantendo compensacao de 90 graus.")
                return
            IK_COMPENSATE_Z90 = min(errors, key=errors.get)
            rospy.loginfo(
                f"[IK Calib] erro de orientacao: com_compensacao={errors.get(True, float('nan')):.1f} graus | "
                f"sem_compensacao={errors.get(False, float('nan')):.1f} graus -> "
                f"IK_COMPENSATE_Z90={IK_COMPENSATE_Z90}"
            )
            if errors[IK_COMPENSATE_Z90] > 2.0:
                rospy.logwarn("[IK Calib] Nenhuma opcao reproduz a orientacao (< 2 graus): confira o frame do IK.")
        except Exception as exc:
            IK_COMPENSATE_Z90 = True
            rospy.logwarn(f"[IK Calib] Calibracao falhou ({exc}); mantendo compensacao de 90 graus.")

    def _solve_ik_fast(
        self,
        pose_goal: PoseStamped,
        seed_joints: Optional[Sequence[float]] = None,
        avoid_collisions: bool = True,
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
        req.ik_request.avoid_collisions = avoid_collisions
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
            det.bbox_level = list(det.bbox_xyxy)  # na imagem nivelada: e nela que o OCR recorta
            det.bbox_xyxy = map_bbox_back_to_raw(det.bbox_xyxy, M_inv, w, h)
        return dets, roll_deg

    _BOX_GEOMETRY_KEYS = ("_pinch_axis_pca", "_pinch_axis_ratio", "_box_top_z_est", "_box_center_xy_est")

    def _box_geometry(self) -> dict:
        return {k: getattr(self, k, None) for k in self._BOX_GEOMETRY_KEYS}

    def _set_box_geometry(self, geom: dict) -> None:
        for k, v in geom.items():
            setattr(self, k, v)

    @staticmethod
    def _select_tracked_item(items: List[Any], target_3d: Sequence[float], T_base_cam: np.ndarray) -> Optional[Any]:
        """
        Associa as deteccoes do quadro ao alvo em curso: projeta o alvo 3D na imagem e fica com a
        deteccao que o contem e cujo centro esta mais perto dele. A escolha e feita em pixels porque
        o centroide 3D da ROI se desloca quando a bbox inclui mesa ou garra. None = alvo nao visto.
        """
        T_cam_base = np.linalg.inv(np.asarray(T_base_cam, dtype=float))
        pc = T_cam_base[:3, :3] @ np.asarray(target_3d, dtype=float) + T_cam_base[:3, 3]
        if pc[2] <= 1e-3:
            return None
        intr = cfg.CAMERA_INTRINSICS
        u = intr["fx"] * pc[0] / pc[2] + intr["cx"]
        v = intr["fy"] * pc[1] / pc[2] + intr["cy"]
        best, best_d = None, float("inf")
        for item in items:
            x1, y1, x2, y2 = item[0].bbox_xyxy
            if not (x1 <= u <= x2 and y1 <= v <= y2):
                continue
            d = float(np.hypot(0.5 * (x1 + x2) - u, 0.5 * (y1 + y2) - v))
            if d < best_d:
                best, best_d = item, d
        return best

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
        # _estimate_box_dimensions grava a geometria em self: sem isolar, a ULTIMA deteccao do quadro
        # (ex.: a propria garra vista como "caixa") sobrescrevia tampa/eixo/centro do alvo.
        geom_before = self._box_geometry()
        for det in dets:
            self._set_box_geometry(geom_before)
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
                    det.geometry = self._box_geometry()
                    valid_items.append((det, pc.centroid_base, dims, normal))
            except Exception:
                continue

        valid_items.sort(key=lambda item: item[0].score, reverse=True)
        self._set_box_geometry(valid_items[0][0].geometry if valid_items else geom_before)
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

        if best_score < CONFIRM_MIN_SCORE:
            # um falso positivo estavel (score 0.39-0.49 numa mesa vazia) passava nos 3 quadros
            rospy.logwarn(
                f"[Filtro Temporal] Confianca do detector baixa (max={best_score:.2f} < {CONFIRM_MIN_SCORE:.2f}). "
                f"Descartando como falso positivo."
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

    def _ensure_joints_within_pi_bounds(self) -> None:
        if self.dry_run or self.move_group is None:
            return
        raw_q = [float(v) for v in self.move_group.get_current_joint_values()[:6]]
        wrapped_q = self._wrap_joints_to_pi(raw_q)
        max_out = max(abs(a - b) for a, b in zip(raw_q, wrapped_q))
        if max_out > 0.05:
            # Obs.: /gazebo/set_model_configuration NAO resolve: o gazebo_ros_control
            # (DefaultRobotHWSim::readSim) acumula juntas continuas com
            # shortest_angular_distance, entao um teleporte de 2*pi e lido como delta 0
            # e o valor publicado continua fora de [-pi, pi]. So o giro fisico zera o contador.
            joint_names = list(self.move_group.get_active_joints()[:6])
            rospy.logwarn(
                f"[Unwind] Juntas fora de [-pi, pi]: raw={np.round(raw_q, 3)} -> "
                f"desenrolando via FollowJointTrajectory para {np.round(wrapped_q, 3)}..."
            )
            self._unwind_via_trajectory(joint_names, raw_q, wrapped_q, max_out)

        # Aguardar amortecimento residual do controlador antes de planejar
        if self.robot_commander is not None:
            t_wait = time.time()
            while (time.time() - t_wait) < 0.8 and not rospy.is_shutdown():
                st = self.robot_commander.get_current_state()
                if st.joint_state.velocity:
                    vmax = max(abs(float(v)) for v in st.joint_state.velocity[:6])
                    if vmax < 0.05:
                        break
                rospy.sleep(0.05)

    def _unwind_via_trajectory(
        self, joint_names: Sequence[str], raw_q: Sequence[float], wrapped_q: Sequence[float], max_out: float
    ) -> None:
        """Fallback antigo: gira fisicamente as juntas ate [-pi, pi]."""
        try:
            import actionlib
            from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
            from trajectory_msgs.msg import JointTrajectoryPoint

            client = actionlib.SimpleActionClient(
                "/j2n6s300/effort_joint_trajectory_controller/follow_joint_trajectory",
                FollowJointTrajectoryAction,
            )
            if client.wait_for_server(rospy.Duration(2.0)):
                goal = FollowJointTrajectoryGoal()
                goal.trajectory.joint_names = list(joint_names)
                p0 = JointTrajectoryPoint()
                p0.positions = list(raw_q)
                p0.velocities = [0.0] * 6
                p0.time_from_start = rospy.Duration(0.05)

                # devagar e sem tolerancia de trajetoria: com 0.05 rad (yaml) o controlador
                # abortava no meio do giro e o Home seguinte falhava com CONTROL_FAILED
                dur = float(np.clip(max_out / 0.6, 3.0, 12.0))
                p1 = JointTrajectoryPoint()
                p1.positions = list(wrapped_q)
                p1.velocities = [0.0] * 6
                p1.time_from_start = rospy.Duration(dur)

                goal.trajectory.points = [p0, p1]
                from control_msgs.msg import JointTolerance
                goal.path_tolerance = [JointTolerance(name=n, position=10.0) for n in joint_names]
                goal.goal_time_tolerance = rospy.Duration(3.0)
                client.send_goal_and_wait(goal, execute_timeout=rospy.Duration(dur + 5.0))
                # espera o braco parar: o go() seguinte aborta se o estado inicial ainda oscila
                last = np.asarray(self.move_group.get_current_joint_values()[:6], dtype=float)
                t_end = rospy.get_time() + 4.0
                while not rospy.is_shutdown() and rospy.get_time() < t_end:
                    rospy.sleep(0.3)
                    cur = np.asarray(self.move_group.get_current_joint_values()[:6], dtype=float)
                    moved = float(np.max(np.abs(cur - last)))
                    last = cur
                    if moved < 0.003:
                        break
                rospy.loginfo(f"[Unwind] juntas apos desenrolar: {np.round(last, 3)}")
        except Exception as exc:
            rospy.logwarn(f"[Unwind] Falha no desenrolamento direto: {exc}")

    def _max_joint_error(self, target_joints: Sequence[float]) -> float:
        """Maior erro angular (rad) entre as 6 juntas atuais e o alvo."""
        cur = np.asarray(self.move_group.get_current_joint_values()[:6], dtype=float)
        d = cur - np.asarray(target_joints[:6], dtype=float)
        return float(np.max(np.abs(np.arctan2(np.sin(d), np.cos(d)))))

    def move_joints_safe(
        self,
        target_joints: Sequence[float],
        label: str = "Joint Move",
        attempts: int = 3,
        tol_rad: float = 0.05,
    ) -> bool:
        if self.dry_run or self.move_group is None:
            rospy.loginfo(f"[Dry-Run] {label} simulado em espaço de juntas.")
            return True

        self._ensure_joints_within_pi_bounds()
        safe_joints = self._unwrap_and_clamp_joints(target_joints)
        rospy.loginfo(f"[{label}] Juntas alvo: {[round(float(v), 3) for v in safe_joints]}")
        # o controlador pode abortar (CONTROL_FAILED): confere a posicao real e replaneja
        for attempt in range(1, attempts + 1):
            self.move_group.set_start_state_to_current_state()
            self.move_group.set_joint_value_target(safe_joints)
            ok = bool(self.move_group.go(wait=True))
            self.move_group.stop()
            rospy.sleep(0.15)
            if ok:
                return True

            rospy.sleep(0.5)  # deixa o braco assentar antes de medir
            err = self._max_joint_error(safe_joints)
            rospy.logwarn(
                f"[{label}] go() falhou (tentativa {attempt}/{attempts}), "
                f"erro max={np.degrees(err):.1f} graus."
            )
            if err <= tol_rad:
                rospy.logwarn(f"[{label}] Braco ja esta no alvo; seguindo.")
                return True
        return False

    def go_to_home_ready_pose(self) -> bool:
        if self.dry_run or self.move_group is None:
            return True

        HOME_Q = [-0.83, 3.01, 1.07, -0.38, 0.98, 0.50]
        MIN_HOME_SIGMA = 0.08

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
        curr_q_wrapped = self._wrap_joints_to_pi(self.move_group.get_current_joint_values())

        best_q_adj: Optional[List[float]] = None
        best_cost = float("inf")
        best_sigma = 0.0
        # melhor candidato abaixo da meta (o TRAC-IK nao e deterministico: a melhor pose
        # costuma ficar em ~0.080, ora acima, ora abaixo)
        fallback_q: Optional[List[float]] = None
        fallback_sigma = 0.0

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
            for seed in (HOME_Q, curr_q_wrapped):
                ik_joints = self._solve_ik_fast(pg, seed_joints=seed)
                if ik_joints is None:
                    continue
                ok_anti, sigma_min, cost, q_adj = self.evaluate_ik_anti_contortion(ik_joints, HOME_Q)
                if ok_anti and sigma_min >= MIN_HOME_SIGMA and cost < best_cost:
                    best_cost = cost
                    best_q_adj = [float(v) for v in q_adj]
                    best_sigma = sigma_min
                elif ok_anti and sigma_min > fallback_sigma:
                    fallback_sigma = float(sigma_min)
                    fallback_q = [float(v) for v in q_adj]

        if best_q_adj is None:
            sigma_home, _ = self.jacobian_metrics(HOME_Q)
            if fallback_q is None or float(sigma_home) >= fallback_sigma:
                fallback_q, fallback_sigma = list(HOME_Q), float(sigma_home)
            if fallback_sigma >= self.sigma_soft:
                rospy.logwarn(
                    f"[Etapa 0] Nenhuma pose com sigma_min >= {MIN_HOME_SIGMA:.3f}; usando a melhor encontrada "
                    f"(sigma_min={fallback_sigma:.3f} >= sigma_soft={self.sigma_soft:.3f})."
                )
                best_q_adj, best_sigma = fallback_q, fallback_sigma
            else:
                rospy.logerr(
                    f"[Etapa 0] Nenhuma pose de Home com sigma_min >= sigma_soft={self.sigma_soft:.3f} "
                    f"(melhor={fallback_sigma:.3f})."
                )
                return False

        rospy.loginfo(
            f"\n==================== ETAPA 0: POSTURA HOME / READY ELEVADA (sigma_min={best_sigma:.3f}) ===================="
        )
        return self.move_joints_safe(best_q_adj, label="Home/Ready Pose")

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

        self._ensure_joints_within_pi_bounds()
        curr_q = self._wrap_joints_to_pi(self.move_group.get_current_joint_values())
        HOME_Q = [-0.83, 3.01, 1.07, -0.38, 0.98, 0.50]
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

            for seed in (curr_q, HOME_Q):
                ik_joints = self._solve_ik_fast(pose_goal, seed_joints=seed)
                if ik_joints is None:
                    continue
                ok_anti, sigma_min, kin_cost, q_adj = self.evaluate_ik_anti_contortion(ik_joints, curr_q)
                if (
                    ok_anti
                    and sigma_min >= 0.050
                    and float(q_adj[1]) >= 1.8
                    and np.max(np.abs(np.asarray(q_adj) - np.asarray(curr_q))) <= MAX_JOINT_STEP
                ):
                    q_arr = np.asarray(q_adj, dtype=np.float32)
                    joint_comfort = float(np.sum(np.abs(q_arr[1:])))
                    score = 0.4 * joint_comfort + 0.6 * kin_cost
                    if score < best_score:
                        best_score = score
                        best_q_adj = [float(v) for v in q_adj]
                        best_roll = float(roll_deg)
                        best_sigma = sigma_min
                    break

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
            # mesma compensacao de -90 graus em Z usada em _solve_ik_fast
            waypoints.append(compensate_ik_pose(matrix_to_ros_pose(T_ee_i)))

        rospy.loginfo(
            f"[{label}] Trajetória contínua Look-At ({p_start[0]:.3f}, {p_start[1]:.3f}, {p_start[2]:.3f}) -> "
            f"({goal_pt[0]:.3f}, {goal_pt[1]:.3f}, {goal_pt[2]:.3f})..."
        )

        self._ensure_joints_within_pi_bounds()
        self.move_group.set_start_state_to_current_state()
        try:
            plan, fraction = self.move_group.compute_cartesian_path(waypoints, 0.015, True)
        except Exception:
            plan, fraction = self.move_group.compute_cartesian_path(waypoints, 0.015, 0.0)
        rospy.loginfo(f"[{label}] Fração cartesiana com olhar travado: {fraction * 100:.1f}%")

        executed = False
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
            executed = bool(self.move_group.execute(plan, wait=True))
            self.move_group.stop()
            rospy.sleep(0.12)

        # se a execucao cartesiana abortou, cai no fallback em espaco de juntas
        if fraction >= 0.90 and (executed or fallback_joints is None):
            return executed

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

        self._ensure_joints_within_pi_bounds()
        _, T_ee_cam = self.lookup_transforms()
        T_cam_ee = np.linalg.inv(T_ee_cam)
        curr_q = self._wrap_joints_to_pi(self.move_group.get_current_joint_values())
        HOME_Q = [-0.83, 3.01, 1.07, -0.38, 0.98, 0.50]

        to_base = np.array([-float(tgt[0]), -float(tgt[1])], dtype=float)
        front_az = float(np.arctan2(to_base[1], to_base[0])) if np.linalg.norm(to_base) > 1e-4 else 0.0

        best_q_adj: Optional[List[float]] = None
        best_cam_pos: Optional[np.ndarray] = None
        best_score = float("inf")
        best_desc = ""

        n_geom_skip = 0
        n_ik_fail = 0
        n_anti_fail = 0
        n_ok = 0
        n_jump = 0

        T_bc, _ = self.lookup_transforms()
        ray = tgt - T_bc[:3, 3]
        cos_err = float(np.clip(np.dot(T_bc[:3, 2], ray / np.linalg.norm(ray)), -1.0, 1.0))
        rospy.loginfo("[Diag] erro de apontamento da camera apos gaze lock: %.1f graus", np.degrees(np.arccos(cos_err)))

        # com TRAC-IK a aproximacao pode chegar mais perto (o limite de ~0.44 m era do IKFast)
        for dist in (0.38, 0.42, 0.48):
            for el_deg in (56.0, 48.0, 65.0, 40.0):
                el_rad = np.radians(el_deg)
                horiz = dist * float(np.cos(el_rad))
                for az_off in (0.0, 25.0, -25.0, 50.0, -50.0, 75.0, -75.0):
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
                    if not (0.18 <= r_xy <= 0.78) or cam_pos[2] < 0.24:
                        n_geom_skip += 1
                        continue

                    T_look = look_at_pose_base(cam_pos, tgt)
                    for roll_deg in np.arange(-180.0, 180.0, 15.0):
                        rad = np.radians(roll_deg)
                        c, s = float(np.cos(rad)), float(np.sin(rad))
                        R_z = np.array(
                            [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
                            dtype=np.float32,
                        )
                        T_ee = (T_look @ R_z) @ T_cam_ee
                        if float(T_ee[2, 3]) < float(tgt[2]) + 0.11:
                            n_geom_skip += 1
                            continue

                        pg = PoseStamped()
                        pg.header.frame_id = self.base_frame
                        pg.header.stamp = rospy.Time.now()
                        pg.pose = matrix_to_ros_pose(T_ee)

                        ik_joints = None
                        for seed in (curr_q, HOME_Q):
                            ik_joints = self._solve_ik_fast(pg, seed_joints=seed)
                            if ik_joints is not None:
                                break
                        if ik_joints is None:
                            n_ik_fail += 1
                            continue
                        ok_anti, sigma_min, kin_cost, q_adj = self.evaluate_ik_anti_contortion(ik_joints, curr_q)
                        if not ok_anti or sigma_min < 0.050 or float(q_adj[1]) < 1.8:
                            n_anti_fail += 1
                            continue

                        if np.max(np.abs(np.asarray(q_adj) - np.asarray(curr_q))) > MAX_JOINT_STEP:
                            n_jump += 1
                            continue

                        n_ok += 1
                        score = kin_cost + 0.002 * abs(roll_deg) + 0.4 * abs(az_off) / 25.0
                        if score < best_score:
                            best_score = score
                            best_q_adj = [float(v) for v in q_adj]
                            best_cam_pos = cam_pos
                            best_desc = f"d={dist:.2f}m, elev={el_deg:.0f}°, az_off={az_off:+.0f}°, roll={roll_deg:+.0f}°, sigma={sigma_min:.3f}"

            if best_q_adj is not None:  # fica na menor distancia viavel
                break

        rospy.loginfo(
            f"[Approach Search] validas={n_ok} | geom_skip={n_geom_skip} | ik_fail={n_ik_fail} | anti_fail={n_anti_fail} | jump_fail={n_jump}"
        )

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
        # janela alcancavel do punho+camera (diag_ik): el = 40..56 graus
        for el_deg in (40.0, 48.0, 56.0):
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

    def view_visibility(self, cam_pos: Sequence[float], target_3d: Sequence[float]) -> float:
        """Fracao do alvo visivel da vista (1 = sem oclusao). multi_caixas.py sobrescreve."""
        return 1.0

    def generate_ranked_nbv_candidates(
        self,
        target_3d: Sequence[float],
        visited_cam_positions: Sequence[np.ndarray],
        label_normal: Optional[Sequence[float]] = None,
    ) -> List[NBVViewCandidate]:
        if self.dry_run or self.move_group is None or self.ik_srv is None:
            return []

        tgt = np.asarray(target_3d, dtype=float)
        rolls_nbv = (-135.0, -150.0, -120.0, 180.0, 150.0, 120.0, -90.0, 90.0, -60.0, 60.0, -30.0, 30.0, 0.0)
        raw_cands = self._fallback_frontal_hemisphere_viewcands(
            tgt, dists=NBV_DISTS, roll_offsets_deg=rolls_nbv
        )
        mode_tag = "NBV_Vista"
        n_lab = None if label_normal is None else np.asarray(label_normal, dtype=float)
        if n_lab is not None and float(np.linalg.norm(n_lab)) > 1e-4:
            n_lab = n_lab / float(np.linalg.norm(n_lab))
            if abs(float(n_lab[2])) > 0.7:
                # A normal estimada e a da tampa. O rotulo pode estar nela (caixa deitada)
                # ou numa face LATERAL (caixa em pe): orbita a tampa e tambem normais
                # horizontais a cada 45 graus, comecando pela face voltada para a base.
                front_az = float(np.arctan2(-tgt[1], -tgt[0]))
                cone_cands = self.generate_cone_candidates(
                    target_3d=tgt,
                    label_normal=n_lab,
                    dists=NBV_DISTS,
                    thetas_deg=(0.0, 15.0, 30.0, 45.0),
                    n_phi=8,
                    roll_offsets_deg=rolls_nbv,
                )
                for k in range(8):
                    az = front_az + np.radians(45.0 * k)
                    n_side = np.array([np.cos(az), np.sin(az), 0.0])
                    cone_cands += self.generate_cone_candidates(
                        target_3d=tgt,
                        label_normal=n_side,
                        dists=NBV_DISTS,
                        thetas_deg=(0.0, 20.0, 35.0, 50.0),
                        n_phi=8,
                        roll_offsets_deg=rolls_nbv,
                    )
                mode_tag = "ConeTampa+Lateral"
            else:
                cone_cands = self.generate_cone_candidates(
                    target_3d=tgt,
                    label_normal=n_lab,
                    dists=NBV_DISTS,
                    thetas_deg=(20.0, 35.0, 50.0, 60.0, 70.0),
                    n_phi=8,
                    roll_offsets_deg=rolls_nbv,
                )
                mode_tag = "ConeNormal"
            raw_cands = cone_cands + raw_cands

        visited_rays: List[np.ndarray] = []
        for p_vis in visited_cam_positions:
            v = np.asarray(p_vis, dtype=float) - tgt
            nv = float(np.linalg.norm(v))
            if nv > 1e-4:
                visited_rays.append(v / nv)

        _, T_ee_cam = self.lookup_transforms()
        T_cam_ee = np.linalg.inv(T_ee_cam)

        # Pre-filtro geometrico + estratificacao por (theta_bin, dist_bin) antes do IK
        strata: dict = {}
        n_rbase = n_low = n_visited = n_ee_geom = 0
        for c in raw_cands:
            r_base = float(np.hypot(c.cam_pos[0], c.cam_pos[1]))
            if not (0.18 <= r_base <= 0.78):
                n_rbase += 1
                continue
            if float(c.cam_pos[2]) < max(self.workspace.z_min + 0.14, float(tgt[2]) + NBV_MIN_DZ):
                n_low += 1
                continue
            if any(float(np.linalg.norm(c.cam_pos - np.asarray(pv, float))) < 0.055 for pv in visited_cam_positions):
                n_visited += 1
                continue

            T_cam_pre = quat_to_matrix_4x4(
                float(c.cam_pos[0]), float(c.cam_pos[1]), float(c.cam_pos[2]),
                float(c.quat[0]), float(c.quat[1]), float(c.quat[2]), float(c.quat[3]),
            )
            T_ee_pre = T_cam_pre @ T_cam_ee
            r_ee = float(np.hypot(T_ee_pre[0, 3], T_ee_pre[1, 3]))
            if float(T_ee_pre[2, 3]) < float(tgt[2]) + 0.11 or not (0.12 <= r_ee <= 0.62):
                n_ee_geom += 1
                continue

            ray = np.asarray(c.cam_pos, float) - tgt
            ray /= np.linalg.norm(ray) + 1e-9
            min_sep = (
                min(float(np.arccos(np.clip(np.dot(ray, vr), -1.0, 1.0))) for vr in visited_rays)
                if visited_rays else 0.8
            )
            novelty = 1.0 - np.exp(-min_sep / 0.35)
            prior_info = self.ocr_prior(c.theta_deg, c.dist) * (0.5 + 0.5 * novelty)
            prior_info *= self.view_visibility(c.cam_pos, tgt)
            bin_key = (int(round(c.theta_deg / 15.0)), int(round(c.dist * 20.0)))
            strata.setdefault(bin_key, []).append((prior_info, c))

        for b_list in strata.values():
            b_list.sort(key=lambda item: item[0], reverse=True)

        stratified_cands: List[ViewCand] = []
        bin_keys = sorted(strata.keys())
        idx_in_bin = 0
        while len(stratified_cands) < 110:
            added = False
            for bk in bin_keys:
                if idx_in_bin < len(strata[bk]):
                    stratified_cands.append(strata[bk][idx_in_bin][1])
                    added = True
                    if len(stratified_cands) >= 110:
                        break
            if not added:
                break
            idx_in_bin += 1

        curr_q = self._wrap_joints_to_pi(self.move_group.get_current_joint_values())
        HOME_Q = [-0.83, 3.01, 1.07, -0.38, 0.98, 0.50]

        evaluated: List[NBVViewCandidate] = []
        n_ik = n_anti = n_jump = 0
        for c in stratified_cands:
            if len(evaluated) >= 10:
                break
            T_cam = quat_to_matrix_4x4(
                float(c.cam_pos[0]), float(c.cam_pos[1]), float(c.cam_pos[2]),
                float(c.quat[0]), float(c.quat[1]), float(c.quat[2]), float(c.quat[3]),
            )
            T_ee = T_cam @ T_cam_ee

            pg = PoseStamped()
            pg.header.frame_id = self.base_frame
            pg.header.stamp = rospy.Time.now()
            pg.pose = matrix_to_ros_pose(T_ee)

            ik_joints = None
            for seed in (curr_q, HOME_Q):
                ik_joints = self._solve_ik_fast(pg, seed_joints=seed)
                if ik_joints is not None:
                    break
            if ik_joints is None:
                n_ik += 1
                continue

            ok_anti, sigma_min, kin_cost, q_adj = self.evaluate_ik_anti_contortion(ik_joints, curr_q)
            if not ok_anti:
                n_anti += 1
                continue
            if np.max(np.abs(np.asarray(q_adj) - np.asarray(curr_q))) > NBV_MAX_JOINT_STEP:
                n_jump += 1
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

        rospy.loginfo(
            f"[NBV Search] brutos={len(raw_cands)} | r_base={n_rbase} | z_baixo={n_low} | visitada={n_visited} | "
            f"ee_geom={n_ee_geom} | testados_IK={len(stratified_cands)} -> ik_fail={n_ik} | "
            f"anti_fail={n_anti} | jump_fail={n_jump} | validas={len(evaluated)} "
            f"(alvo r_xy={float(np.hypot(tgt[0], tgt[1])):.3f} m)"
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
            # sem nenhuma leitura de OCR, ficar parado nao resolve: a histerese so vale depois de ler algo
            if self.best_episode_ocr_conf > 0.0 and not self.should_switch_view(best_view.utility, current_utility):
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
            keys = ("estimated_box_size", "_pinch_axis_pca", "_pinch_axis_ratio", "_box_top_z_est",
                    "_box_center_xy_est", "estimated_label_normal")
            saved_geom = {k: getattr(self, k, None) for k in keys}
            decision_nbv = self.observe_and_decide(step_idx=step_idx, target_3d=curr_target)
            episode_log.append(asdict(decision_nbv))
            latest_decision = decision_nbv

            rospy.loginfo(
                f"[NBV Vista #{view_iter + 1}] classe={decision_nbv.target_class} | "
                f"OCR_quadro={decision_nbv.matched_drug} (conf={self.last_ocr_confidence:.2f}) | "
                f"OCR_fundido={self.best_episode_drug} (conf={self.best_episode_ocr_conf:.2f})"
            )

            # Vistas oblíquas/distantes podem segmentar fundo junto com a caixa (no loop, uma
            # vista do NBV moveu o alvo 12 cm e jogou a tampa para z<0). So aceita a geometria
            # da vista nova se ela for consistente com a estimativa atual; senao, descarta.
            c_raw = decision_nbv.target_centroid_base_3d
            c_new = np.asarray(c_raw, dtype=np.float32) if c_raw is not None else np.full(3, np.nan, np.float32)
            consistent = (
                c_raw is not None
                and self.workspace.contains(c_new)
                and float(np.linalg.norm(c_new[:2] - curr_target[:2])) < NBV_TARGET_MAX_SHIFT_XY
                and abs(float(c_new[2] - curr_target[2])) < NBV_TARGET_MAX_SHIFT_Z
            )
            if consistent:
                curr_target = c_new
                self.sync_target_box_in_moveit(curr_target, self.estimated_box_size)
            else:
                for k, v in saved_geom.items():
                    setattr(self, k, v)
                rospy.logwarn(
                    f"[NBV] Geometria da vista #{view_iter + 1} inconsistente (centroide {np.round(c_new, 3)} vs "
                    f"alvo {np.round(curr_target, 3)}); mantendo a estimativa anterior (so o OCR desta vista conta)."
                )

            if self._is_ocr_confident(decision_nbv):
                rospy.loginfo(
                    f"[NBV] Rótulo confirmado ({self.best_episode_drug}, "
                    f"conf={self.best_episode_ocr_conf:.2f} >= {self.ocr_conf_thresh:.2f})! Encerrando NBV."
                )
                break

        return curr_target, latest_decision

    def _solve_6dof_grasp_ik(
        self,
        pos: Sequence[float],
        max_tilt_deg: float = 55.0,
        min_tilt_deg: float = 0.0,
        prefer: Optional[Tuple[float, str, float]] = None,
        avoid_collisions: bool = True,
        pinch_axis_world: Optional[np.ndarray] = None,
        max_pinch_misalign_deg: float = 25.0,
    ) -> Optional[Tuple[float, List[float], float, str, float, np.ndarray]]:
        """Busca orientacao 6-DOF da garra em `pos`, do menor tilt (vertical) ao maior.

        tilt e o angulo entre o eixo de aproximacao (z_ee) e a vertical para baixo:
        0 = pega por cima, 90 = pega lateral horizontal. Na altura da bancada o
        punho do Jaco so alcanca o alvo com tilt >= 65 graus (pega inclinada).
        `prefer=(tilt, modo, yaw)` tenta primeiro essa orientacao exata, para manter
        a mesma orientacao entre pre-pega, descida e elevacao (sem virar o punho).
        """
        if self.ik_srv is None or self.move_group is None:
            return None

        from scipy.spatial.transform import Rotation as Rot

        curr_q = self._wrap_joints_to_pi(self.move_group.get_current_joint_values())
        HOME_Q = [-0.83, 3.01, 1.07, -0.38, 0.98, 0.50]

        # passo de 30 graus: com solver numerico cada falha custa o timeout inteiro (0.05 s)
        yaws = tuple(float(y) for y in range(-180, 180, 30))
        closing_ee = self._gripper_closing_axis_ee() if pinch_axis_world is not None else None
        if closing_ee is not None:
            # yaws a cada 5 graus, so os alinhados ao eixo de pinca, do mais alinhado ao menos:
            # com passo de 30 graus a melhor opcao podia ficar ~25 graus torta e, numa caixa de
            # 6 cm, um dos dedos 2/3 caia em cima da tampa (caixa empurrada 7 cm e girada 30 graus)
            aligned = []
            for y in range(-180, 180, 5):
                c_w = Rot.from_quat(top_down_quaternion_xyzw(float(y))).apply(closing_ee)[:2]
                nc = float(np.linalg.norm(c_w))
                if nc < 0.3:
                    continue
                mis = float(np.degrees(np.arccos(min(1.0, abs(float(np.dot(c_w / nc, pinch_axis_world[:2])))))))
                if mis <= max_pinch_misalign_deg:
                    aligned.append((mis, float(y)))
            yaws = tuple(y for _, y in sorted(aligned))
        tilts_deg = tuple(float(t) for t in np.arange(min_tilt_deg, max_tilt_deg + 0.1, 5.0))
        phi = float(np.arctan2(pos[1], pos[0]))
        rad_out = np.array([np.cos(phi), np.sin(phi), 0.0])
        tang = np.array([-np.sin(phi), np.cos(phi), 0.0])

        # Eixos de inclinacao: radial p/ fora (punho recuado p/ base), radial p/ dentro, tangencial +/-
        tilt_modes = (
            ("rad_fora", tang, 1.0),
            ("rad_dentro", tang, -1.0),
            ("tang_pos", rad_out, 1.0),
            ("tang_neg", rad_out, -1.0),
        )

        best = None  # (score, q_adj, tilt, mode_name, yaw, z_axis_world)
        n_ik_fail = 0
        n_filtro = 0
        cos_pinch = float(np.cos(np.radians(max_pinch_misalign_deg)))
        n_pinch_skip = 0
        mode_axes = {"vertical": (tang, 0.0)}
        mode_axes.update({m: (ax, sg) for m, ax, sg in tilt_modes})

        # Passo 0: orientacao preferida (continuidade entre pre-pega / pega / elevacao)
        search: List[Tuple[float, Tuple[Tuple[str, np.ndarray, float], ...], Tuple[float, ...]]] = []
        if prefer is not None and prefer[1] in mode_axes:
            ax, sg = mode_axes[prefer[1]]
            search.append((float(prefer[0]), ((prefer[1], ax, sg),), (float(prefer[2]),)))
        for tilt in tilts_deg:
            modes = (("vertical", tang, 0.0),) if tilt == 0.0 else tilt_modes
            search.append((tilt, modes, yaws))

        for tilt, modes, yaw_list in search:
            for mode_name, rot_axis, sign in modes:
                R_tilt = Rot.from_rotvec(np.radians(sign * tilt) * rot_axis)
                for yaw in yaw_list:
                    R_total = R_tilt * Rot.from_quat(top_down_quaternion_xyzw(yaw))
                    quat = R_total.as_quat()
                    z_axis_world = R_total.apply([0.0, 0.0, 1.0])
                    if closing_ee is not None:
                        c_w = R_total.apply(closing_ee)[:2]
                        nc = float(np.linalg.norm(c_w))
                        if nc < 0.3 or abs(float(np.dot(c_w / nc, pinch_axis_world[:2]))) < cos_pinch:
                            n_pinch_skip += 1
                            continue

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

                    for seed in (curr_q, HOME_Q):
                        ik_joints = self._solve_ik_fast(
                            pose_goal, seed_joints=seed, avoid_collisions=avoid_collisions
                        )
                        if ik_joints is None:
                            n_ik_fail += 1
                            continue
                        ok, sigma_min, cost, q_adj = self.evaluate_ik_anti_contortion(ik_joints, curr_q)
                        if ok:
                            score = cost - 25.0 * sigma_min
                            if best is None or score < best[0]:
                                best = (score, [float(v) for v in q_adj], tilt, mode_name, yaw, z_axis_world,
                                        np.asarray(quat, dtype=float))
                            break
                        n_filtro += 1
            if best is not None:
                break
        if best is None:
            rospy.logwarn(
                f"[Grasp IK] xyz={np.round(pos, 3)} tilt=[{min_tilt_deg:.0f},{max_tilt_deg:.0f}]: sem solucao. "
                f"ik_fail={n_ik_fail} | rejeitadas_anti_contorcao={n_filtro} | fora_do_eixo_de_pinca={n_pinch_skip}"
            )
        return best

    def _gripper_closing_axis_ee(self) -> Optional[np.ndarray]:
        """Direcao de fechamento dos dedos no frame do efetuador, medida pelo TF:
        do dedo 1 ate o ponto medio dos dedos 2 e 3 (os dois do mesmo lado)."""
        cached = getattr(self, "_closing_axis_ee", None)
        if cached is not None:
            return cached
        try:
            ee = self.move_group.get_end_effector_link()
            tips = []
            for i in (1, 2, 3):
                t = self.tf_buffer.lookup_transform(
                    ee, f"j2n6s300_link_finger_tip_{i}", rospy.Time(0), rospy.Duration(1.0)
                ).transform.translation
                tips.append(np.array([t.x, t.y, t.z], dtype=float))
            axis = 0.5 * (tips[1] + tips[2]) - tips[0]
            axis[2] = 0.0  # so a componente perpendicular ao eixo de aproximacao (z_ee)
            n = float(np.linalg.norm(axis))
            if n < 1e-3:
                return None
            self._closing_axis_ee = axis / n
            rospy.loginfo(f"[Grasp] Eixo de fechamento dos dedos (frame EE): {np.round(self._closing_axis_ee, 3)}")
            return self._closing_axis_ee
        except Exception as exc:
            rospy.logwarn(f"[Grasp] Nao foi possivel medir o eixo dos dedos pelo TF: {exc}")
            return None

    def _box_pinch_axis_world(self) -> Optional[np.ndarray]:
        """Eixo horizontal MENOR da caixa (frame da base): os dedos devem fechar ao longo dele."""
        pca = getattr(self, "_pinch_axis_pca", None)
        if pca is not None:
            rospy.loginfo(
                f"[Grasp] Eixo menor da tampa (PCA): {np.round(pca, 2)} "
                f"(razao maior/menor={getattr(self, '_pinch_axis_ratio', 0.0):.2f})"
            )
            return pca
        size = getattr(self, "estimated_box_size", None)
        if size is None or len(size) < 2:
            return None
        sx, sy = float(size[0]), float(size[1])
        if abs(sx - sy) < 0.015:  # quase quadrada: qualquer eixo serve
            return None
        return np.array([1.0, 0.0, 0.0]) if sx < sy else np.array([0.0, 1.0, 0.0])

    def _solve_grasp_ik_banded(
        self,
        pos: Sequence[float],
        prefer: Optional[Tuple[float, str, float]] = None,
    ) -> Optional[Tuple[float, List[float], float, str, float, np.ndarray]]:
        """Pega por cima/pouco inclinada (0..60 graus) primeiro; inclinada/lateral (65..95) como fallback.
        Na escolha inicial (sem `prefer`) exige os dedos fechando no lado menor da caixa."""
        pinch = self._box_pinch_axis_world() if prefer is None else None
        # alinhamento estrito primeiro (12 graus), depois tolerante (25), depois livre
        attempts = [(pinch, 12.0), (pinch, 25.0), (None, 25.0)] if pinch is not None else [(None, 25.0)]
        for pinch_axis, mis_deg in attempts:
            best = self._solve_6dof_grasp_ik(
                pos, min_tilt_deg=GRASP_TILT_PRIMARY[0], max_tilt_deg=GRASP_TILT_PRIMARY[1],
                prefer=prefer, pinch_axis_world=pinch_axis, max_pinch_misalign_deg=mis_deg,
            )
            if best is None:
                best = self._solve_6dof_grasp_ik(
                    pos, min_tilt_deg=GRASP_TILT_FALLBACK[0], max_tilt_deg=GRASP_TILT_FALLBACK[1],
                    pinch_axis_world=pinch_axis, max_pinch_misalign_deg=mis_deg,
                )
            if best is not None:
                if pinch_axis is None and pinch is not None:
                    rospy.logwarn("[Grasp] Sem IK com os dedos no lado menor da caixa; usando orientacao livre.")
                return best
        return None

    def _solve_grasp_ik_without_box(self, pos: Sequence[float], cxyz: Sequence[float]):
        """O ponto de pega fica DENTRO da caixa: com ela na PlanningScene todo IK colide.
        Remove a caixa so durante a busca (mesa e demais obstaculos continuam valendo)."""
        removed = False
        if not self.dry_run and self.scene is not None:
            self.scene.remove_world_object(self.moveit_box_id)
            rospy.sleep(0.10)
            removed = True
        try:
            return self._solve_grasp_ik_banded(pos)
        finally:
            if removed:
                self.sync_target_box_in_moveit(list(cxyz), self.estimated_box_size)

    def move_ee_topdown(
        self,
        pos: Sequence[float],
        label: str = "EE TopDown",
        prefer: Optional[Tuple[float, str, float]] = None,
    ) -> bool:
        if self.dry_run or self.move_group is None:
            rospy.loginfo(
                f"[Dry-Run] [{label}] Alvo EE em {self.base_frame}: "
                f"xyz=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})"
            )
            return True
        if self.ik_srv is None:
            rospy.logerr(f"[{label}] /compute_ik indisponivel; nao ha como resolver a pega.")
            return False

        best = self._solve_grasp_ik_banded(pos, prefer=prefer)
        if best is None:
            r_xy = float(np.hypot(pos[0], pos[1]))
            rospy.logerr(
                f"[{label}] Nenhuma orientacao 6-DOF (tilt 0..{GRASP_TILT_FALLBACK[1]:.0f} graus) alcanca "
                f"xyz=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) (r_xy={r_xy:.3f}m). "
                f"Se persistir, aproxime a caixa para r_xy <= 0.45m."
            )
            return False

        rospy.loginfo(
            f"[{label}] tilt={best[2]:.0f} graus ({best[3]}), "
            f"yaw={best[4]:+.0f} graus, score={best[0]:.2f} -> "
            f"xyz=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})"
        )
        return self.move_joints_safe(best[1], label=label)

    def _grasp_ee_z_for_fingertips(self, cz: float, z_axis_world: np.ndarray) -> Optional[float]:
        """Altura do efetuador na pega vertical, pela geometria real dos dedos (URDF + malhas).

        FK dos dedos (frame do EE, h = altura acima do EE), garra aberta -> fechada:
          q=0.0: junta do meio h=+2.1 r=6.8 | PONTA h=-0.1 r=10.5
          q=0.6: junta do meio h=+0.5 r=4.8 | PONTA h=-3.5 r=6.7
          q=0.9: junta do meio h=+0.2 r=3.6 | PONTA h=-4.2 r=4.2
        O segmento distal aponta para FORA e para BAIXO: ao fechar, a ponta desce ate 4.2 cm
        abaixo do EE. Com o EE perto da mesa as pontas batiam na mesa e travavam em ~0 rad.
        No contato com a face (q~0.75) a junta do meio fica ~no nivel do EE: o EE precisa
        ficar acima da tampa (senao o segmento proximal bate na borda de cima).
        """
        sz = float(self.estimated_box_size[2])
        top = cz + 0.5 * sz
        top_pts = getattr(self, "_box_top_z_est", None)
        if top_pts is not None and top_pts > cz + 0.08:  # fundo da ROI (parede/impressora), nao a tampa
            rospy.logwarn(f"[Grasp] Tampa medida nos pontos z={top_pts:.3f} implausivel; ignorando.")
            top_pts = None
        if top_pts is not None and abs(top_pts - top) > 0.005:
            rospy.loginfo(
                f"[Grasp] Tampa medida nos pontos z={top_pts:.3f} (centroide+meia-altura dava {top:.3f}); "
                f"usando a maior"
            )
            top = max(top, float(top_pts))
        bottom = cz - 0.5 * sz  # = superficie da mesa
        ee_z = max(top + GRASP_EE_ABOVE_TOP, bottom + FINGERTIP_SWEEP_DROP + GRASP_TABLE_CLEARANCE)
        if abs(float(z_axis_world[2])) < 0.9:
            rospy.logwarn("[Grasp] Pega inclinada: regra de altura calibrada para pega vertical.")
        rospy.loginfo(
            f"[Grasp] Altura da pega: EE em z={ee_z:.3f} (tampa z={top:.3f}, mesa z={bottom:.3f}) -> "
            f"pontas descem ate z~{ee_z - FINGERTIP_SWEEP_DROP:.3f} ao fechar e tocam a face lateral "
            f"em z~{ee_z - 0.039:.3f}"
        )
        return float(ee_z)

    def _log_fingertips_vs_box(self, center: Sequence[float], when: str) -> None:
        """Diagnostico da pega: onde estao as pontas dos dedos em relacao a caixa estimada."""
        try:
            c = np.asarray(center, dtype=float)
            sx, sy, sz = [float(v) for v in self.estimated_box_size]
            parts = []
            for i in (1, 2, 3):
                t = self.tf_buffer.lookup_transform(
                    self.base_frame, f"j2n6s300_link_finger_tip_{i}", rospy.Time(0), rospy.Duration(1.0)
                ).transform.translation
                d = np.array([t.x, t.y, t.z]) - c
                parts.append(f"tip{i}: dxy={np.hypot(d[0], d[1]) * 100:.1f}cm dz={d[2] * 100:+.1f}cm")
            rospy.loginfo(
                f"[Grasp Diag] {when} | caixa: centro z={c[2]:.3f}, topo z={c[2] + sz / 2:.3f}, "
                f"meia-largura ~{min(sx, sy) * 50:.1f}cm | " + " | ".join(parts)
            )
        except Exception as exc:
            rospy.logwarn(f"[Grasp Diag] TF dos dedos indisponivel: {exc}")

    def _fingers_holding_object(self) -> Tuple[bool, float]:
        """Dedos parados no meio do curso = travados pela caixa. ~0.2 = nao fecharam
        (bloqueados em cima da caixa); ~1.2 = fecharam no vazio."""
        if self.dry_run or self.gripper_group is None:
            return True, 0.0
        vals = list(self.gripper_group.get_current_joint_values())
        mean_f = float(sum(vals) / max(len(vals), 1))
        return FINGER_HOLD_RANGE[0] <= mean_f <= FINGER_HOLD_RANGE[1], mean_f

    def _set_gripper_direct(
        self, open_gripper: bool, named_target: str, squeeze: bool = False, wide: bool = False
    ) -> Optional[bool]:
        """Comanda os dedos direto no controlador de trajetoria (sem MoveIt).

        Pelo MoveIt, o monitor de duracao aborta (TIMED_OUT) porque os dedos do Gazebo
        sao mais lentos que a trajetoria planejada, e o stop() cancela o movimento.
        Ao FECHAR, o alvo fica ativo (goal_time_tolerance longo): o controlador continua
        empurrando os dedos contra a caixa durante a elevacao, em vez de 'segurar' na
        posicao de contato com forca ~zero. Retorna None se o controlador nao existir.
        """
        try:
            import actionlib
            from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
            from trajectory_msgs.msg import JointTrajectoryPoint

            client = getattr(self, "_finger_client", None)
            if client is None:
                client = actionlib.SimpleActionClient(
                    "/j2n6s300/effort_finger_trajectory_controller/follow_joint_trajectory",
                    FollowJointTrajectoryAction,
                )
                if not client.wait_for_server(rospy.Duration(2.0)):
                    rospy.logwarn("[Grasp] effort_finger_trajectory_controller indisponivel; usando MoveIt.")
                    self._finger_client = False
                    return None
                self._finger_client = client
            elif client is False:
                return None

            names = list(self.gripper_group.get_active_joints())
            target = self.gripper_group.get_named_target_values(named_target)
            goal_pos = [float(target[n]) for n in names]
            if open_gripper and wide:
                # abertura maxima (limite inferior das juntas dos dedos): com 'Open' (~0.2 rad)
                # a abertura e pouco maior que a caixa e os dedos raspam nas bordas da tampa
                lows = []
                for n in names:
                    try:
                        lows.append(max(float(self.robot_commander.get_joint(n).min_bound()), 0.0))
                    except Exception:
                        lows.append(0.0)
                goal_pos = lows
                target = dict(zip(names, goal_pos))
            if not open_gripper and squeeze:
                # alvo alem do contato = forca de aperto. SO na pega: no vazio os dedos se
                # cruzam e o MoveIt ve auto-colisao (START_STATE_IN_COLLISION)
                goal_pos = [v + 0.15 for v in goal_pos]
            from control_msgs.msg import JointTolerance

            def send(duration: float, positions: Optional[Sequence[float]] = None) -> None:
                goal = FollowJointTrajectoryGoal()
                goal.trajectory.joint_names = names
                pt = JointTrajectoryPoint()
                pt.positions = list(goal_pos if positions is None else positions)
                pt.velocities = [0.0] * len(names)
                pt.time_from_start = rospy.Duration(duration)
                goal.trajectory.points = [pt]
                # tolerancia de tempo longa: o controlador continua empurrando os dedos
                # (ao fechar, isso mantem o aperto na caixa durante a elevacao)
                goal.goal_time_tolerance = rospy.Duration(3600.0)
                # SEM tolerancia de trajetoria: com a do yaml (0.05 rad) o controlador ABORTA
                # quando o dedo trava na caixa e passa a segurar a posicao atual = forca zero
                goal.path_tolerance = [JointTolerance(name=n, position=10.0) for n in names]
                goal.goal_tolerance = [JointTolerance(name=n, position=10.0) for n in names]
                client.send_goal(goal)

            # Nao confia no resultado da acao: os dedos do Gazebo ficam atras da trajetoria e
            # o controlador aborta no meio do curso. Acompanha a posicao real e reenvia.
            def read() -> List[float]:
                return [float(v) for v in self.gripper_group.get_current_joint_values()]

            if not open_gripper:
                return self._close_fingers_balanced(send, read, names, goal_pos)

            send(2.5)
            t0 = rospy.get_time()
            last = read()
            last_change = rospy.get_time()
            n_resend = 0
            while not rospy.is_shutdown() and (rospy.get_time() - t0) < 12.0:
                rospy.sleep(0.25)
                cur = read()
                if open_gripper and max(abs(c - g) for c, g in zip(cur, goal_pos)) < 0.08:
                    break
                if max(abs(c - l) for c, l in zip(cur, last)) > 0.01:
                    last_change = rospy.get_time()
                last = cur
                if (rospy.get_time() - last_change) > 0.8 and (rospy.get_time() - t0) > 1.0:  # dedos parados
                    if not open_gripper:
                        break  # fechou ate o contato (ou ate o fim do curso)
                    if n_resend >= 3:
                        break
                    n_resend += 1
                    rospy.logwarn(f"[Grasp] Dedos parados em {np.round(cur, 3)}; reenviando ABRIR ({n_resend}/3).")
                    send(1.5)
                    last_change = rospy.get_time()

            final_vals = list(self.gripper_group.get_current_joint_values())
            mean_angle = float(sum(final_vals) / max(len(final_vals), 1))
            if open_gripper:
                ok = max(abs(v - float(target[n])) for n, v in zip(names, final_vals)) < 0.12
            else:
                ok = mean_angle >= FINGER_HOLD_RANGE[0]
            rospy.loginfo(
                f"[Grasp] Garra {'ABRIR' if open_gripper else 'FECHAR'} (direto no controlador): "
                f"{'OK' if ok else 'FALHOU'} (juntas={[round(v, 3) for v in final_vals]})"
            )
            return ok
        except Exception as exc:
            rospy.logwarn(f"[Grasp] Comando direto da garra falhou ({exc}); usando MoveIt.")
            return None

    def _close_fingers_balanced(self, send, read, names: Sequence[str], close_pos: Sequence[float]) -> bool:
        """Fecha devagar ate cada dedo travar (contato) e entao segura em contato + delta.

        Alvo fixo em 'Close' satura os 3 dedos (2 N.m cada): o dedo 1, sozinho de um lado,
        perde para os dedos 2+3 e a caixa o empurra para fora do curso (juntas negativas).
        """
        q0 = read()
        send(FINGER_CLOSE_RAMP_S, close_pos)
        t0 = rospy.get_time()
        hist: List[Tuple[float, List[float]]] = [(t0, q0)]
        contact_q: List[Optional[float]] = [None] * len(names)
        while not rospy.is_shutdown() and (rospy.get_time() - t0) < FINGER_CLOSE_RAMP_S + 3.0:
            rospy.sleep(0.1)
            now = rospy.get_time()
            cur = read()
            hist.append((now, cur))
            past = [q for (t, q) in hist if now - t >= 0.4]
            if not past or (now - t0) < 1.0:
                continue
            ref = past[-1]
            for i in range(len(names)):
                stalled = abs(cur[i] - ref[i]) < 0.01
                if contact_q[i] is None and stalled:
                    contact_q[i] = cur[i]
            if all(c is not None for c in contact_q):
                break
        cur = read()
        hold = []
        for i in range(len(names)):
            if cur[i] >= float(close_pos[i]) - 0.10:  # fechou no vazio: nao cruza os dedos
                hold.append(float(close_pos[i]))
            else:
                hold.append(float(np.clip(cur[i] + FINGER_GRIP_DELTA, 0.0, close_pos[i])))
        send(0.4, hold)
        rospy.sleep(1.2)  # deixa o aperto equilibrar (e o grasp_fix contar os contatos)
        final_vals = read()
        mean_angle = float(np.mean(final_vals))
        ok = FINGER_HOLD_RANGE[0] <= mean_angle <= FINGER_HOLD_RANGE[1] and min(final_vals) > 0.05
        rospy.loginfo(
            f"[Grasp] Garra FECHAR (balanceado): contato={[None if c is None else round(c, 3) for c in contact_q]} "
            f"-> alvo de aperto={[round(v, 3) for v in hold]} -> final={[round(v, 3) for v in final_vals]} "
            f"({'segurando' if ok else ('fechou no vazio' if mean_angle > FINGER_HOLD_RANGE[1] else 'NAO segurando')})"
        )
        return ok

    def set_gripper(self, open_gripper: bool, squeeze: bool = False, wide: bool = False) -> bool:
        state_str = "ABRIR" if open_gripper else "FECHAR"
        named_target = "Open" if open_gripper else "Close"

        if self.dry_run or self.gripper_group is None:
            rospy.loginfo(f"[Dry-Run] Garra: {state_str} (alvo nomeado='{named_target}').")
            return True

        direct = self._set_gripper_direct(open_gripper, named_target, squeeze=squeeze, wide=wide)
        if direct is not None:
            return direct

        try:
            self.gripper_group.set_start_state_to_current_state()
            self.gripper_group.set_named_target(named_target)
            ok = bool(self.gripper_group.go(wait=True))
            self.gripper_group.stop()
            self.gripper_group.clear_pose_targets()
            rospy.sleep(0.20)

            final_vals = list(self.gripper_group.get_current_joint_values())
            if open_gripper:
                # o controlador pode abortar no meio do curso: reenvia e confere a posicao real
                target = self.gripper_group.get_named_target_values(named_target)
                names = self.gripper_group.get_active_joints()
                for attempt in range(3):
                    err = max(abs(v - target[n]) for n, v in zip(names, final_vals))
                    ok = err < 0.10
                    if ok:
                        break
                    rospy.logwarn(f"[Grasp] Garra a {err:.2f} rad do alvo; nova tentativa {attempt + 1}/3.")
                    self.gripper_group.set_start_state_to_current_state()
                    self.gripper_group.set_named_target(named_target)
                    self.gripper_group.go(wait=True)
                    self.gripper_group.stop()
                    rospy.sleep(0.50)
                    final_vals = list(self.gripper_group.get_current_joint_values())
                    ok = max(abs(v - target[n]) for n, v in zip(names, final_vals)) < 0.10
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

    def observe_and_decide(self, step_idx: int, target_3d: Optional[Sequence[float]] = None):
        rgb, depth = self.wait_for_frames()
        T_base_cam, _ = self.lookup_transforms()
        self.controller.T_base_cam = T_base_cam

        geom_before = self._box_geometry()
        valid_items = self.detect_workspace_targets(rgb, depth, T_base_cam)
        if target_3d is not None and valid_items:
            tracked = self._select_tracked_item(valid_items, target_3d, T_base_cam)
            if len(valid_items) > 1 or tracked is None:
                rospy.loginfo(
                    f"[Alvo] {len(valid_items)} deteccoes no quadro; "
                    + ("nenhuma corresponde ao alvo" if tracked is None
                       else f"usando {tracked[0].label_name} ({tracked[0].score:.2f}) em {np.round(tracked[1], 3)}")
                )
            valid_items = [] if tracked is None else [tracked]
            self._set_box_geometry(geom_before if tracked is None else tracked[0].geometry)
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
            # bbox_xyxy esta na imagem bruta; recortar rgb_upright com ela cortava o rotulo ao meio
            x1, y1, x2, y2 = [int(round(v)) for v in det.bbox_level]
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
        if best_drug is not None and best_conf > 0.0 and best_conf >= self.best_episode_ocr_conf:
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
        if getattr(decision, "matched_drug", None) and self.last_ocr_confidence > 0.0 and not self.last_matched_drug:
            self.last_matched_drug = decision.matched_drug
            if self.best_episode_drug is None:
                self.best_episode_drug = decision.matched_drug
        img_out = cfg.NBV_OUTPUT_DIR / f"gazebo_step{step_idx:02d}_2d.png"
        save_annotated_2d(rgb, detections, ocr_results, decision, img_out)
        return decision

    def _gazebo_box_truth_base(self) -> Optional[Tuple[np.ndarray, np.ndarray, Tuple[float, float, float], np.ndarray]]:
        """Pose REAL da caixa no frame da base (Gazebo): centro, rotacao, extensoes alinhadas
        a base e eixo horizontal menor (para os dedos). So para diagnostico / --grasp-only."""
        try:
            from gazebo_msgs.msg import ModelStates
            from scipy.spatial.transform import Rotation as Rot

            st = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=2.0)

            def T_of(pose):
                T = np.eye(4)
                q = pose.orientation
                T[:3, :3] = Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
                T[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
                return T

            names = list(st.name)
            robot = next((n for n in names if n in ("jaco", "j2n6s300") or "j2n6s300" in n), None)
            if robot is None or self.moveit_box_id not in names:
                return None
            T_world_robot = T_of(st.pose[names.index(robot)])
            T_world_box = T_of(st.pose[names.index(self.moveit_box_id)])
            T_root_base = np.eye(4)
            for parent in ("root", "world"):
                try:
                    tr = self.tf_buffer.lookup_transform(parent, self.base_frame, rospy.Time(0), rospy.Duration(1.0))
                    t, q = tr.transform.translation, tr.transform.rotation
                    T_root_base = quat_to_matrix_4x4(t.x, t.y, t.z, q.x, q.y, q.z, q.w)
                    break
                except Exception:
                    continue
            T_base_box = np.linalg.inv(T_world_robot @ T_root_base) @ T_world_box
            R = T_base_box[:3, :3]
            dims = np.asarray(BOX_DIMS_MODEL, dtype=float)
            ext = np.abs(R) @ dims
            horiz = [i for i in range(3) if abs(R[2, i]) < 0.5]
            pinch = None
            if horiz:
                i_min = min(horiz, key=lambda i: dims[i])
                a = np.array([R[0, i_min], R[1, i_min], 0.0])
                pinch = a / (np.linalg.norm(a) + 1e-9)
            return T_base_box[:3, 3].copy(), R, (float(ext[0]), float(ext[1]), float(ext[2])), pinch
        except Exception as exc:
            rospy.logwarn(f"[Gazebo Truth] Nao foi possivel ler a pose real da caixa: {exc}")
            return None

    def _grasp_center_offset_world(self, grasp_quat: np.ndarray) -> Optional[np.ndarray]:
        """Deslocamento horizontal (frame da base) do centro da abertura dos dedos em relacao
        ao efetuador. O dedo 1 fica de um lado e os dedos 2-3 do outro: o ponto onde eles se
        encontram NAO fica no eixo do efetuador."""
        try:
            from scipy.spatial.transform import Rotation as Rot

            ee = self.move_group.get_end_effector_link()
            tips = []
            for i in (1, 2, 3):
                t = self.tf_buffer.lookup_transform(
                    ee, f"j2n6s300_link_finger_tip_{i}", rospy.Time(0), rospy.Duration(1.0)
                ).transform.translation
                tips.append(np.array([t.x, t.y, t.z]))
            center_ee = 0.5 * (tips[0] + 0.5 * (tips[1] + tips[2]))
            off = Rot.from_quat(grasp_quat).apply(center_ee)
            off[2] = 0.0
            return off
        except Exception as exc:
            rospy.logwarn(f"[Grasp] Nao foi possivel medir o centro da abertura dos dedos: {exc}")
            return None

    def _grasp_and_lift(self, cx: float, cy: float, cz: float) -> bool:
        """Etapa 4 isolada (usada no episodio completo e no modo --grasp-only)."""
        rospy.loginfo("\n==================== ETAPA 4: PEGA E ELEVAÇÃO (GRASP & LIFT) ====================")
        truth = self._gazebo_box_truth_base()
        if truth is not None:
            c_true, _, ext_true, pinch_true = truth
            self._ep["erro_percepcao_dxy_cm"] = round(float(np.hypot(cx - c_true[0], cy - c_true[1])) * 100, 2)
            self._ep["erro_percepcao_dz_cm"] = round(float(cz - c_true[2]) * 100, 2)
            pinch_est = getattr(self, "_pinch_axis_pca", None)
            if pinch_true is not None and pinch_est is not None:
                ang = np.degrees(np.arccos(min(1.0, abs(float(np.dot(pinch_true[:2], pinch_est[:2]))))))
                self._ep["erro_eixo_pinca_graus"] = round(float(ang), 1)
                rospy.loginfo(
                    f"[Gazebo Truth] eixo de pinca: estimado={np.round(pinch_est[:2], 2)} real={np.round(pinch_true[:2], 2)} "
                    f"-> erro={ang:.0f} graus (tolerancia da pega: 25)"
                )
            rospy.loginfo(
                f"[Gazebo Truth] caixa real: centro={np.round(c_true, 3)} ext={np.round(ext_true, 3)} | "
                f"erro da percepcao: dxy={np.hypot(cx - c_true[0], cy - c_true[1]) * 100:.1f} cm, "
                f"dz={(cz - c_true[2]) * 100:+.1f} cm | tampa real z={c_true[2] + 0.5 * ext_true[2]:.3f}, "
                f"medida nos pontos z={getattr(self, '_box_top_z_est', float('nan')):.3f}"
            )
        c_top = getattr(self, "_box_center_xy_est", None)
        if c_top is not None:
            shift = float(np.hypot(c_top[0] - cx, c_top[1] - cy))
            if shift < GRASP_CENTER_MAX_SHIFT:
                rospy.loginfo(
                    f"[Grasp] Centro da tampa (retangulo) em ({c_top[0]:.3f}, {c_top[1]:.3f}): "
                    f"corrige o centroide da ROI em {shift * 100:.1f} cm"
                )
                cx, cy = float(c_top[0]), float(c_top[1])
            else:
                rospy.logwarn(f"[Grasp] Centro da tampa {shift * 100:.1f} cm longe do centroide; ignorando.")
            if truth is not None:
                rospy.loginfo(
                    f"[Gazebo Truth] erro do centro usado na pega: "
                    f"{np.hypot(cx - truth[0][0], cy - truth[0][1]) * 100:.1f} cm"
                )
                self._ep["erro_centro_pega_cm"] = round(float(np.hypot(cx - truth[0][0], cy - truth[0][1])) * 100, 2)
        grasp_pos = [cx, cy, max(cz + self.grasp_z_offset, 0.045)]
        r_box = float(np.hypot(cx, cy))
        rospy.loginfo(f"[Grasp] Alvo r_xy={r_box:.3f} m (envelope mapeado no diag_ik: r_xy ~0.42 m)")
        grasp_sol = self._solve_grasp_ik_without_box(grasp_pos, (cx, cy, cz))
        # o filtro anti-contorcao depende da postura atual: tenta de novo a partir do Home
        if grasp_sol is None and not self.dry_run and self.move_group is not None:
            rospy.logwarn("[Grasp] Sem IK na postura atual; voltando ao Home e tentando de novo.")
            if self.go_to_home_ready_pose():
                grasp_sol = self._solve_grasp_ik_without_box(grasp_pos, (cx, cy, cz))
        grasp_prefer: Optional[Tuple[float, str, float]] = None
        if grasp_sol is not None:
            grasp_prefer = (float(grasp_sol[2]), str(grasp_sol[3]), float(grasp_sol[4]))
            rospy.loginfo(
                f"[Grasp] Orientacao escolhida: tilt={grasp_sol[2]:.0f} graus ({grasp_sol[3]}), yaw={grasp_sol[4]:+.0f} graus"
            )
            # Recua 13 cm ao longo do proprio eixo de aproximacao da garra (-z_ee).
            # Com pega inclinada/lateral o recuo e quase horizontal: so garante uma
            # folga minima acima do ponto de pega, sem desviar da linha de aproximacao.
            z_ee = grasp_sol[5]
            pre_vec = np.asarray(grasp_pos, dtype=float) - 0.13 * z_ee
            if float(grasp_sol[2]) >= GRASP_LATERAL_TILT:
                pre_z = max(float(pre_vec[2]), float(grasp_pos[2]) + 0.03)
            else:
                pre_z = max(float(pre_vec[2]), cz + 0.12, 0.18)
            pre_grasp_pos = [float(pre_vec[0]), float(pre_vec[1]), pre_z]
        else:
            pre_grasp_pos = [cx, cy, max(cz + 0.16, 0.20)]
        lift_pos = [cx, cy, max(cz + 0.22, 0.26)]

        if not self.set_gripper(open_gripper=True, wide=True):
            rospy.logerr("[Grasp] Garra nao abriu; abortando a pega.")
            return False
        if grasp_sol is not None:
            # o frame j2n6s300_end_effector NAO fica nas pontas dos dedos: ajusta a altura
            # para que as PONTAS (medidas pelo TF, garra aberta) fiquem na altura certa
            z_fix = self._grasp_ee_z_for_fingertips(cz, np.asarray(grasp_sol[5], dtype=float))
            if z_fix is not None:
                grasp_pos = [grasp_pos[0], grasp_pos[1], z_fix]
            off = self._grasp_center_offset_world(grasp_sol[6])
            if off is not None:
                rospy.loginfo(
                    f"[Grasp] Centro da abertura dos dedos a ({off[0] * 100:+.1f}, {off[1] * 100:+.1f}) cm do "
                    f"efetuador -> deslocando a pega para centralizar os dedos na caixa"
                )
                grasp_pos = [grasp_pos[0] - off[0], grasp_pos[1] - off[1], grasp_pos[2]]
                pre_grasp_pos = [pre_grasp_pos[0] - off[0], pre_grasp_pos[1] - off[1], pre_grasp_pos[2]]
        if self.move_ee_topdown(pre_grasp_pos, label="Pré-Pega (Pre-Grasp)", prefer=grasp_prefer):
            if not self.dry_run and self.scene is not None:
                self.scene.remove_world_object(self.moveit_box_id)
                rospy.sleep(0.10)
            if self.move_ee_topdown(grasp_pos, label="Descida Final (Grasp)", prefer=grasp_prefer):
                # sem aperto extra: com o gazebo_grasp_fix o contato basta, e empurrar alem
                # do contato fazia o ODE ejetar a caixa
                self._log_fingertips_vs_box((cx, cy, cz), "antes de fechar")
                truth0 = self._gazebo_box_truth_base()
                self.set_gripper(open_gripper=False, squeeze=False)
                self._log_fingertips_vs_box((cx, cy, cz), "depois de fechar")
                truth1 = self._gazebo_box_truth_base()
                if truth0 is not None and truth1 is not None:
                    d = truth1[0] - truth0[0]
                    cos_t = float(np.clip(np.trace(truth0[1].T @ truth1[1]) * 0.5 - 0.5, -1.0, 1.0))
                    rospy.loginfo(
                        f"[Gazebo Truth] caixa ao fechar: deslocou dxy={np.hypot(d[0], d[1]) * 100:.1f} cm "
                        f"(dx={d[0] * 100:+.1f}, dy={d[1] * 100:+.1f}), dz={d[2] * 100:+.1f} cm, "
                        f"girou {np.degrees(np.arccos(cos_t)):.0f} graus"
                    )
                held, mean_f = self._fingers_holding_object()
                if not held:
                    rospy.logerr(
                        f"[Grasp] Dedos nao seguram a caixa (media={mean_f:.2f} rad; "
                        f"segurando = {FINGER_HOLD_RANGE[0]:.2f}..{FINGER_HOLD_RANGE[1]:.2f}). "
                        f"Abrindo e recuando sem levantar."
                    )
                    self.set_gripper(open_gripper=True)
                    self.move_ee_topdown(pre_grasp_pos, label="Recuo (Pre-Grasp)", prefer=grasp_prefer)
                    self.sync_target_box_in_moveit([cx, cy, cz], self.estimated_box_size)
                else:
                    self.sync_target_box_in_moveit([cx, cy, cz], self.estimated_box_size)
                    self.attach_target_box_to_gripper(attach=True)
                    if self.move_ee_topdown(lift_pos, label="Elevação (Lift)", prefer=grasp_prefer):
                        truth2 = self._gazebo_box_truth_base()
                        if truth1 is not None and truth2 is not None:
                            rise = float(truth2[0][2] - truth1[0][2])
                            rospy.loginfo(f"[Gazebo Truth] caixa real subiu {rise * 100:+.1f} cm com o lift")
                            self._ep["caixa_subiu_cm"] = round(rise * 100, 1)
                            if rise < LIFT_MIN_RISE:
                                rospy.logerr(
                                    f"[FALHA] O braco subiu mas a caixa real ficou para tras "
                                    f"(subiu {rise * 100:.1f} cm < {LIFT_MIN_RISE * 100:.0f} cm)."
                                )
                                return False
                        rospy.loginfo(
                            f"[SUCESSO] Objeto capturado e elevado em ({cx:.3f}, {cy:.3f}, {cz:.3f}) | "
                            f"Medicamento={self.best_episode_drug} (conf={self.best_episode_ocr_conf:.2f})!"
                        )
                        self._last_grasp = {"ee_z": float(grasp_pos[2]), "prefer": grasp_prefer, "lift_z": float(lift_pos[2])}
                        return True
            else:
                self.sync_target_box_in_moveit([cx, cy, cz], self.estimated_box_size)
        return False

    def _place_and_return(self) -> bool:
        """Etapa 5 (colocar a caixa no destino) + Etapa 6 (voltar ao Home)."""
        rospy.loginfo("\n==================== ETAPA 5: TRANSPORTE E COLOCAÇÃO (PLACE) ====================")
        g = getattr(self, "_last_grasp", None)
        if g is None:
            return False
        px, py = float(self.place_xy[0]), float(self.place_xy[1])
        prefer = g["prefer"]
        # a caixa esta presa na mesma posicao relativa ao EE da pega: com a mesa na mesma
        # altura, o EE da pega + folga deixa o fundo da caixa ~1 cm acima da mesa
        place_z = g["ee_z"] + PLACE_TABLE_CLEARANCE
        above_z = g["lift_z"]
        truth_init = getattr(self, "_truth_before_grasp", None)

        placed = False
        if self.move_ee_topdown([px, py, above_z], label="Transporte (Pre-Place)", prefer=prefer):
            # a caixa presa no MoveIt tem o tamanho ESTIMADO: na descida ela 'colidiria' com a mesa
            if not self.dry_run and self.scene is not None:
                self.attach_target_box_to_gripper(attach=False)
                self.scene.remove_world_object(self.moveit_box_id)
                rospy.sleep(0.10)
            if self.move_ee_topdown([px, py, place_z], label="Descida (Place)", prefer=prefer):
                self.set_gripper(open_gripper=True)
                rospy.sleep(0.5)
                placed = True
            else:
                rospy.logerr("[Place] Descida ao destino falhou; soltando a caixa no alto nao e seguro, mantendo presa.")
            self.move_ee_topdown([px, py, above_z], label="Recuo (Place)", prefer=prefer)
        else:
            rospy.logerr(f"[Place] Sem caminho ate o destino ({px:.3f}, {py:.3f}).")

        truth = self._gazebo_box_truth_base()
        ok = False
        if truth is not None:
            c, R, ext, _ = truth
            err = float(np.hypot(c[0] - px, c[1] - py))
            tilt = float("nan")
            if truth_init is not None:
                up_init = truth_init[1].T @ np.array([0.0, 0.0, 1.0])
                up_now = R.T @ np.array([0.0, 0.0, 1.0])
                tilt = float(np.degrees(np.arccos(np.clip(float(np.dot(up_init, up_now)), -1.0, 1.0))))
            on_table = abs(float(c[2]) - 0.5 * float(ext[2])) < 0.02
            ok = placed and err <= PLACE_MAX_ERR and on_table and (np.isnan(tilt) or tilt < 15.0)
            self._ep.update(
                erro_colocacao_cm=round(err * 100, 1), inclinacao_final_graus=round(tilt, 1),
                caixa_na_mesa=bool(on_table),
            )
            rospy.loginfo(
                f"[Gazebo Truth] caixa no destino: centro={np.round(c, 3)} | erro={err * 100:.1f} cm "
                f"(max {PLACE_MAX_ERR * 100:.0f}) | inclinacao={tilt:.0f} graus | na mesa={on_table}"
            )
            # caixa no destino vira obstaculo para a volta ao Home
            self.sync_target_box_in_moveit([float(c[0]), float(c[1]), float(c[2])], tuple(float(v) for v in ext))
        self._ep["colocou"] = bool(ok)
        rospy.loginfo(f"[{'SUCESSO' if ok else 'FALHA'}] Colocacao em ({px:.3f}, {py:.3f}).")

        rospy.loginfo("\n==================== ETAPA 6: RETORNO À POSIÇÃO INICIAL ====================")
        home_ok = self.go_to_home_ready_pose() or self.go_to_home_ready_pose()
        if home_ok:
            self.set_gripper(open_gripper=False)
        self._ep["voltou_home"] = bool(home_ok)
        return ok and home_ok

    def _record_box_reset_pose(self) -> None:
        """Guarda a pose inicial da caixa no Gazebo (frame world) para os resets entre episodios."""
        try:
            from gazebo_msgs.msg import ModelStates

            st = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=3.0)
            self._box_reset_pose = st.pose[list(st.name).index(self.moveit_box_id)]
            p = self._box_reset_pose.position
            rospy.loginfo(f"[Reset] Pose inicial da caixa guardada (world): ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})")
        except Exception as exc:
            self._box_reset_pose = None
            rospy.logwarn(f"[Reset] Nao foi possivel guardar a pose da caixa: {exc}")

    def _reset_box(self, jitter: bool) -> None:
        """Recoloca a caixa na pose inicial (reset do cenario pelo simulador, entre episodios)."""
        pose0 = getattr(self, "_box_reset_pose", None)
        if pose0 is None:
            return
        try:
            import copy

            from gazebo_msgs.msg import ModelState
            from gazebo_msgs.srv import SetModelState
            from scipy.spatial.transform import Rotation as Rot

            msg = ModelState()
            msg.model_name = self.moveit_box_id
            msg.reference_frame = "world"
            msg.pose = copy.deepcopy(pose0)
            msg.pose.position.z += 0.003  # solta de leve, sem nascer dentro da mesa
            desc = "pose original"
            if jitter:
                rng = np.random.default_rng()
                dx, dy = rng.uniform(-0.03, 0.03, 2)
                dyaw = float(rng.uniform(-20.0, 20.0))
                msg.pose.position.x += float(dx)
                msg.pose.position.y += float(dy)
                q0 = pose0.orientation
                q = (Rot.from_euler("z", dyaw, degrees=True) * Rot.from_quat([q0.x, q0.y, q0.z, q0.w])).as_quat()
                msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = q
                desc = f"pose original + jitter (dx={dx * 100:+.1f} cm, dy={dy * 100:+.1f} cm, yaw={dyaw:+.0f} graus)"
            rospy.wait_for_service("/gazebo/set_model_state", timeout=2.0)
            rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)(msg)
            rospy.sleep(1.0)  # deixa a caixa assentar
            rospy.loginfo(f"[Reset] Caixa recolocada: {desc}")
        except Exception as exc:
            rospy.logwarn(f"[Reset] Falha ao recolocar a caixa: {exc}")

    def run_episodes(self, n: int, jitter: bool = False) -> None:
        """Loop de N episodios (pegar -> colocar -> voltar), com reset da caixa entre eles."""
        if not self.dry_run:
            truth = self._gazebo_box_truth_base()
            if truth is not None and not self.workspace.contains(truth[0]):
                rospy.logerr(
                    f"[Reset] A caixa esta fora da area de busca ({np.round(truth[0], 3)}), provavelmente no destino "
                    f"da colocacao. Recoloque-a antes do loop: rosrun jaco_sim sync_gazebo_lab.py <cima|lado> && "
                    f"rosrun jaco_sim planning_scene_lab.py <cima|lado>"
                )
                return
            self._record_box_reset_pose()
        results = []
        for i in range(1, n + 1):
            if rospy.is_shutdown():
                break
            rospy.loginfo(f"\n#################### EPISÓDIO {i}/{n} ####################")
            if i > 1 and not self.dry_run:
                self.attach_target_box_to_gripper(attach=False)
                self.set_gripper(open_gripper=True)  # solta a caixa se um episodio anterior falhou com ela presa
                self._reset_box(jitter)  # o Home fica a cargo do proprio episodio (Etapa 0)
            self.episode_index = i
            res = self.run_episode()
            res["episodio"] = i
            results.append(res)
            rospy.loginfo(f"[Episodio {i}] resultado: {res}")

        out = cfg.NBV_OUTPUT_DIR / "gazebo_nbv_episodios.json"
        with open(out, "w", encoding="utf-8") as f:
            json.dump(results, f, indent=2, ensure_ascii=False)

        def rate(key: str) -> str:
            k = sum(1 for r in results if r.get(key))
            return f"{k}/{len(results)}"

        def mean(key: str) -> str:
            v = [r[key] for r in results if isinstance(r.get(key), (int, float)) and not np.isnan(r[key])]
            return f"{np.mean(v):.1f} (n={len(v)})" if v else "-"

        rospy.loginfo(
            "\n==================== RESUMO DOS EPISÓDIOS ====================\n"
            f"  alvo detectado:      {rate('detectou')}\n"
            f"  OCR confirmado:      {rate('ocr_ok')}\n"
            f"  NBV acionado:        {rate('nbv_acionado')}\n"
            f"  pega + elevacao:     {rate('pegou')}\n"
            f"  colocacao:           {rate('colocou')}\n"
            f"  voltou ao Home:      {rate('voltou_home')}\n"
            f"  erro percepcao dxy:  {mean('erro_percepcao_dxy_cm')} cm\n"
            f"  erro eixo de pinca:  {mean('erro_eixo_pinca_graus')} graus\n"
            f"  erro colocacao:      {mean('erro_colocacao_cm')} cm\n"
            f"  tempo por episodio:  {mean('tempo_s')} s\n"
            f"  -> detalhes em {out}"
        )

    def run_episode(self) -> dict:
        self._ep = {"detectou": False, "ocr_ok": False, "nbv_acionado": False, "pegou": False,
                    "colocou": False, "voltou_home": False}
        self._last_grasp = None
        for k in ("_pinch_axis_pca", "_box_top_z_est", "_box_center_xy_est"):
            setattr(self, k, None)
        self._pinch_axis_ratio = 0.0
        t_start = rospy.get_time()
        try:
            self._run_episode_body()
        finally:
            self._ep["tempo_s"] = round(rospy.get_time() - t_start, 1)
            self._ep["ocr_ok"] = bool(self.best_episode_ocr_conf >= self.ocr_conf_thresh)
            self._ep["medicamento"] = self.best_episode_drug if self._ep["ocr_ok"] else None
            self._ep["melhor_leitura_nao_confirmada"] = None if self._ep["ocr_ok"] else self.best_episode_drug
            self._ep["ocr_conf"] = round(float(self.best_episode_ocr_conf), 3)
        return dict(self._ep)

    def _grasp_place_return(self, cx: float, cy: float, cz: float) -> None:
        self._truth_before_grasp = self._gazebo_box_truth_base()
        self._ep["pegou"] = bool(self._grasp_and_lift(cx, cy, cz))
        if self._ep["pegou"] and self.do_place:
            self._place_and_return()
        elif not self._ep["pegou"]:
            # volta ao Home mesmo sem a caixa: o proximo episodio parte da postura inicial
            rospy.loginfo("\n==================== ETAPA 6: RETORNO À POSIÇÃO INICIAL ====================")
            self._ep["voltou_home"] = bool(self.go_to_home_ready_pose())

    def _run_episode_body(self) -> None:
        self.controller.reset()
        self.best_episode_ocr_conf = 0.0
        self.best_episode_drug = None
        episode_log = []
        visited_cam_positions: List[np.ndarray] = []

        self.inspect_or_randomize_gazebo_target()
        self.set_gripper(open_gripper=False)
        # a grade e o IK partem da postura atual: sem Home, o resto do episodio fica torto
        if not self.go_to_home_ready_pose() and not self.go_to_home_ready_pose():
            rospy.logerr("[Etapa 0] Home falhou duas vezes; reinicie a simulacao antes de rodar de novo.")
            return

        if self.grasp_only:
            truth = self._gazebo_box_truth_base()
            if truth is None:
                rospy.logerr("[Grasp-Only] Pose real da caixa indisponivel em /gazebo/model_states.")
                return
            c_true, _, ext_true, pinch_true = truth
            rospy.loginfo(
                f"[Grasp-Only] Pulando Etapas 1-3: caixa REAL em {np.round(c_true, 3)}, ext={np.round(ext_true, 3)}, "
                f"eixo menor={None if pinch_true is None else np.round(pinch_true, 2)}"
            )
            self.estimated_box_size = ext_true
            self._box_top_z_est = float(c_true[2] + 0.5 * ext_true[2])
            self._box_center_xy_est = np.array([c_true[0], c_true[1]], dtype=float)
            self._pinch_axis_pca = pinch_true
            self._pinch_axis_ratio = 0.0
            cx, cy, cz = [float(v) for v in c_true]
            self.sync_target_box_in_moveit([cx, cy, cz], self.estimated_box_size)
            self._ep["detectou"] = True
            self._grasp_place_return(cx, cy, cz)
            return

        if not self.search_with_guard_poses() or self.memorized_target_3d is None:
            rospy.logwarn("[Search] Nenhum alvo confirmado na caixa delimitadora da bancada.")
            return

        self._ep["detectou"] = True
        T_bc_1, _ = self.lookup_transforms()
        visited_cam_positions.append(T_bc_1[:3, 3].copy())
        decision_1 = self.observe_and_decide(step_idx=1, target_3d=self.memorized_target_3d)
        episode_log.append(asdict(decision_1))

        cx, cy, cz = [float(v) for v in self.memorized_target_3d]
        rospy.loginfo(
            f"[Alvo Confirmado 3-Frames] classe={decision_1.target_class} | OCR={decision_1.matched_drug} "
            f"(conf={self.last_ocr_confidence:.2f}) | centroid_base=({cx:.3f}, {cy:.3f}, {cz:.3f})"
        )

        self.sync_target_box_in_moveit([cx, cy, cz], self.estimated_box_size)

        rospy.loginfo("\n==================== ETAPA 2: TRAVAMENTO DO OLHAR (GAZE LOCK) ====================")
        if not self.lock_gaze_and_reconfigure_arm([cx, cy, cz]):
            rospy.logerr("[Gaze Lock] Falhou; abortando antes da aproximacao.")
            return

        rospy.loginfo("\n==================== ETAPA 3: APROXIMAÇÃO COM CÂMERA TRAVADA ====================")
        if not self.gaze_locked_cartesian_approach([cx, cy, cz], stop_height_above_target=0.26):
            rospy.logerr("[Approach] Falha ao aproximar-se do alvo mantendo o olhar travado.")
            return

        T_bc_2, _ = self.lookup_transforms()
        visited_cam_positions.append(T_bc_2[:3, 3].copy())

        decision_latest = self.observe_and_decide(step_idx=2, target_3d=(cx, cy, cz))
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
            self._ep["nbv_acionado"] = True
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
            # nao entrega um medicamento nao identificado: volta ao Home
            rospy.loginfo("\n==================== ETAPA 6: RETORNO À POSIÇÃO INICIAL ====================")
            self._ep["voltou_home"] = bool(self.go_to_home_ready_pose())
        else:
            self._grasp_place_return(cx, cy, cz)

        idx = getattr(self, "episode_index", None)
        log_path = cfg.NBV_OUTPUT_DIR / ("gazebo_nbv_episode.json" if idx is None else f"gazebo_nbv_episode_{idx:02d}.json")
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
    parser.add_argument("--require-ocr", dest="require_ocr", action="store_true", default=True,
                        help="(padrao) So pega a caixa se o nome do medicamento foi confirmado pelo OCR.")
    parser.add_argument("--no-require-ocr", dest="require_ocr", action="store_false",
                        help="Pega mesmo sem confirmar o rotulo (apenas para testar a manipulacao).")
    parser.add_argument("--dry-run", action="store_true", help="Não movimenta o braço nem a garra via MoveIt.")
    parser.add_argument("--use-wbf", action="store_true", help="Ativa WBF/TTA na detecção.")
    parser.add_argument(
        "--grasp-only", action="store_true",
        help="Pula as Etapas 1-3 e testa so a pega, com a pose REAL da caixa lida do Gazebo.",
    )
    parser.add_argument("--episodes", type=int, default=1, help="Numero de episodios (pegar -> colocar -> voltar) em loop.")
    parser.add_argument("--jitter", action="store_true", help="No reset entre episodios, desloca a caixa +/-3 cm e gira +/-20 graus.")
    parser.add_argument("--no-place", action="store_true", help="Encerra apos a elevacao (sem colocar nem voltar ao Home).")
    parser.add_argument("--place-xy", type=float, nargs=2, default=list(PLACE_XY_DEFAULT), metavar=("X", "Y"),
                        help="Destino da caixa no frame da base (m).")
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
        grasp_only=args.grasp_only,
    )

    if args.calibrate_sigma:
        runner.calibrate_sigma(n=2000)
        return

    runner.do_place = not args.no_place
    runner.place_xy = tuple(args.place_xy)
    if args.episodes > 1:
        runner.run_episodes(args.episodes, jitter=args.jitter)
    else:
        runner.run_episode()


if __name__ == "__main__":
    main()