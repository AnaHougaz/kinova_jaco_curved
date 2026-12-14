import _path  # noqa: F401
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import numpy as np

import config as cfg


def load_hand_eye_matrix(calib_path: Optional[Path] = None) -> np.ndarray:
    """Carrega a matriz homogênea 4x4 T_base_cam (.npy, .json ou config.py)."""
    path = Path(calib_path) if calib_path else Path(cfg.HAND_EYE_CALIB_PATH)
    if path.exists():
        if path.suffix.lower() == ".npy":
            mat = np.load(path).astype(np.float32)
        elif path.suffix.lower() == ".json":
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
            raw = data["T_base_cam"] if isinstance(data, dict) else data
            mat = np.asarray(raw, dtype=np.float32)
        else:
            raise ValueError(f"Formato de calibração não suportado: {path}")
    else:
        mat = np.asarray(cfg.HAND_EYE_T_BASE_CAM, dtype=np.float32)

    if mat.shape != (4, 4):
        raise ValueError(f"Matriz Hand-Eye deve ter shape (4, 4), recebido {mat.shape}")
    return mat


def transform_points(points: np.ndarray, T: np.ndarray) -> np.ndarray:
    """Aplica transformação homogênea 4x4 a um array (N, 3) ou (3,)."""
    pts = np.asarray(points, dtype=np.float32)
    single = pts.ndim == 1
    if single:
        pts = pts[None, :]
    hom = np.concatenate([pts, np.ones((len(pts), 1), dtype=np.float32)], axis=1)
    out = (T @ hom.T).T[:, :3]
    return out[0] if single else out


def transform_direction(vec: np.ndarray, T: np.ndarray) -> np.ndarray:
    """Rotaciona um vetor direcional (ex.: normal) sem aplicar translação."""
    v = T[:3, :3] @ np.asarray(vec, dtype=np.float32)
    return v / (np.linalg.norm(v) + 1e-8)


def rotation_matrix_to_quaternion_xyzw(R: np.ndarray) -> List[float]:
    """Converte matriz de rotação 3x3 em quaternion [qx, qy, qz, qw] (padrão ROS)."""
    m00, m01, m02 = float(R[0, 0]), float(R[0, 1]), float(R[0, 2])
    m10, m11, m12 = float(R[1, 0]), float(R[1, 1]), float(R[1, 2])
    m20, m21, m22 = float(R[2, 0]), float(R[2, 1]), float(R[2, 2])
    tr = m00 + m11 + m22

    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (m21 - m12) / s
        qy = (m02 - m20) / s
        qz = (m10 - m01) / s
    elif (m00 > m11) and (m00 > m22):
        s = np.sqrt(1.0 + m00 - m11 - m22) * 2.0
        qw = (m21 - m12) / s
        qx = 0.25 * s
        qy = (m01 + m10) / s
        qz = (m02 + m20) / s
    elif m11 > m22:
        s = np.sqrt(1.0 + m11 - m00 - m22) * 2.0
        qw = (m02 - m20) / s
        qx = (m01 + m10) / s
        qy = 0.25 * s
        qz = (m12 + m21) / s
    else:
        s = np.sqrt(1.0 + m22 - m00 - m11) * 2.0
        qw = (m10 - m01) / s
        qx = (m02 + m20) / s
        qy = (m12 + m21) / s
        qz = 0.25 * s

    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    q /= np.linalg.norm(q) + 1e-12
    return [round(float(v), 6) for v in q]


def look_at_pose_base(cam_pos_base: np.ndarray, target_base: np.ndarray) -> np.ndarray:
    """
    Constrói matriz homogênea 4x4 da câmera no frame base_link com o eixo óptico (+Z)
    travado exatamente sobre target_base e -Y alinhado ao eixo vertical do mundo (+Z_base).
    """
    cam_p = np.asarray(cam_pos_base, dtype=np.float32)
    tgt_p = np.asarray(target_base, dtype=np.float32)

    z_axis = tgt_p - cam_p
    z_axis = z_axis / (np.linalg.norm(z_axis) + 1e-8)

    world_up = np.array([0.0, 0.0, 1.0], dtype=np.float32)
    if abs(float(np.dot(z_axis, world_up))) > 0.96:
        world_up = np.array([1.0, 0.0, 0.0], dtype=np.float32)

    x_axis = np.cross(z_axis, world_up)
    x_axis = x_axis / (np.linalg.norm(x_axis) + 1e-8)
    y_axis = np.cross(z_axis, x_axis)
    y_axis = y_axis / (np.linalg.norm(y_axis) + 1e-8)

    pose = np.eye(4, dtype=np.float32)
    pose[:3, 0] = x_axis
    pose[:3, 1] = y_axis
    pose[:3, 2] = z_axis
    pose[:3, 3] = cam_p
    return pose


@dataclass
class TargetPointCloud3D:
    points: np.ndarray
    points_base: np.ndarray
    colors: np.ndarray
    centroid: np.ndarray
    centroid_base: np.ndarray
    normal: np.ndarray
    normal_base: np.ndarray
    T_base_cam: np.ndarray
    viewing_angle_deg: float
    valid_pixel_ratio: float

    def save_ply(self, filepath: Path, frame: str = "base") -> Path:
        filepath = Path(filepath)
        filepath.parent.mkdir(parents=True, exist_ok=True)
        pts = self.points_base if frame == "base" else self.points
        n_pts = len(pts)
        header = (
            "ply\n"
            "format ascii 1.0\n"
            f"comment frame={frame}\n"
            f"element vertex {n_pts}\n"
            "property float x\n"
            "property float y\n"
            "property float z\n"
            "property uchar red\n"
            "property uchar green\n"
            "property uchar blue\n"
            "end_header\n"
        )
        with open(filepath, "w", encoding="utf-8") as f:
            f.write(header)
            for pt, col in zip(pts, self.colors):
                f.write(
                    f"{pt[0]:.6f} {pt[1]:.6f} {pt[2]:.6f} "
                    f"{int(col[0])} {int(col[1])} {int(col[2])}\n"
                )
        return filepath


def extract_roi_pointcloud(
    rgb: np.ndarray,
    depth: np.ndarray,
    bbox_xyxy: Sequence[float],
    intrinsics: Optional[Dict[str, float]] = None,
    T_base_cam: Optional[np.ndarray] = None,
    depth_band_m: float = 0.08,
    min_depth_m: float = cfg.NBV_MIN_DEPTH_M,
    max_depth_m: float = cfg.NBV_MAX_DEPTH_M,
) -> TargetPointCloud3D:
    intr = intrinsics or cfg.CAMERA_INTRINSICS
    fx, fy, cx, cy = intr["fx"], intr["fy"], intr["cx"], intr["cy"]
    T_bc = T_base_cam if T_base_cam is not None else load_hand_eye_matrix()

    h, w = depth.shape[:2]
    depth_m = depth.astype(np.float32)
    pos_mask = depth_m > 0
    if np.any(pos_mask) and np.nanmedian(depth_m[pos_mask]) > 10.0:
        depth_m = depth_m / 1000.0

    x1 = max(0, int(np.floor(bbox_xyxy[0])))
    y1 = max(0, int(np.floor(bbox_xyxy[1])))
    x2 = min(w, int(np.ceil(bbox_xyxy[2])))
    y2 = min(h, int(np.ceil(bbox_xyxy[3])))

    if x2 <= x1 or y2 <= y1:
        raise ValueError(f"Bounding box inválida para projeção 3D: {bbox_xyxy}")

    roi_depth = depth_m[y1:y2, x1:x2]
    roi_rgb = rgb[y1:y2, x1:x2]
    total_pixels = roi_depth.size

    valid_mask = (roi_depth >= min_depth_m) & (roi_depth <= max_depth_m) & np.isfinite(roi_depth)
    if not np.any(valid_mask):
        raise RuntimeError("Nenhum pixel de profundidade válido dentro da ROI detectada.")

    z_median = float(np.median(roi_depth[valid_mask]))
    fg_mask = valid_mask & (np.abs(roi_depth - z_median) <= depth_band_m)
    if np.sum(fg_mask) < 15:
        fg_mask = valid_mask

    v_idx, u_idx = np.where(fg_mask)
    u_abs = u_idx.astype(np.float32) + x1
    v_abs = v_idx.astype(np.float32) + y1
    z = roi_depth[v_idx, u_idx]

    x = (u_abs - cx) * z / fx
    y = (v_abs - cy) * z / fy
    points_cam = np.stack([x, y, z], axis=-1)
    colors = roi_rgb[v_idx, u_idx].astype(np.uint8)

    centroid_cam = np.mean(points_cam, axis=0)

    if len(points_cam) >= 10:
        centered = points_cam - centroid_cam
        _, _, vt = np.linalg.svd(centered, full_matrices=False)
        normal_cam = vt[-1]
        if np.dot(normal_cam, -centroid_cam) < 0:
            normal_cam = -normal_cam
        normal_cam = normal_cam / (np.linalg.norm(normal_cam) + 1e-8)
    else:
        normal_cam = np.array([0.0, 0.0, -1.0], dtype=np.float32)

    view_vec = -centroid_cam / (np.linalg.norm(centroid_cam) + 1e-8)
    cos_angle = float(np.clip(np.dot(normal_cam, view_vec), -1.0, 1.0))
    viewing_angle_deg = float(np.degrees(np.arccos(cos_angle)))

    points_base = transform_points(points_cam, T_bc)
    centroid_base = transform_points(centroid_cam, T_bc)
    normal_base = transform_direction(normal_cam, T_bc)

    return TargetPointCloud3D(
        points=points_cam,
        points_base=points_base,
        colors=colors,
        centroid=centroid_cam,
        centroid_base=centroid_base,
        normal=normal_cam,
        normal_base=normal_base,
        T_base_cam=T_bc,
        viewing_angle_deg=viewing_angle_deg,
        valid_pixel_ratio=float(len(points_cam)) / max(total_pixels, 1),
    )


def _within_jaco_workspace(pos_base: np.ndarray) -> bool:
    bounds = getattr(cfg, "NBV_WORKSPACE_BOUNDS_BASE", None)
    if not bounds:
        return True
    r_xy = float(np.hypot(pos_base[0], pos_base[1]))
    z = float(pos_base[2])
    return (
        bounds["z_min"] <= z <= bounds["z_max"]
        and bounds["r_xy_min"] <= r_xy <= bounds["r_xy_max"]
    )


def generate_nbv_candidate_poses(
    target_pc: TargetPointCloud3D,
    radius_m: float = cfg.NBV_STANDOFF_RADIUS_M,
    visited_positions: Optional[Sequence[np.ndarray]] = None,
) -> List[Dict]:
    """
    Gera cúpula orbital no frame base_link ao redor de target_pc.centroid_base,
    mantendo o eixo óptico (+Z) da câmera travado sobre o centroide 3D e
    priorizando ângulos alcançáveis pelo Kinova Jaco 6-DOF.
    """
    visited = [np.asarray(p, dtype=np.float32) for p in (visited_positions or [])]
    target_b = target_pc.centroid_base
    T_cb = np.linalg.inv(target_pc.T_base_cam)

    to_base_xy = np.array([-target_b[0], -target_b[1]], dtype=np.float32)
    norm_xy = float(np.linalg.norm(to_base_xy))
    base_yaw = float(np.arctan2(to_base_xy[1], to_base_xy[0])) if norm_xy > 1e-4 else np.pi

    azimuths_deg = (-25.0, 25.0, -45.0, 45.0, -65.0, 65.0, 0.0, -80.0, 80.0)
    elevations_deg = (35.0, 50.0, 65.0, 25.0)
    radii = (radius_m, max(0.25, radius_m - 0.07))

    candidates: List[Dict] = []
    for r_orb in radii:
        for az_deg in azimuths_deg:
            for el_deg in elevations_deg:
                yaw = base_yaw + np.radians(az_deg)
                el = np.radians(el_deg)

                offset_base = np.array(
                    [
                        r_orb * np.cos(el) * np.cos(yaw),
                        r_orb * np.cos(el) * np.sin(yaw),
                        r_orb * np.sin(el),
                    ],
                    dtype=np.float32,
                )
                pos_base = target_b + offset_base

                if pos_base[2] < max(target_b[2] + 0.12, 0.18):
                    continue
                if not _within_jaco_workspace(pos_base):
                    continue

                pose_base_4x4 = look_at_pose_base(pos_base, target_b)
                pose_cam_4x4 = T_cb @ pose_base_4x4
                cam_pos_local = pose_cam_4x4[:3, 3]

                view_from_target = offset_base / (np.linalg.norm(offset_base) + 1e-8)
                normal_align = float(np.clip(np.dot(view_from_target, target_pc.normal_base), 0.0, 1.0))

                if visited:
                    min_dist = min(float(np.linalg.norm(pos_base - v)) for v in visited)
                    novelty = float(np.clip(min_dist / (r_orb * 0.75), 0.0, 1.0))
                else:
                    novelty = 1.0 - abs(abs(az_deg) - 35.0) / 60.0

                # Penaliza extremos > 65° onde o 6-DOF Jaco costuma estourar limites de punho
                reach_bonus = 1.0 if abs(az_deg) <= 50.0 else (0.75 if abs(az_deg) <= 65.0 else 0.45)
                el_bonus = 1.0 - abs(el_deg - 45.0) / 50.0
                info_gain = round(
                    (0.50 * novelty + 0.30 * normal_align + 0.20 * el_bonus) * reach_bonus, 4
                )
                quat_base = rotation_matrix_to_quaternion_xyzw(pose_base_4x4[:3, :3])

                candidates.append(
                    {
                        "azimuth_deg": az_deg,
                        "elevation_deg": el_deg,
                        "radius_m": round(float(r_orb), 3),
                        "position_cam_xyz": [round(float(v), 4) for v in cam_pos_local],
                        "position_base_xyz": [round(float(v), 4) for v in pos_base],
                        "quaternion_base_xyzw": quat_base,
                        "pose_cam_4x4": np.round(pose_cam_4x4, 4).tolist(),
                        "pose_base_4x4": np.round(pose_base_4x4, 4).tolist(),
                        "info_gain_score": info_gain,
                        "normal_alignment": round(normal_align, 4),
                        "novelty_score": round(novelty, 4),
                    }
                )

    candidates.sort(key=lambda c: c["info_gain_score"], reverse=True)
    return candidates
