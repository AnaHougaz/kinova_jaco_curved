import _path  # noqa: F401
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

import config as cfg


@dataclass
class TargetPointCloud3D:
    points: np.ndarray              # (N, 3) em metros no frame da câmera
    colors: np.ndarray              # (N, 3) uint8 RGB
    centroid: np.ndarray            # (3,) centroide 3D (X, Y, Z) em metros
    normal: np.ndarray              # (3,) vetor normal unitário apontando para a câmera
    viewing_angle_deg: float        # Ângulo entre raio da câmera e normal da superfície
    valid_pixel_ratio: float        # Fração de pixels válidos na ROI após filtro de fundo

    def save_ply(self, filepath: Path) -> Path:
        """Salva a nuvem de pontos colorida em formato PLY ASCII."""
        filepath = Path(filepath)
        filepath.parent.mkdir(parents=True, exist_ok=True)
        n_pts = len(self.points)
        header = (
            "ply\n"
            "format ascii 1.0\n"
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
            for pt, col in zip(self.points, self.colors):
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
    depth_band_m: float = 0.08,
    min_depth_m: float = cfg.NBV_MIN_DEPTH_M,
    max_depth_m: float = cfg.NBV_MAX_DEPTH_M,
) -> TargetPointCloud3D:
    """
    Constrói a nuvem de pontos 3D da embalagem recortada pela bbox 2D.
    Aceita depth em metros (float) ou milímetros (uint16 > 10).
    """
    intr = intrinsics or cfg.CAMERA_INTRINSICS
    fx, fy, cx, cy = intr["fx"], intr["fy"], intr["cx"], intr["cy"]

    h, w = depth.shape[:2]
    depth_m = depth.astype(np.float32)
    if np.nanmedian(depth_m[depth_m > 0]) > 10.0:
        depth_m = depth_m / 1000.0  # Converte mm -> metros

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

    # Isola o objeto da bancada mantendo pontos próximos à profundidade mediana da ROI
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
    points = np.stack([x, y, z], axis=-1)
    colors = roi_rgb[v_idx, u_idx].astype(np.uint8)

    centroid = np.mean(points, axis=0)

    # Estima normal da superfície via SVD (menor autovalor = direção normal)
    if len(points) >= 10:
        centered = points - centroid
        _, _, vt = np.linalg.svd(centered, full_matrices=False)
        normal = vt[-1]
        # Garante que a normal aponta na direção da câmera (-Z no frame óptico)
        if np.dot(normal, -centroid) < 0:
            normal = -normal
        normal = normal / (np.linalg.norm(normal) + 1e-8)
    else:
        normal = np.array([0.0, 0.0, -1.0], dtype=np.float32)

    view_vec = -centroid / (np.linalg.norm(centroid) + 1e-8)
    cos_angle = float(np.clip(np.dot(normal, view_vec), -1.0, 1.0))
    viewing_angle_deg = float(np.degrees(np.arccos(cos_angle)))

    return TargetPointCloud3D(
        points=points,
        colors=colors,
        centroid=centroid,
        normal=normal,
        viewing_angle_deg=viewing_angle_deg,
        valid_pixel_ratio=float(len(points)) / max(total_pixels, 1),
    )


def _look_at_pose(cam_pos: np.ndarray, target: np.ndarray) -> np.ndarray:
    """Retorna matriz homogênea 4x4 da câmera olhando para o centroide 3D (+Z óptico)."""
    z_axis = target - cam_pos
    z_axis = z_axis / (np.linalg.norm(z_axis) + 1e-8)

    up_ref = np.array([0.0, 1.0, 0.0], dtype=np.float32)
    if abs(np.dot(z_axis, up_ref)) > 0.95:
        up_ref = np.array([1.0, 0.0, 0.0], dtype=np.float32)

    x_axis = np.cross(up_ref, z_axis)
    x_axis = x_axis / (np.linalg.norm(x_axis) + 1e-8)
    y_axis = np.cross(z_axis, x_axis)

    pose = np.eye(4, dtype=np.float32)
    pose[:3, 0] = x_axis
    pose[:3, 1] = y_axis
    pose[:3, 2] = z_axis
    pose[:3, 3] = cam_pos
    return pose


def generate_nbv_candidate_poses(
    target_pc: TargetPointCloud3D,
    radius_m: float = cfg.NBV_STANDOFF_RADIUS_M,
    visited_positions: Optional[Sequence[np.ndarray]] = None,
) -> List[Dict]:
    """
    Gera poses candidatas ao redor do centroide 3D do medicamento (em uma semiesfera
    frontal/lateral) e ranqueia pelo ganho de informação esperado.
    """
    visited = [np.asarray(p, dtype=np.float32) for p in (visited_positions or [])]
    azimuths_deg = (-45.0, -25.0, 0.0, 25.0, 45.0)
    elevations_deg = (-25.0, 0.0, 25.0)

    candidates: List[Dict] = []
    for az_deg in azimuths_deg:
        for el_deg in elevations_deg:
            az = np.radians(az_deg)
            el = np.radians(el_deg)

            # Direção a partir do alvo em direção à câmera (hemisfério frontal -Z)
            dir_vec = np.array(
                [
                    np.sin(az) * np.cos(el),
                    np.sin(el),
                    -np.cos(az) * np.cos(el),
                ],
                dtype=np.float32,
            )
            dir_vec /= np.linalg.norm(dir_vec) + 1e-8

            cam_pos = target_pc.centroid + radius_m * dir_vec
            # Evita posições abaixo do plano provável da mesa (Y muito positivo no frame óptico)
            if cam_pos[1] > target_pc.centroid[1] + 0.12:
                continue

            # 1. Alinhamento com a normal estimada (melhor leitura OCR / menos reflexo oblíquo)
            normal_align = float(np.clip(np.dot(dir_vec, target_pc.normal), 0.0, 1.0))

            # 2. Novidade espacial em relação às vistas já visitadas pelo braço
            if visited:
                min_dist = min(float(np.linalg.norm(cam_pos - v)) for v in visited)
                novelty = float(np.clip(min_dist / (radius_m * 0.9), 0.0, 1.0))
            else:
                # Na primeira movimentação, favorece deslocamento lateral/angular real
                novelty = float(np.clip(abs(az_deg) / 45.0, 0.2, 1.0))

            info_gain = round(0.55 * normal_align + 0.45 * novelty, 4)
            pose_4x4 = _look_at_pose(cam_pos, target_pc.centroid)

            candidates.append(
                {
                    "azimuth_deg": az_deg,
                    "elevation_deg": el_deg,
                    "position_xyz": [round(float(v), 4) for v in cam_pos],
                    "pose_matrix_4x4": np.round(pose_4x4, 4).tolist(),
                    "info_gain_score": info_gain,
                    "normal_alignment": round(normal_align, 4),
                    "novelty_score": round(novelty, 4),
                }
            )

    candidates.sort(key=lambda c: c["info_gain_score"], reverse=True)
    return candidates
