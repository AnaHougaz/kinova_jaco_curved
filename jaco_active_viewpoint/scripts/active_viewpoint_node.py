#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Planejador analítico de Next-Best-View (NBV) para o Kinova Jaco j2n6s300."""

import math
import os
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import yaml


def rotation_matrix_to_quaternion(R: np.ndarray) -> np.ndarray:
    trace = float(np.trace(R))
    if trace > 0.0:
        s = 0.5 / math.sqrt(trace + 1.0)
        qw = 0.25 / s
        qx = (R[2, 1] - R[1, 2]) * s
        qy = (R[0, 2] - R[2, 0]) * s
        qz = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    return q / np.linalg.norm(q)


def look_at_quaternion(cam_pos: np.ndarray, target_pos: np.ndarray) -> Tuple[float, float, float, float]:
    """Calcula quaternion onde +Z aponta para target_pos, +X direita, +Y baixo (OpenCV)."""
    z_axis = target_pos - cam_pos
    norm_z = float(np.linalg.norm(z_axis))
    if norm_z < 1e-6:
        return (0.0, 0.0, 0.0, 1.0)
    z_axis = z_axis / norm_z

    up_ref = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    if abs(float(np.dot(z_axis, up_ref))) > 0.98:
        up_ref = np.array([1.0, 0.0, 0.0], dtype=np.float64)

    x_axis = np.cross(z_axis, up_ref)
    x_axis = x_axis / np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)

    R = np.column_stack((x_axis, y_axis, z_axis))
    q = rotation_matrix_to_quaternion(R)
    return (float(q[0]), float(q[1]), float(q[2]), float(q[3]))


def segmento_intersecta_aabb(
    p0: np.ndarray, p1: np.ndarray, box_min: np.ndarray, box_max: np.ndarray
) -> bool:
    d = p1 - p0
    tmin, tmax = 0.0, 1.0
    for i in range(3):
        if abs(float(d[i])) < 1e-9:
            if p0[i] < box_min[i] or p0[i] > box_max[i]:
                return False
        else:
            t1 = (box_min[i] - p0[i]) / d[i]
            t2 = (box_max[i] - p0[i]) / d[i]
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, float(t1))
            tmax = min(tmax, float(t2))
            if tmin > tmax:
                return False
    return True


def linha_de_visada_livre(
    cam_pos: np.ndarray,
    alvo: np.ndarray,
    obstaculos_aabb: List[Tuple[np.ndarray, np.ndarray]],
) -> bool:
    for bmin, bmax in obstaculos_aabb:
        if segmento_intersecta_aabb(cam_pos, alvo, bmin, bmax):
            return False
    return True


def carregar_obstaculos_aabb(caminho_yaml: str) -> List[Tuple[np.ndarray, np.ndarray]]:
    if not caminho_yaml or not os.path.isfile(caminho_yaml):
        return []
    with open(caminho_yaml, "r", encoding="utf-8") as f:
        dados = yaml.safe_load(f) or {}
    aabbs = []
    for obj in dados.get("objetos", []):
        if obj.get("tipo") != "box" or obj.get("nome") == "mesa_robo":
            continue
        pos = np.array(obj["posicao"], dtype=np.float64)
        meia = np.array(obj["dimensoes"], dtype=np.float64) * 0.5 + 0.02
        aabbs.append((pos - meia, pos + meia))
    return aabbs


def avaliar_viewpoint_puro(
    cam_pos: np.ndarray,
    dir_vec: np.ndarray,
    elev_rad: float,
    visitados: List[np.ndarray],
    alvo: np.ndarray,
    cfg: Dict[str, Any],
    obstaculos_aabb: Optional[List[Tuple[np.ndarray, np.ndarray]]] = None,
) -> float:
    r = math.sqrt(float(cam_pos[0]) ** 2 + float(cam_pos[1]) ** 2)
    r_min, r_max = cfg["r_min"], cfg["r_max"]
    if r < r_min or r > r_max:
        return -1.0
    if float(cam_pos[2]) < cfg["z_min"] or float(cam_pos[2]) > cfg["z_max"]:
        return -1.0

    if obstaculos_aabb and not linha_de_visada_livre(cam_pos, alvo, obstaculos_aabb):
        return -1.0

    r_otimo = 0.5 * (r_min + r_max)
    s_alcance = max(0.0, 1.0 - abs(r - r_otimo) / (0.5 * (r_max - r_min)))

    if not visitados:
        s_novidade = 1.0
    else:
        max_sim = max(float(np.dot(dir_vec, v)) for v in visitados)
        s_novidade = max(0.0, 0.5 * (1.0 - max_sim))

    elev_otima = math.radians(55.0)
    s_elev = max(0.0, 1.0 - abs(elev_rad - elev_otima) / math.radians(45.0))
    s_prox = max(0.0, 1.0 - (r - r_min) / (r_max - r_min))

    score = (
        cfg["w_alcance"] * s_alcance
        + cfg["w_novidade"] * s_novidade
        + cfg["w_elev"] * s_elev
        + cfg["w_prox"] * s_prox
    )
    return float(np.clip(score, 0.0, 1.0))


class ActiveViewpointNode:
    def __init__(self) -> None:
        import rospy
        from jaco_active_viewpoint.msg import ViewpointCandidato
        from jaco_grasp.msg import GraspCandidato
        from jaco_perception.msg import ObjetoDetectado
        from visualization_msgs.msg import MarkerArray

        self.rospy = rospy
        self.ViewpointCandidato = ViewpointCandidato
        rospy.init_node("active_viewpoint", anonymous=False)

        self.base_frame = rospy.get_param("~base_frame", "j2n6s300_link_base")
        objeto_topic = rospy.get_param("~objeto_topic", "/jaco_perception/objeto_detectado")
        grasp_topic = rospy.get_param("~grasp_topic", "/jaco_grasp/melhor_grasp")
        output_topic = rospy.get_param("~output_topic", "/jaco_active_viewpoint/proximo_viewpoint")
        marker_topic = rospy.get_param("~marker_topic", "/jaco_active_viewpoint/markers")
        scene_yaml = rospy.get_param("~planning_scene_yaml", "")
        self.obstaculos_aabb = carregar_obstaculos_aabb(scene_yaml)

        self.grasp_score_min = float(rospy.get_param("~trigger/grasp_score_min", 0.65))
        self.timeout_grasp = float(rospy.get_param("~trigger/timeout_grasp_s", 1.5))
        self.max_vistas = int(rospy.get_param("~trigger/max_vistas_por_objeto", 4))

        self.dist_cam = float(rospy.get_param("~sampling/distancia_camera_m", 0.38))
        self.num_azimutes = int(rospy.get_param("~sampling/num_azimutes", 8))
        elevs_deg = rospy.get_param("~sampling/elevacoes_deg", [35.0, 55.0, 75.0])
        self.elevacoes_rad = [math.radians(float(e)) for e in elevs_deg]

        self.cfg = {
            "r_min": float(rospy.get_param("~workspace/raio_min_m", 0.25)),
            "r_max": float(rospy.get_param("~workspace/raio_max_m", 0.80)),
            "z_min": float(rospy.get_param("~workspace/z_min_camera_m", 0.22)),
            "z_max": float(rospy.get_param("~workspace/z_max_camera_m", 0.85)),
            "w_alcance": float(rospy.get_param("~weights/alcance", 0.35)),
            "w_novidade": float(rospy.get_param("~weights/novidade_angular", 0.35)),
            "w_elev": float(rospy.get_param("~weights/elevacao_otima", 0.20)),
            "w_prox": float(rospy.get_param("~weights/proximidade_base", 0.10)),
        }

        self.ultimo_objeto = None
        self.ultimo_grasp = None
        self.ultimo_grasp_stamp = rospy.Time(0)
        self.vistas_visitadas: Dict[str, List[np.ndarray]] = {}

        self.pub_vp = rospy.Publisher(output_topic, ViewpointCandidato, queue_size=10)
        self.pub_markers = rospy.Publisher(marker_topic, MarkerArray, queue_size=10)
        self.sub_obj = rospy.Subscriber(objeto_topic, ObjetoDetectado, self.objeto_cb, queue_size=10)
        self.sub_grasp = rospy.Subscriber(grasp_topic, GraspCandidato, self.grasp_cb, queue_size=10)
        rospy.loginfo(
            "[jaco_active_viewpoint] Nó iniciado (%d obstáculos AABB carregados para linha de visada).",
            len(self.obstaculos_aabb),
        )

    def grasp_cb(self, msg: Any) -> None:
        self.ultimo_grasp = msg
        self.ultimo_grasp_stamp = self.rospy.Time.now()

    def gerar_candidatos(self, obj_msg: Any, motivo: str) -> List[Tuple[Any, np.ndarray]]:
        from geometry_msgs.msg import Point, PoseStamped

        alvo = np.array(
            [
                obj_msg.pose_base.position.x,
                obj_msg.pose_base.position.y,
                obj_msg.pose_base.position.z,
            ],
            dtype=np.float64,
        )
        obj_id = obj_msg.id_objeto or "obj_0"
        visitados = self.vistas_visitadas.get(obj_id, [])
        stamp = self.rospy.Time.now()

        candidatos = []
        for elev in self.elevacoes_rad:
            for i in range(self.num_azimutes):
                az = (2.0 * math.pi * i) / self.num_azimutes
                dir_vec = np.array(
                    [
                        math.cos(elev) * math.cos(az),
                        math.cos(elev) * math.sin(az),
                        math.sin(elev),
                    ],
                    dtype=np.float64,
                )
                cam_pos = alvo + self.dist_cam * dir_vec
                score = avaliar_viewpoint_puro(
                    cam_pos, dir_vec, elev, visitados, alvo, self.cfg, self.obstaculos_aabb
                )
                if score >= 0.0:
                    quat = look_at_quaternion(cam_pos, alvo)
                    ps = PoseStamped()
                    ps.header.stamp = stamp
                    ps.header.frame_id = self.base_frame
                    ps.pose.position.x = float(cam_pos[0])
                    ps.pose.position.y = float(cam_pos[1])
                    ps.pose.position.z = float(cam_pos[2])
                    ps.pose.orientation.x = float(quat[0])
                    ps.pose.orientation.y = float(quat[1])
                    ps.pose.orientation.z = float(quat[2])
                    ps.pose.orientation.w = float(quat[3])

                    vp = self.ViewpointCandidato()
                    vp.header.stamp = stamp
                    vp.header.frame_id = self.base_frame
                    vp.objeto_id = obj_id
                    vp.camera_pose = ps
                    vp.alvo = Point(x=float(alvo[0]), y=float(alvo[1]), z=float(alvo[2]))
                    vp.azimute_rad = float(az)
                    vp.elevacao_rad = float(elev)
                    vp.score = float(score)
                    vp.motivo = motivo
                    candidatos.append((vp, dir_vec))
        return candidatos

    def publicar_markers(self, candidatos: List[Tuple[Any, np.ndarray]], melhor_vp: Any) -> None:
        from visualization_msgs.msg import Marker, MarkerArray

        ma = MarkerArray()
        for idx, (vp, _) in enumerate(candidatos):
            m = Marker()
            m.header = vp.header
            m.ns = "viewpoint_candidatos"
            m.id = idx
            m.type = Marker.ARROW
            m.action = Marker.ADD
            m.points = [vp.camera_pose.pose.position, vp.alvo]
            eh_melhor = vp is melhor_vp
            m.scale.x = 0.012 if eh_melhor else 0.005
            m.scale.y = 0.024 if eh_melhor else 0.010
            if eh_melhor:
                m.color.r, m.color.g, m.color.b, m.color.a = (0.0, 0.85, 1.0, 0.95)
            else:
                m.color.r, m.color.g, m.color.b, m.color.a = (0.6, 0.6, 0.6, 0.35)
            ma.markers.append(m)
        self.pub_markers.publish(ma)

    def objeto_cb(self, obj_msg: Any) -> None:
        self.ultimo_objeto = obj_msg
        obj_id = obj_msg.id_objeto or "obj_0"

        if len(self.vistas_visitadas.get(obj_id, [])) >= self.max_vistas:
            return

        agora = self.rospy.Time.now()
        sem_grasp_recente = (
            self.ultimo_grasp is None
            or (agora - self.ultimo_grasp_stamp).to_sec() > self.timeout_grasp
        )
        if sem_grasp_recente:
            motivo = "sem_grasp"
        elif self.ultimo_grasp.score < self.grasp_score_min:
            motivo = "score_grasp_baixo"
        else:
            return

        candidatos = self.gerar_candidatos(obj_msg, motivo)
        if not candidatos:
            self.rospy.logwarn_throttle(2.0, "[jaco_active_viewpoint] Nenhum viewpoint viável encontrado.")
            return

        melhor_vp, melhor_dir = max(candidatos, key=lambda item: item[0].score)
        self.vistas_visitadas.setdefault(obj_id, []).append(melhor_dir)
        self.pub_vp.publish(melhor_vp)
        self.publicar_markers(candidatos, melhor_vp)


if __name__ == "__main__":
    import rospy

    try:
        ActiveViewpointNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
