#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Estimação analítica de grasps (top-down e side-grasp) para o Kinova Jaco j2n6s300.

Alinhado ao contrato de jaco_perception/ObjetoDetectado.msg:
- pose_base (geometry_msgs/Pose)
- dimensoes_m (geometry_msgs/Vector3)
- id_objeto (string)
"""

import math
from typing import Any, Dict, List, Tuple

import numpy as np


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return (qx, qy, qz, qw)


def avaliar_candidato_grasp(
    grasp_pos: np.ndarray,
    largura_obj: float,
    eh_top_down: bool,
    cfg: Dict[str, float],
) -> float:
    r = math.sqrt(float(grasp_pos[0]) ** 2 + float(grasp_pos[1]) ** 2)
    r_min, r_max = cfg["r_min"], cfg["r_max"]
    if r < r_min or r > r_max:
        return -1.0

    z_min_seguro = cfg["z_mesa"] + cfg["margem_mesa"]
    if float(grasp_pos[2]) < z_min_seguro:
        return -1.0

    abertura_max = cfg["abertura_max"]
    if largura_obj > abertura_max:
        return -1.0

    r_otimo = 0.5 * (r_min + r_max)
    s_alcance = max(0.0, 1.0 - abs(r - r_otimo) / (0.5 * (r_max - r_min)))
    folga = float(grasp_pos[2]) - z_min_seguro
    s_folga = min(1.0, folga / 0.15)
    s_largura = max(0.0, 1.0 - (largura_obj / abertura_max))
    s_top = 1.0 if eh_top_down else 0.4

    score = (
        cfg["w_alcance"] * s_alcance
        + cfg["w_folga"] * s_folga
        + cfg["w_largura"] * s_largura
        + cfg["w_top"] * s_top
    )
    return float(np.clip(score, 0.0, 1.0))


def gerar_candidatos_puros(
    posicao: Tuple[float, float, float],
    dimensoes: Tuple[float, float, float],
    cfg: Dict[str, float],
) -> List[Dict[str, Any]]:
    cx, cy, cz = posicao
    dx = max(float(dimensoes[0]), 0.02)
    dy = max(float(dimensoes[1]), 0.02)
    dz = max(float(dimensoes[2]), 0.02)

    largura_min = min(dx, dy)
    abertura = min(cfg["abertura_max"], largura_min + cfg["margem_abertura"])
    candidatos: List[Dict[str, Any]] = []

    for yaw in [0.0, math.pi / 4.0, math.pi / 2.0, 3.0 * math.pi / 4.0]:
        grasp_pos = np.array([cx, cy, max(cz, cfg["z_mesa"] + cfg["margem_mesa"]) + cfg["offset_palma"]])
        pre_pos = grasp_pos + np.array([0.0, 0.0, cfg["pre_dist"]])
        retreat_pos = grasp_pos + np.array([0.0, 0.0, cfg["retreat_dist"]])
        quat = euler_to_quaternion(math.pi, 0.0, yaw)
        score = avaliar_candidato_grasp(grasp_pos, largura_min, eh_top_down=True, cfg=cfg)
        if score >= 0.0:
            candidatos.append(
                {
                    "tipo_abordagem": "top_down",
                    "pre_pos": pre_pos,
                    "grasp_pos": grasp_pos,
                    "retreat_pos": retreat_pos,
                    "quat": quat,
                    "abertura_garra": abertura,
                    "score": score,
                }
            )

    if dz >= 0.05:
        angulo_base = math.atan2(cy, cx)
        vetor_aprox = np.array([math.cos(angulo_base), math.sin(angulo_base), 0.0])
        grasp_pos = (
            np.array([cx, cy, max(cz, cfg["z_mesa"] + cfg["margem_mesa"] + 0.03)])
            - vetor_aprox * cfg["offset_palma"]
        )
        pre_pos = grasp_pos - vetor_aprox * cfg["pre_dist"]
        retreat_pos = grasp_pos + np.array([0.0, 0.0, cfg["retreat_dist"]])
        quat = euler_to_quaternion(math.pi / 2.0, 0.0, angulo_base + math.pi / 2.0)
        score = avaliar_candidato_grasp(grasp_pos, largura_min, eh_top_down=False, cfg=cfg)
        if score >= 0.0:
            candidatos.append(
                {
                    "tipo_abordagem": "side_grasp",
                    "pre_pos": pre_pos,
                    "grasp_pos": grasp_pos,
                    "retreat_pos": retreat_pos,
                    "quat": quat,
                    "abertura_garra": abertura,
                    "score": score,
                }
            )

    return candidatos


class GraspEstimatorNode:
    def __init__(self) -> None:
        import rospy
        from jaco_grasp.msg import GraspCandidato
        from jaco_perception.msg import ObjetoDetectado
        from visualization_msgs.msg import MarkerArray

        self.rospy = rospy
        self.GraspCandidato = GraspCandidato
        rospy.init_node("grasp_estimator", anonymous=False)

        self.base_frame = rospy.get_param("~base_frame", "j2n6s300_link_base")
        input_topic = rospy.get_param("~input_topic", "/jaco_perception/objeto_detectado")
        output_topic = rospy.get_param("~output_topic", "/jaco_grasp/melhor_grasp")
        marker_topic = rospy.get_param("~marker_topic", "/jaco_grasp/markers")

        self.cfg = {
            "r_min": float(rospy.get_param("~workspace/raio_min_m", 0.22)),
            "r_max": float(rospy.get_param("~workspace/raio_max_m", 0.85)),
            "z_mesa": float(rospy.get_param("~workspace/z_mesa_m", 0.00)),
            "margem_mesa": float(rospy.get_param("~workspace/margem_mesa_m", 0.025)),
            "abertura_max": float(rospy.get_param("~gripper/abertura_max_m", 0.085)),
            "margem_abertura": float(rospy.get_param("~gripper/margem_abertura_m", 0.015)),
            "offset_palma": float(rospy.get_param("~gripper/offset_palma_z_m", 0.04)),
            "pre_dist": float(rospy.get_param("~trajectory/pre_grasp_dist_m", 0.12)),
            "retreat_dist": float(rospy.get_param("~trajectory/retreat_dist_m", 0.15)),
            "w_alcance": float(rospy.get_param("~weights/alcance", 0.35)),
            "w_folga": float(rospy.get_param("~weights/folga_mesa", 0.30)),
            "w_largura": float(rospy.get_param("~weights/compatibilidade_largura", 0.25)),
            "w_top": float(rospy.get_param("~weights/preferencia_top_down", 0.10)),
        }

        self.pub_grasp = rospy.Publisher(output_topic, GraspCandidato, queue_size=10)
        self.pub_markers = rospy.Publisher(marker_topic, MarkerArray, queue_size=10)
        self.sub_obj = rospy.Subscriber(input_topic, ObjetoDetectado, self.objeto_cb, queue_size=10)
        rospy.loginfo("[jaco_grasp] Nó iniciado. Escutando %s", input_topic)

    def _criar_pose_stamped(self, pos: np.ndarray, quat: Tuple[float, float, float, float], stamp: Any) -> Any:
        from geometry_msgs.msg import PoseStamped

        ps = PoseStamped()
        ps.header.stamp = stamp
        ps.header.frame_id = self.base_frame
        ps.pose.position.x = float(pos[0])
        ps.pose.position.y = float(pos[1])
        ps.pose.position.z = float(pos[2])
        ps.pose.orientation.x = float(quat[0])
        ps.pose.orientation.y = float(quat[1])
        ps.pose.orientation.z = float(quat[2])
        ps.pose.orientation.w = float(quat[3])
        return ps

    def gerar_candidatos(self, obj_msg: Any) -> List[Any]:
        pos = (
            obj_msg.pose_base.position.x,
            obj_msg.pose_base.position.y,
            obj_msg.pose_base.position.z,
        )
        dims = (
            obj_msg.dimensoes_m.x,
            obj_msg.dimensoes_m.y,
            obj_msg.dimensoes_m.z,
        )
        obj_id = obj_msg.id_objeto or "obj_0"
        classe = obj_msg.classe or "desconhecido"
        stamp = self.rospy.Time.now()

        brutos = gerar_candidatos_puros(pos, dims, self.cfg)
        candidatos = []
        for c in brutos:
            msg = self.GraspCandidato()
            msg.header.stamp = stamp
            msg.header.frame_id = self.base_frame
            msg.objeto_id = obj_id
            msg.classe = classe
            msg.tipo_abordagem = c["tipo_abordagem"]
            msg.pre_grasp_pose = self._criar_pose_stamped(c["pre_pos"], c["quat"], stamp)
            msg.grasp_pose = self._criar_pose_stamped(c["grasp_pos"], c["quat"], stamp)
            msg.retreat_pose = self._criar_pose_stamped(c["retreat_pos"], c["quat"], stamp)
            msg.abertura_garra = float(c["abertura_garra"])
            msg.score = float(c["score"])
            candidatos.append(msg)
        return candidatos

    def publicar_markers(self, melhor: Any) -> None:
        from visualization_msgs.msg import Marker, MarkerArray

        ma = MarkerArray()
        m_arrow = Marker()
        m_arrow.header = melhor.header
        m_arrow.ns = "grasp_approach"
        m_arrow.id = 0
        m_arrow.type = Marker.ARROW
        m_arrow.action = Marker.ADD
        m_arrow.scale.x = 0.012
        m_arrow.scale.y = 0.024
        m_arrow.color.r, m_arrow.color.g, m_arrow.color.b, m_arrow.color.a = 0.1, 0.9, 0.2, 0.95
        m_arrow.points = [melhor.pre_grasp_pose.pose.position, melhor.grasp_pose.pose.position]
        ma.markers.append(m_arrow)

        m_sphere = Marker()
        m_sphere.header = melhor.header
        m_sphere.ns = "grasp_point"
        m_sphere.id = 1
        m_sphere.type = Marker.SPHERE
        m_sphere.action = Marker.ADD
        m_sphere.pose = melhor.grasp_pose.pose
        m_sphere.scale.x = m_sphere.scale.y = m_sphere.scale.z = 0.03
        m_sphere.color.r, m_sphere.color.g, m_sphere.color.b, m_sphere.color.a = 1.0, 0.5, 0.0, 0.9
        ma.markers.append(m_sphere)

        self.pub_markers.publish(ma)

    def objeto_cb(self, msg: Any) -> None:
        candidatos = self.gerar_candidatos(msg)
        if not candidatos:
            self.rospy.logwarn_throttle(2.0, "[jaco_grasp] Nenhum grasp viável encontrado para objeto.")
            return
        melhor = max(candidatos, key=lambda c: c.score)
        self.pub_grasp.publish(melhor)
        self.publicar_markers(melhor)


if __name__ == "__main__":
    import rospy

    try:
        GraspEstimatorNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
