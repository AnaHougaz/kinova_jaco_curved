#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Orquestrador de execução (MoveIt + FSM) integrando Active Viewpoint e Grasp."""

import argparse
import copy
import math
import os
import sys
from typing import Any, List, Optional, Tuple

import numpy as np
import yaml

TOPICO_DRIVER_REAL = "/j2n6s300_driver/out/joint_state"

T_EC_FALLBACK = np.array(
    [
        [0.0, 0.0, 1.0, 0.05],
        [-1.0, 0.0, 0.0, 0.00],
        [0.0, -1.0, 0.0, 0.06],
        [0.0, 0.0, 0.0, 1.00],
    ],
    dtype=np.float64,
)


def quat_para_matriz(q: Tuple[float, float, float, float]) -> np.ndarray:
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def matriz_para_quat(R: np.ndarray) -> Tuple[float, float, float, float]:
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    q /= np.linalg.norm(q)
    return (float(q[0]), float(q[1]), float(q[2]), float(q[3]))


def carregar_T_ec(caminho_yaml: str) -> np.ndarray:
    if not caminho_yaml or not os.path.isfile(caminho_yaml):
        return T_EC_FALLBACK.copy()
    with open(caminho_yaml, "r", encoding="utf-8") as f:
        dados = yaml.safe_load(f) or {}
    if dados.get("modo_coleta") in (None, "nao_executado"):
        return T_EC_FALLBACK.copy()
    mat = dados.get("transformacao_T_EC", {}).get("matriz_4x4")
    if mat and len(mat) == 4:
        return np.array(mat, dtype=np.float64)
    return T_EC_FALLBACK.copy()


def camera_pose_para_ee_pose(
    cam_pos: Tuple[float, float, float],
    cam_quat: Tuple[float, float, float, float],
    T_ec: np.ndarray,
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    T_bc = np.eye(4, dtype=np.float64)
    T_bc[:3, :3] = quat_para_matriz(cam_quat)
    T_bc[:3, 3] = np.array(cam_pos, dtype=np.float64)
    T_be = T_bc @ np.linalg.inv(T_ec)
    pos_ee = (float(T_be[0, 3]), float(T_be[1, 3]), float(T_be[2, 3]))
    quat_ee = matriz_para_quat(T_be[:3, :3])
    return pos_ee, quat_ee


def largura_para_junta_garra(
    largura_m: float, abertura_max: float, j_aberta: float, j_fechada: float
) -> float:
    frac = max(0.0, min(1.0, float(largura_m) / float(abertura_max)))
    return float(j_fechada - frac * (j_fechada - j_aberta))


class GraspExecutorNode:
    def __init__(self, permitir_real: bool = False) -> None:
        import rospy
        from jaco_active_viewpoint.msg import ViewpointCandidato
        from jaco_grasp.msg import GraspCandidato
        from std_msgs.msg import String
        from std_srvs.srv import Trigger

        self.rospy = rospy
        self.String = String
        self.permitir_real = permitir_real

        try:
            import moveit_commander

            self.moveit_commander = moveit_commander
            moveit_commander.roscpp_initialize(sys.argv)
            self.moveit_disponivel = True
        except ImportError:
            self.moveit_commander = None
            self.moveit_disponivel = False

        rospy.init_node("grasp_executor", anonymous=False)

        self.base_frame = rospy.get_param("~base_frame", "j2n6s300_link_base")
        grasp_topic = rospy.get_param("~grasp_topic", "/jaco_grasp/melhor_grasp")
        vp_topic = rospy.get_param("~viewpoint_topic", "/jaco_active_viewpoint/proximo_viewpoint")
        estado_topic = rospy.get_param("~estado_topic", "/jaco_execution/estado")
        handeye_yaml = rospy.get_param("~handeye_yaml", "")
        self.T_ec = carregar_T_ec(handeye_yaml)

        self.dry_run = bool(rospy.get_param("~dry_run", False))

        topicos_ativos = [t for t, _ in rospy.get_published_topics()]
        if not self.dry_run and TOPICO_DRIVER_REAL in topicos_ativos:
            if not self.permitir_real:
                rospy.logerr(
                    "[jaco_execution] Driver físico detectado (%s) sem --real. Ativando dry_run por segurança.",
                    TOPICO_DRIVER_REAL,
                )
                self.dry_run = True
            else:
                print("\n" + "=" * 60)
                print("ATENÇÃO: EXECUÇÃO NO ROBÔ REAL ATIVADA (--real).")
                print("=" * 60)
                if input('Digite exatamente "CONFIRMO" para liberar movimentos: ').strip() != "CONFIRMO":
                    rospy.logwarn("[jaco_execution] Não confirmado. Ativando dry_run.")
                    self.dry_run = True

        self.arm_group_name = rospy.get_param("~moveit/arm_group", "arm")
        self.gripper_group_name = rospy.get_param("~moveit/gripper_group", "gripper")
        self.planning_time = float(rospy.get_param("~moveit/planning_time_s", 5.0))
        self.vel_scale = min(0.1, float(rospy.get_param("~moveit/velocity_scaling", 0.1)))
        self.acc_scale = min(0.1, float(rospy.get_param("~moveit/acceleration_scaling", 0.1)))
        self.eef_step = float(rospy.get_param("~moveit/cartesian_eef_step_m", 0.01))
        self.min_fraction = float(rospy.get_param("~moveit/cartesian_min_fraction", 0.85))

        self.j_aberta = float(rospy.get_param("~gripper/joint_aberta_rad", 0.10))
        self.j_fechada = float(rospy.get_param("~gripper/joint_fechada_rad", 1.15))
        self.abertura_max = float(rospy.get_param("~gripper/abertura_max_m", 0.085))
        self.t_garra = float(rospy.get_param("~gripper/tempo_estabilizacao_s", 0.8))

        self.score_min = float(rospy.get_param("~pipeline/grasp_score_execucao_min", 0.65))
        self.max_vp = int(rospy.get_param("~pipeline/max_tentativas_viewpoint", 3))
        self.t_percepcao = float(rospy.get_param("~pipeline/tempo_espera_percepcao_s", 1.5))
        self.executar_place = bool(rospy.get_param("~pipeline/executar_place", True))
        self.home_joints = list(rospy.get_param("~home_joints_rad", [3.14, 2.9, 1.3, -2.07, 1.4, 0.0]))
        self.place_pose = self._carregar_place_pose()

        self.arm = None
        self.gripper = None
        if not self.dry_run:
            if not self.moveit_disponivel:
                rospy.logerr("[jaco_execution] moveit_commander não encontrado. Ativando dry_run.")
                self.dry_run = True
            else:
                self._inicializar_moveit()

        self.estado = "IDLE"
        self.em_execucao = False
        self.ultimo_grasp = None
        self.ultimo_vp = None

        self.pub_estado = rospy.Publisher(estado_topic, String, queue_size=10, latch=True)
        self.sub_grasp = rospy.Subscriber(grasp_topic, GraspCandidato, self._grasp_cb, queue_size=5)
        self.sub_vp = rospy.Subscriber(vp_topic, ViewpointCandidato, self._vp_cb, queue_size=5)
        self.srv_executar = rospy.Service("/jaco_execution/executar_ciclo", Trigger, self._executar_cb)
        self.srv_home = rospy.Service("/jaco_execution/ir_para_home", Trigger, self._home_cb)

        self._set_estado("IDLE")
        rospy.loginfo(
            "[jaco_execution] Nó pronto (dry_run=%s, vel=%.2f, acc=%.2f). Chame /jaco_execution/executar_ciclo.",
            self.dry_run, self.vel_scale, self.acc_scale,
        )

    def _inicializar_moveit(self) -> None:
        self.arm = self.moveit_commander.MoveGroupCommander(self.arm_group_name)
        self.arm.set_pose_reference_frame(self.base_frame)
        self.arm.set_planning_time(self.planning_time)
        self.arm.set_max_velocity_scaling_factor(self.vel_scale)
        self.arm.set_max_acceleration_scaling_factor(self.acc_scale)
        try:
            self.gripper = self.moveit_commander.MoveGroupCommander(self.gripper_group_name)
        except RuntimeError:
            self.rospy.logwarn(
                "[jaco_execution] Grupo MoveIt '%s' indisponível. Garra operará em modo log.",
                self.gripper_group_name,
            )
            self.gripper = None

    def _carregar_place_pose(self) -> Any:
        from geometry_msgs.msg import Pose

        p = Pose()
        p.position.x = float(self.rospy.get_param("~place_pose/x", 0.35))
        p.position.y = float(self.rospy.get_param("~place_pose/y", -0.35))
        p.position.z = float(self.rospy.get_param("~place_pose/z", 0.25))
        p.orientation.x = float(self.rospy.get_param("~place_pose/qx", 1.0))
        p.orientation.y = float(self.rospy.get_param("~place_pose/qy", 0.0))
        p.orientation.z = float(self.rospy.get_param("~place_pose/qz", 0.0))
        p.orientation.w = float(self.rospy.get_param("~place_pose/qw", 0.0))
        return p

    def _set_estado(self, novo_estado: str) -> None:
        self.estado = novo_estado
        self.pub_estado.publish(self.String(data=novo_estado))
        self.rospy.loginfo("[jaco_execution] Estado -> %s", novo_estado)

    def _grasp_cb(self, msg: Any) -> None:
        self.ultimo_grasp = msg

    def _vp_cb(self, msg: Any) -> None:
        self.ultimo_vp = msg

    def _converter_vp_para_ee_pose_stamped(self, cam_pose_stamped: Any) -> Any:
        from geometry_msgs.msg import PoseStamped

        p = cam_pose_stamped.pose.position
        q = cam_pose_stamped.pose.orientation
        ee_pos, ee_quat = camera_pose_para_ee_pose((p.x, p.y, p.z), (q.x, q.y, q.z, q.w), self.T_ec)
        ps = PoseStamped()
        ps.header = cam_pose_stamped.header
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = ee_pos
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = ee_quat
        return ps

    def _mover_para_pose(self, pose_stamped: Any) -> bool:
        if self.dry_run:
            self.rospy.loginfo(
                "[dry_run] Movendo braço para (%.3f, %.3f, %.3f)",
                pose_stamped.pose.position.x,
                pose_stamped.pose.position.y,
                pose_stamped.pose.position.z,
            )
            self.rospy.sleep(0.5)
            return True
        self.arm.set_pose_target(pose_stamped)
        sucesso = self.arm.go(wait=True)
        self.arm.stop()
        self.arm.clear_pose_targets()
        return bool(sucesso)

    def _mover_cartesiano(self, pose_destino: Any) -> bool:
        if self.dry_run:
            self.rospy.loginfo(
                "[dry_run] Trajetória cartesiana até (%.3f, %.3f, %.3f)",
                pose_destino.position.x,
                pose_destino.position.y,
                pose_destino.position.z,
            )
            self.rospy.sleep(0.5)
            return True
        waypoints = [copy.deepcopy(pose_destino)]
        (plan, fraction) = self.arm.compute_cartesian_path(waypoints, self.eef_step, 0.0)
        if fraction < self.min_fraction:
            self.rospy.logwarn("[jaco_execution] Trajetória cartesiana incompleta (fração=%.2f).", fraction)
            return False
        sucesso = self.arm.execute(plan, wait=True)
        self.arm.stop()
        return bool(sucesso)

    def _comandar_garra(self, largura_m: float) -> bool:
        alvo_rad = largura_para_junta_garra(largura_m, self.abertura_max, self.j_aberta, self.j_fechada)
        if self.dry_run or self.gripper is None:
            self.rospy.loginfo("[garra] Largura=%.3fm -> junta=%.2f rad", largura_m, alvo_rad)
            self.rospy.sleep(self.t_garra)
            return True
        juntas = self.gripper.get_current_joint_values()
        alvo = [alvo_rad for _ in juntas]
        sucesso = self.gripper.go(alvo, wait=True)
        self.gripper.stop()
        self.rospy.sleep(self.t_garra)
        return bool(sucesso)

    def _ir_para_home(self) -> bool:
        self._set_estado("HOME")
        if self.dry_run:
            self.rospy.loginfo("[dry_run] Retornando para configuração HOME.")
            self.rospy.sleep(0.5)
            return True
        sucesso = self.arm.go(self.home_joints, wait=True)
        self.arm.stop()
        return bool(sucesso)

    def _home_cb(self, _req: Any) -> Any:
        from std_srvs.srv import TriggerResponse

        if self.em_execucao:
            return TriggerResponse(success=False, message="Execução em andamento.")
        ok = self._ir_para_home()
        self._set_estado("IDLE")
        return TriggerResponse(success=ok, message="Home concluído." if ok else "Falha ao ir para Home.")

    def _executar_cb(self, _req: Any) -> Any:
        from std_srvs.srv import TriggerResponse

        if self.em_execucao:
            return TriggerResponse(success=False, message="Já existe um ciclo em execução.")
        self.em_execucao = True
        try:
            ok, msg = self._executar_ciclo_completo()
            return TriggerResponse(success=ok, message=msg)
        finally:
            self.em_execucao = False
            self._set_estado("IDLE")

    def _executar_ciclo_completo(self) -> Tuple[bool, str]:
        from geometry_msgs.msg import PoseStamped

        tentativas_vp = 0
        while tentativas_vp < self.max_vp:
            grasp_ok = self.ultimo_grasp is not None and self.ultimo_grasp.score >= self.score_min
            if grasp_ok:
                break
            if self.ultimo_vp is None:
                self.rospy.logwarn("[jaco_execution] Sem grasp adequado e sem viewpoint disponível.")
                break

            self._set_estado("ACTIVE_VIEWPOINT")
            vp_atual = copy.deepcopy(self.ultimo_vp)
            self.ultimo_vp = None
            ee_vp_pose = self._converter_vp_para_ee_pose_stamped(vp_atual.camera_pose)

            if not self._mover_para_pose(ee_vp_pose):
                self.rospy.logwarn("[jaco_execution] Falha ao mover para viewpoint #%d.", tentativas_vp + 1)
                break
            tentativas_vp += 1
            self.rospy.sleep(self.t_percepcao)

        if self.ultimo_grasp is None:
            return False, "Nenhum grasp candidato disponível para execução."

        grasp = copy.deepcopy(self.ultimo_grasp)
        self.rospy.loginfo(
            "[jaco_execution] Executando grasp (%s, score=%.2f) no objeto '%s'.",
            grasp.tipo_abordagem, grasp.score, grasp.objeto_id,
        )

        self._set_estado("PRE_GRASP")
        self._comandar_garra(grasp.abertura_garra)
        if not self._mover_para_pose(grasp.pre_grasp_pose):
            return False, "Falha ao planejar/executar PRE_GRASP."

        self._set_estado("APPROACH")
        if not self._mover_cartesiano(grasp.grasp_pose.pose):
            return False, "Falha na aproximação cartesiana (APPROACH)."

        self._set_estado("GRASP")
        self._comandar_garra(0.0)

        self._set_estado("RETREAT")
        if not self._mover_cartesiano(grasp.retreat_pose.pose):
            return False, "Falha no recuo cartesiano (RETREAT)."

        if self.executar_place:
            self._set_estado("PLACE")
            place_ps = PoseStamped()
            place_ps.header.frame_id = self.base_frame
            place_ps.header.stamp = self.rospy.Time.now()
            place_ps.pose = self.place_pose
            if self._mover_para_pose(place_ps):
                self._comandar_garra(self.abertura_max)
            else:
                self.rospy.logwarn("[jaco_execution] Falha ao mover para PLACE; mantendo objeto seguro.")

        self._ir_para_home()
        return True, "Ciclo de grasp concluído com sucesso."


def main() -> None:
    import rospy

    parser = argparse.ArgumentParser(description="Orquestrador de execução do Jaco j2n6s300.")
    parser.add_argument("--real", action="store_true", help="Autoriza execução no robô físico (exige CONFIRMO).")
    args, _ = parser.parse_known_args()

    node = None
    try:
        node = GraspExecutorNode(permitir_real=args.real)
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        if node is not None and node.moveit_disponivel and node.moveit_commander is not None:
            node.moveit_commander.roscpp_shutdown()


if __name__ == "__main__":
    main()
