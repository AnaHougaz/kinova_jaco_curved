#!/usr/bin/env python3
"""Valida que o MoveIt planeja EM VOLTA dos obstáculos da planning scene.

Fluxo:
1. Fixa o estado inicial do planejamento na pose HOME do lab_layout.yaml.
2. Planeja SEM obstáculos e registra a trajetória.
3. Publica os obstáculos do laboratório na PlanningScene.
4. Verifica via serviço /check_state_validity se a trajetória sem obstáculos
   colide com a nova cena e valida que o novo planejamento COM obstáculos
   encontra uma trajetória livre de colisão.
"""

import argparse
import math
import os
import sys
from typing import Any, Tuple

import geometry_msgs.msg
import moveit_commander
import rospy
import yaml
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity, GetStateValidityRequest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from planning_scene_lab import publicar_cena  # noqa: E402

TOPICO_DRIVER_REAL = "/j2n6s300_driver/out/joint_state"


def driver_real_ativo() -> bool:
    """Verifica se o driver do hardware real está publicando na rede ROS."""
    topicos = [t for t, _ in rospy.get_published_topics()]
    return TOPICO_DRIVER_REAL in topicos


def confirmar_modo_real() -> None:
    """Trava de segurança obrigatória antes de mover o robô físico."""
    print("\n" + "=" * 60)
    print("ATENÇÃO: MODO ROBÔ REAL ATIVADO (--real).")
    print("Verifique se o botão de emergência está acessível e a área livre.")
    print("=" * 60)
    resposta = input('Digite exatamente "CONFIRMO" para continuar: ').strip()
    if resposta != "CONFIRMO":
        rospy.logwarn("Execução abortada pelo operador.")
        sys.exit(1)


def comprimento_trajetoria_juntas(trajetoria: Any) -> float:
    """Calcula a distância total percorrida no espaço de juntas (rad)."""
    pontos = trajetoria.joint_trajectory.points
    if len(pontos) < 2:
        return 0.0
    total = 0.0
    for i in range(1, len(pontos)):
        p0 = pontos[i - 1].positions
        p1 = pontos[i].positions
        total += math.sqrt(sum((a - b) ** 2 for a, b in zip(p0, p1)))
    return total


def contar_colisoes_na_trajetoria(trajetoria: Any, nome_grupo: str) -> int:
    """Verifica quantos waypoints da trajetória colidem com a PlanningScene atual."""
    try:
        rospy.wait_for_service("/check_state_validity", timeout=3.0)
        srv = rospy.ServiceProxy("/check_state_validity", GetStateValidity)
    except Exception as exc:
        rospy.logwarn("Serviço /check_state_validity indisponível: %s", exc)
        return -1

    colisoes = 0
    nomes_juntas = list(trajetoria.joint_trajectory.joint_names)
    for pt in trajetoria.joint_trajectory.points:
        req = GetStateValidityRequest()
        req.group_name = nome_grupo
        req.robot_state = RobotState()
        req.robot_state.joint_state.name = nomes_juntas
        req.robot_state.joint_state.position = list(pt.positions)
        resp = srv(req)
        if not resp.valid:
            colisoes += 1
    return colisoes


def planejar_para_pose(
    grupo: moveit_commander.MoveGroupCommander,
    pose_alvo: geometry_msgs.msg.Pose,
) -> Tuple[bool, Any, float, int]:
    """Executa apenas o planejamento (sem mover) e retorna (sucesso, traj, comprimento_rad, num_pontos)."""
    grupo.clear_pose_targets()
    grupo.set_pose_target(pose_alvo)
    resultado = grupo.plan()
    sucesso, traj = resultado[0], resultado[1]
    if not sucesso:
        return False, None, 0.0, 0
    comp = comprimento_trajetoria_juntas(traj)
    n_pts = len(traj.joint_trajectory.points)
    return True, traj, comp, n_pts


def main() -> int:
    parser = argparse.ArgumentParser(description="Testa desvio de obstáculos no MoveIt.")
    parser.add_argument("--real", action="store_true", help="Permite execução no robô físico.")
    parser.add_argument("--executar", action="store_true", help="Executa a trajetória após planejar.")
    args, _ = parser.parse_known_args()

    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("teste_movimento_lab", anonymous=True)

    if args.executar and driver_real_ativo() and not args.real:
        rospy.logerr(
            "Driver físico detectado (%s). Use --real e confirme para executar no hardware.",
            TOPICO_DRIVER_REAL,
        )
        moveit_commander.roscpp_shutdown()
        return 1

    if args.real:
        confirmar_modo_real()

    raiz_repo = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    caminho_layout = os.path.join(raiz_repo, "lab_layout.yaml")
    caminho_scene = os.path.join(raiz_repo, "jaco_sim", "config", "planning_scene_lab.yaml")

    with open(caminho_layout, "r", encoding="utf-8") as f:
        layout = yaml.safe_load(f)

    grupo = moveit_commander.MoveGroupCommander("arm")
    grupo.set_planning_time(10.0)
    grupo.set_max_velocity_scaling_factor(0.1)
    grupo.set_max_acceleration_scaling_factor(0.1)

    robot = moveit_commander.RobotCommander()
    estado_home = robot.get_current_state()
    juntas_arm = grupo.get_active_joints()
    pose_home = layout.get("pose_home_juntas", [3.14, 2.9, 1.3, -2.07, 1.4, 0.0])
    posicoes = list(estado_home.joint_state.position)
    for nome_j, val_j in zip(juntas_arm, pose_home):
        if nome_j in estado_home.joint_state.name:
            idx = estado_home.joint_state.name.index(nome_j)
            posicoes[idx] = float(val_j)
    estado_home.joint_state.position = tuple(posicoes)
    grupo.set_start_state(estado_home)

    scene = moveit_commander.PlanningSceneInterface(synchronous=True)
    rospy.sleep(1.0)

    pose_alvo = geometry_msgs.msg.Pose()
    pose_alvo.position.x = 0.35
    pose_alvo.position.y = 0.15
    pose_alvo.position.z = 0.35
    pose_alvo.orientation.x = 0.7071
    pose_alvo.orientation.y = 0.0
    pose_alvo.orientation.z = 0.0
    pose_alvo.orientation.w = 0.7071

    for obj in scene.get_known_object_names():
        scene.remove_world_object(obj)
    rospy.sleep(0.5)
    ok_sem, traj_sem, comp_sem, pts_sem = planejar_para_pose(grupo, pose_alvo)
    rospy.loginfo(
        "[SEM CENA] sucesso=%s | comprimento=%.4f rad | pontos=%d",
        ok_sem, comp_sem, pts_sem,
    )

    adicionados = publicar_cena(caminho_scene, limpar_antes=True)
    rospy.loginfo("[COM CENA] obstáculos ativos: %s", adicionados)

    colisoes_traj_sem = contar_colisoes_na_trajetoria(traj_sem, "arm") if ok_sem else -1
    rospy.loginfo("[VALIDAÇÃO] Waypoints em colisão da trajetória SEM cena quando avaliada COM cena: %d", colisoes_traj_sem)

    ok_com, traj_com, comp_com, pts_com = planejar_para_pose(grupo, pose_alvo)
    colisoes_traj_com = contar_colisoes_na_trajetoria(traj_com, "arm") if ok_com else -1
    rospy.loginfo(
        "[COM CENA] sucesso=%s | comprimento=%.4f rad | pontos=%d | colisões=%d",
        ok_com, comp_com, pts_com, colisoes_traj_com,
    )

    if not (ok_sem and ok_com) or colisoes_traj_com > 0:
        rospy.logerr("Falha na validação de planejamento sem colisão.")
        moveit_commander.roscpp_shutdown()
        return 1

    diff_rad = abs(comp_com - comp_sem)
    rospy.loginfo("[COMPARAÇÃO] Diferença de comprimento de trajetória: %.4f rad", diff_rad)

    if args.executar:
        rospy.loginfo("Executando movimento validado COM a planning scene ativa...")
        grupo.set_start_state_to_current_state()
        grupo.set_pose_target(pose_alvo)
        grupo.go(wait=True)
        grupo.stop()
        grupo.clear_pose_targets()

    moveit_commander.roscpp_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
