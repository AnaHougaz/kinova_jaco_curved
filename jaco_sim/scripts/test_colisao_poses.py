#!/usr/bin/env python3
import sys
import argparse
import rospy
import moveit_commander
from geometry_msgs.msg import PoseStamped
from tf.transformations import quaternion_from_euler

OBJETOS_ESPERADOS = {
    "mesa_robo",
    "parede_traseira",
    "impressora_3d",
    "pc_frente",
    "caixa_micofenolato",
}

# Formato: (nome, x, y, z, roll, pitch, yaw, deve_falhar)
# Poses calculadas no frame j2n6s300_link_base com margem em relacao aos obstaculos
POSES_TESTE = [
    ("home_seguro",               0.20,  0.00, 0.45, 3.14, 0.00,  0.00, False),
    ("perto_pc_frente",           0.38,  0.00, 0.30, 3.14, 0.00,  0.00, False),
    ("perto_impressora_dir",     -0.10, -0.36, 0.35, 3.14, 0.00, -1.57, False),
    ("travessia_acima_caixa",    -0.02,  0.26, 0.28, 3.14, 0.00,  1.57, False),
    ("vista_baixa_caixa",         0.14,  0.26, 0.16, 3.14, 0.00,  1.57, False),
    ("perto_parede_traseira",    -0.40, -0.10, 0.38, 3.14, 0.00,  3.14, False),
    ("retorno_home",              0.20,  0.00, 0.45, 3.14, 0.00,  0.00, False),
    # Testes negativos: o MoveIt DEVE rejeitar (colisao proposital)
    ("NEG_dentro_impressora",    -0.22, -0.68, 0.35, 3.14, 0.00,  0.00, True),
    ("NEG_dentro_mesa",           0.05,  0.10, -0.02, 3.14, 0.00, 0.00, True),
]


def montar_pose(frame_id, x, y, z, r, p, yw):
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp = rospy.Time.now()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = z
    qx, qy, qz, qw = quaternion_from_euler(r, p, yw)
    pose.pose.orientation.x = qx
    pose.pose.orientation.y = qy
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw
    return pose


def checar_cena(scene):
    presentes = set(scene.get_known_object_names())
    faltando = OBJETOS_ESPERADOS - presentes
    rospy.loginfo("Objetos na Planning Scene: %s", sorted(presentes))
    if faltando:
        rospy.logerr("ABORTANDO: faltam objetos de colisao na cena: %s", sorted(faltando))
        return False
    return True


def main():
    parser = argparse.ArgumentParser(description="Teste de poses e desvio de colisao (Gazebo e Jaco fisico)")
    parser.add_argument("--group", default="arm", help="Nome do grupo MoveIt (padrao: arm)")
    parser.add_argument("--frame", default="j2n6s300_link_base", help="Frame de referencia")
    parser.add_argument("--vel", type=float, default=0.15, help="Fator de velocidade (0.05-1.0)")
    parser.add_argument("--accel", type=float, default=0.15, help="Fator de aceleracao (0.05-1.0)")
    parser.add_argument("--plan-only", action="store_true", help="Apenas planeja sem mover o robo")
    parser.add_argument("--confirm", action="store_true", help="Pede ENTER apos visualizar o plano no RViz")
    parser.add_argument("--planning-time", type=float, default=5.0, help="Tempo maximo de planejamento (s)")
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])

    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("test_colisao_poses", anonymous=True)

    scene = moveit_commander.PlanningSceneInterface(synchronous=True)
    rospy.sleep(1.0)

    if not checar_cena(scene):
        sys.exit(1)

    group = moveit_commander.MoveGroupCommander(args.group)
    group.set_pose_reference_frame(args.frame)
    group.set_max_velocity_scaling_factor(args.vel)
    group.set_max_acceleration_scaling_factor(args.accel)
    group.set_planning_time(args.planning_time)
    group.set_num_planning_attempts(5)
    group.set_goal_position_tolerance(0.01)
    group.set_goal_orientation_tolerance(0.05)

    rospy.loginfo(
        "Iniciando bateria | grupo=%s | frame=%s | vel=%.2f | accel=%.2f | plan_only=%s",
        args.group, args.frame, args.vel, args.accel, args.plan_only,
    )

    resultados = []

    for nome, x, y, z, r, p, yw, deve_falhar in POSES_TESTE:
        rospy.loginfo("--------------------------------------------------")
        rospy.loginfo("Alvo: %s -> (%.3f, %.3f, %.3f) | esperado_falhar=%s", nome, x, y, z, deve_falhar)

        group.clear_pose_targets()
        group.set_start_state_to_current_state()
        group.set_pose_target(montar_pose(args.frame, x, y, z, r, p, yw))

        plan_res = group.plan()
        # ROS Noetic retorna tupla: (success, trajectory, planning_time, error_code)
        if isinstance(plan_res, tuple):
            sucesso_plan, traj, tempo_plan, err_code = plan_res
        else:
            traj = plan_res
            sucesso_plan = len(traj.joint_trajectory.points) > 0
            tempo_plan = 0.0
            err_code = None

        if deve_falhar:
            if not sucesso_plan:
                rospy.loginfo("[OK] Colisao bloqueada corretamente pelo MoveIt em %s.", nome)
                resultados.append((nome, "OK (bloqueado)"))
            else:
                rospy.logerr("[FALHA CRITICA] MoveIt planejou pose em colisao (%s)!", nome)
                resultados.append((nome, "FALHA (nao bloqueou colisao)"))
            continue

        if not sucesso_plan:
            rospy.logwarn("[FALHA PLAN] Nao encontrou caminho livre para %s (code=%s).", nome, err_code)
            resultados.append((nome, f"FALHA PLAN ({err_code})"))
            continue

        n_pts = len(traj.joint_trajectory.points)
        dur = traj.joint_trajectory.points[-1].time_from_start.to_sec() if n_pts else 0.0
        rospy.loginfo("[PLAN OK] %d pontos | duracao=%.2fs | tempo_plan=%.2fs", n_pts, dur, tempo_plan)

        if args.plan_only:
            resultados.append((nome, "PLAN OK"))
            continue

        if args.confirm:
            resp = input(f"Trajetoria '{nome}' visivel no RViz. Pressione ENTER para executar ou 's' para pular: ").strip().lower()
            if resp == "s":
                resultados.append((nome, "PULADO"))
                continue

        ok_exec = group.execute(traj, wait=True)
        group.stop()
        group.clear_pose_targets()

        status = "EXEC OK" if ok_exec else "FALHA EXEC (CONTROL_FAILED/ABORTED)"
        rospy.loginfo("[%s] %s", status, nome)
        resultados.append((nome, status))
        rospy.sleep(0.5)

    rospy.loginfo("================ RESUMO ================")
    for nome, status in resultados:
        rospy.loginfo("%-25s : %s", nome, status)

    moveit_commander.roscpp_shutdown()


if __name__ == "__main__":
    main()
