#!/usr/bin/env python3
# Teste: o MoveIt desvia/recusa por causa dos obstaculos do lab?
# Pose A: acima da impressora  -> deve PLANEJAR (desviando)
# Pose B: dentro da impressora -> deve FALHAR (objetivo em colisao)
# Pose C: lado livre da mesa   -> deve PLANEJAR
import copy
import rospy
import moveit_commander

rospy.init_node("teste_movimento")
robot = moveit_commander.RobotCommander()
group = moveit_commander.MoveGroupCommander("arm")
group.set_planning_time(10.0)
group.set_num_planning_attempts(10)

atual = group.get_current_pose().pose
rospy.loginfo("Pose atual: x=%.2f y=%.2f z=%.2f",
              atual.position.x, atual.position.y, atual.position.z)

def testar(nome, x, y, z, executar=False):
    alvo = copy.deepcopy(atual)
    alvo.position.x, alvo.position.y, alvo.position.z = x, y, z
    group.set_pose_target(alvo)
    ok, plano, tempo, _ = group.plan()
    print(f"\n[{nome}] alvo=({x:.2f}, {y:.2f}, {z:.2f}) -> {'PLANEJOU' if ok else 'FALHOU'} ({tempo:.1f}s)")
    if ok and executar:
        print("  executando no Gazebo...")
        group.execute(plano, wait=True)
        group.stop()
    group.clear_pose_targets()
    return ok

# impressora (dados de teste): centro (-0.03, +0.57, 0.28), topo z=0.55
testar("A acima da impressora", 0.0, 0.57, 0.75, executar=True)
testar("B dentro da impressora", 0.0, 0.57, 0.30)
testar("C lado livre", 0.25, -0.35, 0.45, executar=True)
print("\nTeste concluido.")
