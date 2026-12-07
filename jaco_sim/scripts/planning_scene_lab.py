#!/usr/bin/env python3
import sys
import yaml
import rospy
import moveit_commander
from geometry_msgs.msg import PoseStamped

def box(scene, name, sx, sy, sz, x, y, z, frame="world"):
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
    pose.pose.orientation.w = 1.0
    scene.add_box(name, pose, size=(sx, sy, sz))

def main():
    rospy.init_node("planning_scene_lab")
    path = rospy.get_param("~layout", "/root/catkin_ws/src/my_workspace/lab_layout.yaml")
    with open(path) as f:
        L = yaml.safe_load(f)
    m, a = L["medidas"], L["alturas"]
    mg = L["seguranca"]["margem_moveit_m"]
    faltando = [k for k, v in m.items() if v is None]
    if faltando:
        rospy.logerr("Medidas faltando no YAML: %s", faltando)
        sys.exit(1)
    scene = moveit_commander.PlanningSceneInterface()
    rospy.sleep(1.0)
    A, B, C = m["A_base_ate_parede"], m["B_base_ate_borda_esquerda"], m["C_base_ate_impressora"]
    D, E, F = m["D_base_ate_borda_frente"], m["E_vao_entre_mesas"], m["F_borda_ate_computador"]
    P1, P2 = m["P1_impressora_largura_y"], m["P2_impressora_profundidade_x"]
    h_imp, h_parede = a["impressora_altura"], a["parede_altura_modelo"]
    box(scene, "parede", 0.1 + mg, 3.0, h_parede, -(A + 0.05), 0.0, h_parede / 2)
    d_par = L["impressora"]["distancia_ate_parede"] or 0.0
    box(scene, "impressora_3d", P2 + mg, P1 + mg, h_imp, -(A - d_par - P2 / 2), (C + P1 / 2), h_imp / 2)
    larg = L["mesas"]["mesa_robo_largura_y"]
    box(scene, "mesa_robo", A + D, larg, 0.8, (D - A) / 2, -(B - larg / 2), -0.4)
    prof_pc, larg_pc = L["mesas"]["mesa_pc_profundidade_x"], L["mesas"]["mesa_pc_largura_y"]
    dz = a["mesa_pc_diferenca_z"] or 0.0
    box(scene, "mesa_pc", prof_pc, larg_pc, 0.8, D + E + prof_pc / 2, 0.0, dz - 0.4)
    h_pc = a["computador_altura"]
    box(scene, "computador", 0.3 + mg, 0.55 + mg, h_pc, D + E + F + 0.15, 0.0, dz + h_pc / 2)
    rospy.loginfo("Obstaculos do laboratorio publicados na planning scene.")
    rospy.spin()

if __name__ == "__main__":
    main()
