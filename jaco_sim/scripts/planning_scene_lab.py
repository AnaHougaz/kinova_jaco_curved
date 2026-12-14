#!/usr/bin/env python3
import sys
import rospy
import moveit_commander
from geometry_msgs.msg import PoseStamped

LADO = -1.0  # multiplica todos os Y

# Cenarios da caixa de remedio (uso: rosrun jaco_sim <script> [cima|lado], padrao: cima)
#   cima: caixa DEITADA, rotulo virado para o teto -> a aproximacao ja le; testa a PEGA.
#   lado: caixa EM PE, rotulo de lado para o robo (+Y da base) -> de cima nao se le;
#         o NBV precisa orbitar a caixa para achar o rotulo; testa a PERCEPCAO ATIVA.
# (x, y, z) no frame da base com y multiplicado por LADO; rotacao Rz(yaw) @ Ry(pitch);
# tamanho = caixa ja girada, alinhada aos eixos da base (para a PlanningScene).
CAIXA_X, CAIXA_Y = -0.385, 0.240
CENARIOS_CAIXA = {
    "cima": dict(z=0.025, yaw=0.0, pitch=-90.0, size=(0.09, 0.13, 0.06)),
    "lado": dict(z=0.045, yaw=90.0, pitch=0.0, size=(0.13, 0.06, 0.09)),
}


def cenario_caixa():
    args = rospy.myargv()[1:]
    nome = args[0] if args else "cima"
    if nome not in CENARIOS_CAIXA:
        raise SystemExit(f"Cenario invalido '{nome}'. Use: cima | lado")
    return nome, CENARIOS_CAIXA[nome]


def make_pose(frame_id, x, y, z):
    p = PoseStamped()
    p.header.frame_id = frame_id
    p.pose.position.x = x
    p.pose.position.y = LADO * y
    p.pose.position.z = z
    p.pose.orientation.w = 1.0
    return p


def main():
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("planning_scene_lab", anonymous=True)
    nome_cenario, cen = cenario_caixa()

    scene = moveit_commander.PlanningSceneInterface(synchronous=True)
    rospy.sleep(1.0)

    for name in ("mesa_robo", "parede_traseira", "impressora_3d", "pc_frente", "caixa_micofenolato"):
        scene.remove_world_object(name)

    ref_frame = "j2n6s300_link_base"

    scene.add_box("mesa_robo",          make_pose(ref_frame, x=-0.285, y=-0.330, z=-0.030), size=(0.73, 1.61, 0.04))
    scene.add_box("parede_traseira",    make_pose(ref_frame, x=-0.700, y=-0.330, z=0.740),  size=(0.10, 2.00, 1.50))
    # Impressora: lado oposto ao que estava antes
    scene.add_box("impressora_3d",      make_pose(ref_frame, x=-0.220, y=-0.750, z=0.410),  size=(0.44, 0.42, 0.84))
    scene.add_box("pc_frente",          make_pose(ref_frame, x=0.630,  y=0.000,  z=0.175),  size=(0.18, 0.42, 0.37))
    # Remedio: onde a impressora aparecia antes
    scene.add_box("caixa_micofenolato", make_pose(ref_frame, x=CAIXA_X, y=CAIXA_Y, z=cen["z"] - 0.005),
                  size=cen["size"])

    rospy.loginfo("Cena MoveIt atualizada (caixa: %s): %s", nome_cenario, scene.get_known_object_names())


if __name__ == "__main__":
    main()
