#!/usr/bin/env python3
import numpy as np
import rospy
import tf2_ros
from gazebo_msgs.msg import ModelStates, ModelState
from gazebo_msgs.srv import GetWorldProperties, DeleteModel, SpawnModel, SetModelState
from geometry_msgs.msg import Pose

LADO = -1.0  # deve ser igual ao do planning_scene_lab.py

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


def pose_to_mat(p):
    qx, qy, qz, qw = p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w
    n = np.sqrt(qx*qx + qy*qy + qz*qz + qw*qw) or 1.0
    qx, qy, qz, qw = qx/n, qy/n, qz/n, qw/n
    M = np.eye(4)
    M[:3, :3] = [
        [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
        [2*(qx*qy + qz*qw),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
        [2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw),     1 - 2*(qx*qx + qy*qy)],
    ]
    M[:3, 3] = [p.position.x, p.position.y, p.position.z]
    return M


def mat_to_pose(M):
    R = M[:3, :3]
    tr = np.trace(R)
    if tr > 0:
        s = 0.5 / np.sqrt(tr + 1.0)
        qw = 0.25 / s
        qx = (R[2, 1] - R[1, 2]) * s
        qy = (R[0, 2] - R[2, 0]) * s
        qz = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(M[0, 3]), float(M[1, 3]), float(M[2, 3])
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = float(qx), float(qy), float(qz), float(qw)
    return p


def make_box_sdf(name, sx, sy, sz, rgba):
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
      </collision>
      <visual name="visual">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""


def main():
    rospy.init_node("diag_and_sync_gazebo", anonymous=True)
    nome_cenario, cen = cenario_caixa()
    print(f"Cenario da caixa: {nome_cenario}")
    for srv in ("/gazebo/get_world_properties", "/gazebo/spawn_sdf_model", "/gazebo/set_model_state"):
        rospy.wait_for_service(srv, timeout=10.0)
    get_props = rospy.ServiceProxy("/gazebo/get_world_properties", GetWorldProperties)
    del_model = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
    spawn_sdf = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
    set_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)

    models = list(get_props().model_names)
    mstates = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=10.0)

    robot_model = None
    T_world_robot = np.eye(4)
    for name, pose in zip(mstates.name, mstates.pose):
        if any(k in name.lower() for k in ("j2n6s300", "jaco", "robot")):
            robot_model = name
            T_world_robot = pose_to_mat(pose)
            break
    print(f"Modelo do robo: {robot_model}")

    tf_buf = tf2_ros.Buffer()
    tf_listener = tf2_ros.TransformListener(tf_buf)  # guardado para nao ser descartado
    rospy.sleep(1.0)
    T_robot_base = np.eye(4)
    for parent in ("root", "world"):
        try:
            tr = tf_buf.lookup_transform(parent, "j2n6s300_link_base", rospy.Time(0), rospy.Duration(2.0))
            p = Pose()
            p.position.x, p.position.y, p.position.z = tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z
            p.orientation = tr.transform.rotation
            T_robot_base = pose_to_mat(p)
            print(f"TF {parent} -> j2n6s300_link_base encontrado")
            break
        except Exception:
            pass

    T_world_base = T_world_robot.dot(T_robot_base)

    def base_to_world(x, y, z, yaw_base_deg=0.0, pitch_base_deg=0.0):
        """Rotacao Rz(yaw) @ Ry(pitch) no frame da base (nao e espelhada por LADO)."""
        T_bo = np.eye(4)
        cy, sy = np.cos(np.radians(yaw_base_deg)), np.sin(np.radians(yaw_base_deg))
        cp, sp = np.cos(np.radians(pitch_base_deg)), np.sin(np.radians(pitch_base_deg))
        Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        T_bo[:3, :3] = Rz.dot(Ry)
        T_bo[:3, 3] = [x, LADO * y, z]
        return mat_to_pose(T_world_base.dot(T_bo))

    def move_ou_cria(name, sdf, pose):
        if name in models:
            st = ModelState()
            st.model_name = name
            st.pose = pose
            st.reference_frame = "world"
            r = set_state(st)
            print(f"{name:20s} movido  -> {r.success} {r.status_message}")
        else:
            r = spawn_sdf(name, sdf, "", pose, "world")
            print(f"{name:20s} criado  -> {r.success} {r.status_message}")

    objetos = [
        ("mesa_robo",       0.73, 1.61, 0.04, "0.72 0.58 0.42 1", -0.285, -0.330, -0.030),
        ("parede_traseira", 0.10, 2.00, 1.50, "0.88 0.88 0.85 1", -0.700, -0.330,  0.740),
        ("impressora_3d",   0.44, 0.42, 0.84, "0.20 0.22 0.25 1", -0.220, -0.750,  0.410),
        ("mesa_pc_frente",  0.50, 1.20, 0.04, "0.72 0.58 0.42 1",  0.750,  0.000, -0.030),
        ("pc_frente",       0.18, 0.42, 0.37, "0.15 0.15 0.18 1",  0.630,  0.000,  0.175),
    ]
    conhecidos = {o[0] for o in objetos} | {"caixa_micofenolato"}

    tabuleiro = None
    for m in models:
        low = m.lower()
        if m == robot_model or low == "ground_plane" or m in conhecidos:
            continue
        if any(k in low for k in ("tabuleiro", "checker", "calib", "board")):
            tabuleiro = m
            continue
        r = del_model(m)
        print(f"{m:20s} apagado -> {r.success} {r.status_message}")

    for name, sx, sy, sz, rgba, x, y, z in objetos:
        move_ou_cria(name, make_box_sdf(name, sx, sy, sz, rgba), base_to_world(x, y, z))

    if tabuleiro:
        move_ou_cria(tabuleiro, "", base_to_world(-0.260, 0.280, -0.005))

    sdf_caixa = open("/root/catkin_ws/src/my_workspace/jaco_sim/models/caixa_micofenolato/model.sdf").read()
    # r_xy ~0.45 m. Rotulo = face +X do modelo; o cenario define para onde ela aponta.
    move_ou_cria(
        "caixa_micofenolato", sdf_caixa,
        base_to_world(CAIXA_X, CAIXA_Y, cen["z"], yaw_base_deg=cen["yaw"], pitch_base_deg=cen["pitch"]),
    )
    print("Sincronizacao concluida.")


if __name__ == "__main__":
    main()
