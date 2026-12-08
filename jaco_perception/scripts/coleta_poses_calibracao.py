#!/usr/bin/env python3
"""Coleta pares (T_base_ee, T_cam_alvo) variados (off-center + alturas) para calibracao hand-eye."""
import json, math, sys
import numpy as np
import cv2
import rospy
import PyKDL
import moveit_commander
from urdf_parser_py.urdf import URDF
from kdl_parser_py.urdf import treeFromUrdfModel
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo, JointState
from tf2_ros import Buffer, TransformListener
from tf.transformations import quaternion_matrix

PADRAO = (9, 6)
QUADRADO = 0.03
BASE = "j2n6s300_link_base"
EE = "j2n6s300_end_effector"
CAM_OPT = "camera_link"
JOINTS = [f"j2n6s300_joint_{i}" for i in range(1, 7)]

def look_at(pos, alvo, roll_deg=0.0):
    fwd = alvo - pos
    fwd /= np.linalg.norm(fwd)
    up = np.array([0.0, 0.0, 1.0])
    left = np.cross(up, fwd)
    left /= np.linalg.norm(left)
    upc = np.cross(fwd, left)
    r = math.radians(roll_deg)
    left_r = math.cos(r) * left + math.sin(r) * upc
    upc_r = -math.sin(r) * left + math.cos(r) * upc
    R = np.column_stack([fwd, left_r, upc_r])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = pos
    return T

def tf_para_matriz(tf):
    t = tf.transform.translation
    q = tf.transform.rotation
    M = quaternion_matrix([q.x, q.y, q.z, q.w])
    M[:3, 3] = [t.x, t.y, t.z]
    return M

def np_para_kdl(T):
    f = PyKDL.Frame()
    for i in range(3):
        for j in range(3):
            f.M[i, j] = float(T[i, j])
        f.p[i] = float(T[i, 3])
    return f

def ler_juntas():
    js = rospy.wait_for_message("/j2n6s300/joint_states", JointState, timeout=5.0)
    qd = dict(zip(js.name, js.position))
    return [qd[n] for n in JOINTS]

def main():
    rospy.init_node("coleta_poses_calibracao")
    moveit_commander.roscpp_initialize(sys.argv)
    grupo = moveit_commander.MoveGroupCommander("arm")
    grupo.set_max_velocity_scaling_factor(0.25)
    grupo.set_max_acceleration_scaling_factor(0.25)
    grupo.set_planning_time(8.0)
    grupo.set_goal_joint_tolerance(0.03)
    grupo.allow_replanning(True)

    robot = URDF.from_parameter_server("/robot_description")
    ok_tree, kdl_tree = treeFromUrdfModel(robot)
    if not ok_tree:
        raise RuntimeError("Falha ao construir arvore KDL")
    kdl_chain = kdl_tree.getChain(BASE, EE)
    ik_solver = PyKDL.ChainIkSolverPos_LMA(kdl_chain, 1e-6, 500, 1e-10)
    fk_solver = PyKDL.ChainFkSolverPos_recursive(kdl_chain)
    juntas_urdf = [robot.joint_map[n] for n in JOINTS]

    cena = moveit_commander.PlanningSceneInterface(synchronous=True)
    import xml.etree.ElementTree as ET
    mundo = "/root/catkin_ws/src/my_workspace/jaco_sim/worlds/jaco_lab.world"
    for m in ET.parse(mundo).getroot().iter("model"):
        nome = m.get("name")
        if nome == "tabuleiro_calibracao":
            continue
        x, y, z = map(float, m.find("pose").text.split()[:3])
        sx, sy, sz = map(float, m.find(".//collision//size").text.split())
        if nome == "mesa_robo":
            sz, z = sz - 0.01, z - 0.005
        p = moveit_commander.conversions.list_to_pose_stamped([x, y, z, 0, 0, 0], BASE)
        cena.add_box(nome, p, size=(sx, sy, sz))

    buf = Buffer()
    TransformListener(buf)
    bridge = CvBridge()
    ultimo_frame = {"seq": -1, "msg": None}
    sub_cam = rospy.Subscriber(
        "/camera/color/image_raw", Image,
        lambda m: ultimo_frame.update({"seq": m.header.seq, "msg": m}),
        queue_size=1
    )
    rospy.sleep(1.5)

    T_ee_cam = tf_para_matriz(buf.lookup_transform(EE, CAM_OPT, rospy.Time(0), rospy.Duration(5)))
    T_cam_ee = np.linalg.inv(T_ee_cam)

    info = rospy.wait_for_message("/camera/color/camera_info", CameraInfo, timeout=10)
    K = np.array(info.K).reshape(3, 3)
    D = np.array(info.D)

    objp = np.zeros((PADRAO[0] * PADRAO[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:PADRAO[0], 0:PADRAO[1]].T.reshape(-1, 2) * QUADRADO
    objp[:, 0] -= (PADRAO[0] - 1) * QUADRADO / 2
    objp[:, 1] -= (PADRAO[1] - 1) * QUADRADO / 2

    # (cam_x, cam_y, cam_z, alvo_x, alvo_y, roll_deg) — visadas off-center + variacao de altura
    poses = [
        (0.14, -0.25, 0.42, 0.28, -0.12, -25.0),
        (0.14, -0.15, 0.43, 0.25, -0.15,   0.0),
        (0.14, -0.05, 0.42, 0.28, -0.18,  25.0),
        (0.20, -0.28, 0.42, 0.25, -0.11,  20.0),
        (0.20, -0.02, 0.42, 0.25, -0.19, -20.0),
        (0.32, -0.25, 0.43, 0.22, -0.12, -25.0),
        (0.32, -0.15, 0.43, 0.25, -0.15,   0.0),
        (0.32, -0.05, 0.43, 0.22, -0.18,  25.0),
        (0.15, -0.24, 0.48, 0.22, -0.18,  15.0),
        (0.15, -0.06, 0.48, 0.22, -0.12, -15.0),
        (0.31, -0.24, 0.48, 0.28, -0.18, -15.0),
        (0.31, -0.06, 0.48, 0.28, -0.12,  15.0),
        (0.16, -0.22, 0.54, 0.28, -0.12, -30.0),
        (0.16, -0.08, 0.54, 0.28, -0.18,  30.0),
        (0.30, -0.22, 0.54, 0.22, -0.12,  30.0),
        (0.30, -0.08, 0.54, 0.22, -0.18, -30.0),
        (0.23, -0.27, 0.46, 0.25, -0.11, -10.0),
        (0.23, -0.03, 0.46, 0.25, -0.19,  10.0),
        (0.25, -0.15, 0.41, 0.22, -0.12, -20.0),
        (0.25, -0.15, 0.55, 0.28, -0.18,  20.0),
    ]

    amostras = []
    for i, (cx, cy, cz, ax, ay, roll) in enumerate(poses):
        T_base_cam = look_at(np.array([cx, cy, cz]), np.array([ax, ay, 0.0025]), roll_deg=roll)
        T_base_ee_alvo = T_base_cam @ T_cam_ee

        q_atual = ler_juntas()
        q_init = PyKDL.JntArray(6)
        q_sol = PyKDL.JntArray(6)
        for j in range(6):
            q_init[j] = q_atual[j]

        ret = ik_solver.CartToJnt(q_init, np_para_kdl(T_base_ee_alvo), q_sol)
        if ret < 0:
            rospy.logwarn("pose %d: KDL IK falhou (ret=%d)", i, ret)
            continue

        f_chk = PyKDL.Frame()
        fk_solver.JntToCart(q_sol, f_chk)
        pos_chk = np.array([f_chk.p[0], f_chk.p[1], f_chk.p[2]])
        if np.linalg.norm(pos_chk - T_base_ee_alvo[:3, 3]) > 0.005:
            rospy.logwarn("pose %d: KDL convergiu fora do alvo", i)
            continue

        q_alvo = []
        fora_limite = False
        for j in range(6):
            ang = q_sol[j]
            j_urdf = juntas_urdf[j]
            lim = j_urdf.limit
            if j_urdf.type == "continuous" or lim is None or lim.lower is None or lim.lower == lim.upper:
                ang = q_atual[j] + math.atan2(math.sin(ang - q_atual[j]), math.cos(ang - q_atual[j]))
            else:
                while ang < lim.lower:
                    ang += 2 * math.pi
                while ang > lim.upper:
                    ang -= 2 * math.pi
                if ang < lim.lower or ang > lim.upper:
                    fora_limite = True
                    break
            q_alvo.append(ang)

        if fora_limite:
            rospy.logwarn("pose %d: solucao fora dos limites de junta", i)
            continue

        ok = False
        for tentativa in range(2):
            grupo.set_joint_value_target(q_alvo)
            ok = grupo.go(wait=True)
            grupo.stop()
            grupo.clear_pose_targets()
            if ok:
                break
            rospy.sleep(0.5)
        if not ok:
            rospy.logwarn("pose %d: MoveIt abortou execucao", i)
            continue
        rospy.sleep(0.8)
        seq_parado = ultimo_frame["seq"]
        t0 = rospy.Time.now()
        while not rospy.is_shutdown() and ultimo_frame["seq"] < seq_parado + 2:
            if (rospy.Time.now() - t0).to_sec() > 5.0:
                break
            rospy.sleep(0.05)
        if ultimo_frame["msg"] is None or ultimo_frame["seq"] <= seq_parado:
            rospy.logwarn("pose %d: sem quadro novo da camera", i)
            continue

        img = bridge.imgmsg_to_cv2(ultimo_frame["msg"], "bgr8")
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        achou, cantos = cv2.findChessboardCorners(gray, PADRAO, None)
        if not achou:
            rospy.logwarn("pose %d: tabuleiro nao detectado", i)
            continue
        cantos = cv2.cornerSubPix(
            gray, cantos, (11, 11), (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        )
        okp, rvec, tvec = cv2.solvePnP(objp, cantos, K, D, flags=cv2.SOLVEPNP_IPPE)
        if not okp:
            rospy.logwarn("pose %d: solvePnP falhou", i)
            continue

        proj, _ = cv2.projectPoints(objp, rvec, tvec, K, D)
        err_px = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - cantos.reshape(-1, 2), axis=1)))
        if err_px > 0.5:
            rospy.logwarn("pose %d: erro reprojecao alto (%.3f px)", i, err_px)
            continue

        R, _ = cv2.Rodrigues(rvec)
        T_opt_alvo = np.eye(4)
        T_opt_alvo[:3, :3] = R
        T_opt_alvo[:3, 3] = tvec.ravel()
        T_link_opt = np.eye(4)
        T_link_opt[:3, :3] = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
        T_cam_alvo = T_link_opt @ T_opt_alvo

        T_base_ee = tf_para_matriz(buf.lookup_transform(BASE, EE, rospy.Time(0), rospy.Duration(2)))
        amostras.append({"T_base_ee": T_base_ee.tolist(), "T_cam_alvo": T_cam_alvo.tolist()})
        rospy.loginfo("pose %d: amostra %d coletada (reproj=%.3f px)", i, len(amostras), err_px)

    saida = "/root/catkin_ws/src/my_workspace/jaco_perception/config/amostras_handeye.json"
    with open(saida, "w") as f:
        json.dump(amostras, f, indent=2)
    rospy.loginfo("TOTAL: %d amostras salvas em %s", len(amostras), saida)

if __name__ == "__main__":
    main()
