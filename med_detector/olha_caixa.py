#!/usr/bin/env python3
"""
Teste de pontaria: move o braco para que a CAMERA olhe a caixa, usando o
T_ee_cam real lido do TF (nao uma matriz fixa).

  python3 olha_caixa.py                       # vista a 65 graus, 0.45 m, lado +X da caixa
  python3 olha_caixa.py --elev 50 --dist 0.40 --azim 30
  python3 olha_caixa.py --dry                 # so calcula, nao move

Depois rode o diag_camera.py (ou veja /camera/color/image_raw): a linha da
caixa deve dizer DENTRO, perto do centro (320,240).
"""
import argparse
import sys

import moveit_commander
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Pose

sys.path.insert(0, "/root/catkin_ws/src/my_workspace/jaco_sim/scripts")
from sync_gazebo_lab import mat_to_pose, pose_to_mat  # noqa: E402

BASE = "j2n6s300_link_base"
EE = "j2n6s300_end_effector"
CAM = "camera_color_optical_frame"


def tf_to_mat(tr):
    p = Pose()
    t = tr.transform.translation
    p.position.x, p.position.y, p.position.z = t.x, t.y, t.z
    p.orientation = tr.transform.rotation
    return pose_to_mat(p)


def cam_look_at(cam_pos, target, up=(0.0, 0.0, 1.0)):
    """T_base_cam no frame OPTICO (z para frente, x direita, y para baixo),
    com o 'cima' do mundo para cima na imagem."""
    z = np.asarray(target, float) - np.asarray(cam_pos, float)
    z /= np.linalg.norm(z)
    up = np.asarray(up, float)
    y = -(up - np.dot(up, z) * z)
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x, y, z])
    T[:3, 3] = cam_pos
    return T


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", type=float, nargs=3, default=[-0.45, -0.26, 0.04])
    ap.add_argument("--dist", type=float, default=0.45, help="distancia camera-alvo (m)")
    ap.add_argument("--elev", type=float, default=65.0, help="elevacao da vista (graus)")
    ap.add_argument("--azim", type=float, default=0.0, help="0 = camera do lado +X do alvo")
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args(rospy.myargv()[1:])

    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("olha_caixa", anonymous=True)
    buf = tf2_ros.Buffer()
    lst = tf2_ros.TransformListener(buf)  # guardado para nao ser descartado
    rospy.sleep(1.5)

    # pose da camera no frame do punho, lida do TF (a verdade do simulador)
    T_ee_cam = tf_to_mat(buf.lookup_transform(EE, CAM, rospy.Time(0), rospy.Duration(3.0)))
    print("T_ee_cam (translacao):", np.round(T_ee_cam[:3, 3], 3))

    tgt = np.array(args.target, float)
    el, az = np.radians(args.elev), np.radians(args.azim)
    horiz = args.dist * np.cos(el)
    cam_pos = tgt + np.array([horiz * np.cos(az), horiz * np.sin(az), args.dist * np.sin(el)])

    T_base_cam = cam_look_at(cam_pos, tgt)
    T_base_ee = T_base_cam.dot(np.linalg.inv(T_ee_cam))   # T_base_cam = T_base_ee * T_ee_cam
    pose = mat_to_pose(T_base_ee)
    print("camera desejada:", np.round(cam_pos, 3))
    print("punho desejado :", np.round(T_base_ee[:3, 3], 3))
    if args.dry:
        return

    group = moveit_commander.MoveGroupCommander("arm")
    group.set_end_effector_link(EE)
    group.set_pose_reference_frame(BASE)
    group.set_planning_time(10.0)
    group.set_num_planning_attempts(5)
    group.set_pose_target(pose)
    ok = group.go(wait=True)
    group.stop()
    group.clear_pose_targets()
    print("movimento executado:", ok)

    rospy.sleep(1.5)
    T_bc = tf_to_mat(buf.lookup_transform(BASE, CAM, rospy.Time(0), rospy.Duration(3.0)))
    to_tgt = tgt - T_bc[:3, 3]
    to_tgt /= np.linalg.norm(to_tgt)
    erro = np.degrees(np.arccos(np.clip(np.dot(T_bc[:3, 2], to_tgt), -1.0, 1.0)))
    print("camera real    :", np.round(T_bc[:3, 3], 3))
    print(f"erro de pontaria (eixo optico vs caixa): {erro:.1f} graus  (deve ser < 3)")


if __name__ == "__main__":
    main()
