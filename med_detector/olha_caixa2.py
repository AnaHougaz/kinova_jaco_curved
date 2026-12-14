#!/usr/bin/env python3
"""
Teste de pontaria v2: move o braco para a CAMERA olhar a caixa, usando o
T_ee_cam real do TF. Varre o roll em torno do eixo optico ate o MoveIt
achar um plano (o roll nao muda para onde a camera olha, so a rotacao da imagem).

  python3 olha_caixa2.py
  python3 olha_caixa2.py --elev 50 --dist 0.40 --azim 30
  python3 olha_caixa2.py --dry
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
ROLLS = [0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180]


def tf_to_mat(tr):
    p = Pose()
    t = tr.transform.translation
    p.position.x, p.position.y, p.position.z = t.x, t.y, t.z
    p.orientation = tr.transform.rotation
    return pose_to_mat(p)


def cam_look_at(cam_pos, target, up=(0.0, 0.0, 1.0)):
    """T_base_cam no frame OPTICO (z frente, x direita, y baixo), 'cima' do mundo para cima."""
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


def rot_z(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    return T


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", type=float, nargs=3, default=[-0.45, -0.26, 0.04])
    ap.add_argument("--dist", type=float, default=0.45)
    ap.add_argument("--elev", type=float, default=65.0)
    ap.add_argument("--azim", type=float, default=0.0)
    ap.add_argument("--plan-time", type=float, default=3.0, help="s por tentativa de roll")
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args(rospy.myargv()[1:])

    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("olha_caixa2", anonymous=True)
    buf = tf2_ros.Buffer()
    lst = tf2_ros.TransformListener(buf)  # guardado para nao ser descartado
    if not buf.can_transform(EE, CAM, rospy.Time(0), rospy.Duration(10.0)):
        raise RuntimeError(f"TF {EE} -> {CAM} indisponivel")
    T_ee_cam = tf_to_mat(buf.lookup_transform(EE, CAM, rospy.Time(0), rospy.Duration(2.0)))
    print("T_ee_cam (translacao):", np.round(T_ee_cam[:3, 3], 3))

    tgt = np.array(args.target, float)
    el, az = np.radians(args.elev), np.radians(args.azim)
    horiz = args.dist * np.cos(el)
    cam_pos = tgt + np.array([horiz * np.cos(az), horiz * np.sin(az), args.dist * np.sin(el)])
    print("camera desejada:", np.round(cam_pos, 3))
    if args.dry:
        return

    group = moveit_commander.MoveGroupCommander("arm")
    group.set_end_effector_link(EE)
    group.set_pose_reference_frame(BASE)
    group.set_planning_time(args.plan_time)
    group.set_num_planning_attempts(3)

    done = False
    for roll in ROLLS:
        T_base_ee = cam_look_at(cam_pos, tgt).dot(rot_z(roll)).dot(np.linalg.inv(T_ee_cam))
        group.set_start_state_to_current_state()
        group.set_pose_target(mat_to_pose(T_base_ee))
        res = group.plan()
        if isinstance(res, tuple):
            ok, traj = bool(res[0]), res[1]
        else:
            ok, traj = bool(res.joint_trajectory.points), res
        print(f"roll={roll:+4d}: {'PLANO OK' if ok else 'sem plano'}")
        if ok:
            done = group.execute(traj, wait=True)
            break
    group.stop()
    group.clear_pose_targets()

    if not done:
        print("Nenhum roll teve plano. Tente --elev 50 --dist 0.40 ou --azim 30.")
        return
    rospy.sleep(1.5)
    T_bc = tf_to_mat(buf.lookup_transform(BASE, CAM, rospy.Time(0), rospy.Duration(3.0)))
    to_tgt = tgt - T_bc[:3, 3]
    to_tgt /= np.linalg.norm(to_tgt)
    erro = np.degrees(np.arccos(np.clip(np.dot(T_bc[:3, 2], to_tgt), -1.0, 1.0)))
    print("camera real:", np.round(T_bc[:3, 3], 3))
    print(f"erro de pontaria: {erro:.1f} graus  (deve ser < 3)")


if __name__ == "__main__":
    main()
