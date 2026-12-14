#!/usr/bin/env python3
"""Separa: (1) IK resolve o link certo? (2) a execucao chega na meta? Sem --exec nao move o braco."""
import argparse
import sys

import moveit_commander
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.srv import (GetPositionFK, GetPositionFKRequest,
                             GetPositionIK, GetPositionIKRequest)

sys.path.insert(0, "/root/catkin_ws/src/my_workspace/jaco_sim/scripts")
from sync_gazebo_lab import mat_to_pose, pose_to_mat  # noqa: E402

BASE = "j2n6s300_link_base"
EE = "j2n6s300_end_effector"
CAM = "camera_color_optical_frame"
T_COMP = np.array([[0., -1., 0., 0.], [1., 0., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]])
T_COMP = np.array([[0., -1., 0., 0.], [1., 0., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]])
T_COMP = np.array([[0., -1., 0., 0.], [1., 0., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]])
T_COMP = np.array([[0., -1., 0., 0.], [1., 0., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]])
CONT = np.array([True, False, False, True, True, True])


def tf_to_mat(tr):
    p = Pose()
    t = tr.transform.translation
    p.position.x, p.position.y, p.position.z = t.x, t.y, t.z
    p.orientation = tr.transform.rotation
    return pose_to_mat(p)


def cam_look_at(cam_pos, target, up=(0.0, 0.0, 1.0)):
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


def diff(Ta, Tb):
    c = (np.trace(Ta[:3, :3].T.dot(Tb[:3, :3])) - 1.0) / 2.0
    return (np.linalg.norm(Ta[:3, 3] - Tb[:3, 3]) * 100.0,
            float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0)))))


def wrap_pi(a):
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--azim", type=float, default=45.0)
    ap.add_argument("--elev", type=float, default=65.0)
    ap.add_argument("--dist", type=float, default=0.45)
    ap.add_argument("--roll", type=float, default=-60.0)
    ap.add_argument("--exec", action="store_true")
    args = ap.parse_args(rospy.myargv()[1:])

    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("diag_ik_exec", anonymous=True)
    buf = tf2_ros.Buffer()
    lst = tf2_ros.TransformListener(buf)
    buf.can_transform(EE, CAM, rospy.Time(0), rospy.Duration(10.0))
    T_ee_cam = tf_to_mat(buf.lookup_transform(EE, CAM, rospy.Time(0), rospy.Duration(2.0)))

    group = moveit_commander.MoveGroupCommander("arm")
    tip = group.get_end_effector_link()
    print("link de ponta do grupo 'arm':", tip, "| link que estou pedindo:", EE)
    names = group.get_active_joints()
    q0 = np.array(group.get_current_joint_values())

    tgt = np.array([-0.45, -0.26, 0.04])
    el, az = np.radians(args.elev), np.radians(args.azim)
    cam_pos = tgt + np.array([args.dist * np.cos(el) * np.cos(az),
                              args.dist * np.cos(el) * np.sin(az),
                              args.dist * np.sin(el)])
    T_cam = cam_look_at(cam_pos, tgt).dot(rot_z(args.roll))
    T_req = T_cam.dot(np.linalg.inv(T_ee_cam))
    print("camera pedida:", np.round(cam_pos, 3), "| punho pedido:", np.round(T_req[:3, 3], 3))

    rospy.wait_for_service("/compute_ik")
    rospy.wait_for_service("/compute_fk")
    ik = rospy.ServiceProxy("/compute_ik", GetPositionIK)
    fk = rospy.ServiceProxy("/compute_fk", GetPositionFK)

    req = GetPositionIKRequest()
    r = req.ik_request
    r.group_name = "arm"
    r.robot_state = group.get_current_state()
    r.avoid_collisions = False
    r.ik_link_name = EE
    r.pose_stamped = PoseStamped()
    r.pose_stamped.header.frame_id = BASE
    r.pose_stamped.pose = mat_to_pose(T_req.dot(T_COMP))
    r.timeout = rospy.Duration(0.5)
    resp = ik(req)
    if resp.error_code.val != 1:
        print("IK sem solucao para esta pose (code %d). Tente outro --azim/--roll." % resp.error_code.val)
        return
    pos = dict(zip(resp.solution.joint_state.name, resp.solution.joint_state.position))
    q_sol = np.array([pos[n] for n in names])
    print("juntas da solucao IK:", np.round(q_sol, 3))

    links = [EE] if tip == EE else [EE, tip]
    freq = GetPositionFKRequest()
    freq.header.frame_id = BASE
    freq.fk_link_names = links
    freq.robot_state = resp.solution
    fresp = fk(freq)
    print("\n[1] FK da solucao IK vs pose pedida (o link certo deve dar ~0 cm / ~0 graus):")
    for name, ps in zip(fresp.fk_link_names, fresp.pose_stamped):
        dp, da = diff(pose_to_mat(ps.pose), T_req)
        print(f"    {name:28s}: {dp:6.1f} cm | {da:6.1f} graus")

    if not args.exec:
        print("\n(sem --exec: o braco nao foi movido)")
        return

    qa = np.where(CONT, q0 + wrap_pi(q_sol - q0), q_sol)
    group.set_planning_time(5.0)
    group.set_joint_value_target(qa.tolist())
    res = group.plan()
    ok, traj = (bool(res[0]), res[1]) if isinstance(res, tuple) else (bool(res.joint_trajectory.points), res)
    if not ok:
        print("sem trajetoria ate essa solucao")
        return
    print("\nexecutou:", group.execute(traj, wait=True))
    group.stop()
    rospy.sleep(2.0)
    q_fim = np.array(group.get_current_joint_values())
    print("[2] juntas finais - meta (graus):", np.round(np.degrees(wrap_pi(q_fim - qa)), 2))
    T_bc = tf_to_mat(buf.lookup_transform(BASE, CAM, rospy.Time(0), rospy.Duration(3.0)))
    dp, da = diff(T_bc, T_cam)
    print(f"[3] camera real vs camera pedida: {dp:.1f} cm | {da:.1f} graus")


if __name__ == "__main__":
    main()
