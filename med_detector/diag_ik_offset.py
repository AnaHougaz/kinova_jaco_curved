#!/usr/bin/env python3
"""Mede o deslocamento de orientacao entre a pose pedida ao /compute_ik e a FK da solucao.
Se for o mesmo em todas as poses, e um offset fixo e da para compensar. Nao move o braco."""
import sys

import moveit_commander
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.srv import (GetPositionFK, GetPositionFKRequest,
                             GetPositionIK, GetPositionIKRequest)
from scipy.spatial.transform import Rotation as Rot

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
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("diag_ik_offset", anonymous=True)
    buf = tf2_ros.Buffer()
    lst = tf2_ros.TransformListener(buf)
    buf.can_transform(EE, CAM, rospy.Time(0), rospy.Duration(10.0))
    T_ee_cam = tf_to_mat(buf.lookup_transform(EE, CAM, rospy.Time(0), rospy.Duration(2.0)))

    group = moveit_commander.MoveGroupCommander("arm")
    state = group.get_current_state()
    rospy.wait_for_service("/compute_ik")
    rospy.wait_for_service("/compute_fk")
    ik = rospy.ServiceProxy("/compute_ik", GetPositionIK)
    fk = rospy.ServiceProxy("/compute_fk", GetPositionFK)

    tgt = np.array([-0.45, -0.26, 0.04])
    offs = []
    print("azim elev roll |  pos(cm)  | offset em rotvec no frame do punho (graus)")
    for az in (0, 45, -45, 90, -90):
        for el in (65, 50):
            for roll in (0, -60, 60, 120):
                d = 0.45 if el == 65 else 0.40
                cp = tgt + d * np.array([np.cos(np.radians(el)) * np.cos(np.radians(az)),
                                         np.cos(np.radians(el)) * np.sin(np.radians(az)),
                                         np.sin(np.radians(el))])
                T_req = cam_look_at(cp, tgt).dot(rot_z(roll)).dot(np.linalg.inv(T_ee_cam))
                req = GetPositionIKRequest()
                r = req.ik_request
                r.group_name = "arm"
                r.robot_state = state
                r.avoid_collisions = False
                r.ik_link_name = EE
                r.pose_stamped = PoseStamped()
                r.pose_stamped.header.frame_id = BASE
                r.pose_stamped.pose = mat_to_pose(T_req)
                r.timeout = rospy.Duration(0.5)
                resp = ik(req)
                if resp.error_code.val != 1:
                    continue
                f = GetPositionFKRequest()
                f.header.frame_id = BASE
                f.fk_link_names = [EE]
                f.robot_state = resp.solution
                T_fk = pose_to_mat(fk(f).pose_stamped[0].pose)
                R_off = Rot.from_matrix(T_req[:3, :3].T.dot(T_fk[:3, :3]))
                offs.append(R_off)
                dp = np.linalg.norm(T_req[:3, 3] - T_fk[:3, 3]) * 100
                print(f"{az:+4d} {el:4d} {roll:+4d} | {dp:6.1f}   | {np.round(np.degrees(R_off.as_rotvec()), 1)}")
        if len(offs) >= 14:
            break

    if not offs:
        print("nenhuma solucao de IK")
        return
    spread = max((o.inv() * offs[0]).magnitude() for o in offs)
    print(f"\n{len(offs)} poses | maior diferenca entre offsets: {np.degrees(spread):.2f} graus")
    if np.degrees(spread) < 1.5:
        Rc = offs[0].as_matrix().T      # inversa do offset
        print("OFFSET FIXO. Cole no codigo (pose enviada ao IK = T_pedida @ T_COMP):")
        print("T_COMP = np.eye(4)")
        print("T_COMP[:3, :3] = np.array(", np.round(Rc, 6).tolist(), ")")
    else:
        print("Offset NAO e fixo: me mande esta saida inteira.")


if __name__ == "__main__":
    main()
