#!/usr/bin/env python3
"""Compara FK do MoveIt x TF para o punho, e juntas do MoveIt x /joint_states. Nao move o braco."""
import sys

import moveit_commander
import numpy as np
import rospy
import tf2_ros
from moveit_msgs.srv import GetPositionFK, GetPositionFKRequest
from sensor_msgs.msg import JointState

sys.path.insert(0, "/root/catkin_ws/src/my_workspace/jaco_sim/scripts")
from sync_gazebo_lab import pose_to_mat  # noqa: E402

BASE = "j2n6s300_link_base"
EE = "j2n6s300_end_effector"
JS = "/j2n6s300/joint_states"


def ang(R1, R2):
    c = (np.trace(R1.T.dot(R2)) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def main():
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("diag_fk", anonymous=True)
    buf = tf2_ros.Buffer()
    lst = tf2_ros.TransformListener(buf)
    rospy.sleep(1.5)

    group = moveit_commander.MoveGroupCommander("arm")
    names = group.get_active_joints()
    q_moveit = np.array(group.get_current_joint_values())

    js = rospy.wait_for_message(JS, JointState, timeout=5)
    pos = dict(zip(js.name, js.position))
    q_topic = np.array([pos[n] for n in names])
    print("juntas MoveIt   :", np.round(q_moveit, 3))
    print("juntas topico   :", np.round(q_topic, 3))
    print("diferenca (graus):", np.round(np.degrees(q_moveit - q_topic), 2))

    rospy.wait_for_service("/compute_fk")
    fk = rospy.ServiceProxy("/compute_fk", GetPositionFK)
    req = GetPositionFKRequest()
    req.header.frame_id = BASE
    req.fk_link_names = [EE]
    req.robot_state = group.get_current_state()
    resp = fk(req)
    T_fk = pose_to_mat(resp.pose_stamped[0].pose)

    tr = buf.lookup_transform(BASE, EE, rospy.Time(0), rospy.Duration(3.0))
    from geometry_msgs.msg import Pose
    p = Pose()
    t = tr.transform.translation
    p.position.x, p.position.y, p.position.z = t.x, t.y, t.z
    p.orientation = tr.transform.rotation
    T_tf = pose_to_mat(p)

    print("\npunho FK MoveIt:", np.round(T_fk[:3, 3], 3))
    print("punho TF       :", np.round(T_tf[:3, 3], 3))
    print(f"diferenca: posicao {np.linalg.norm(T_fk[:3, 3] - T_tf[:3, 3]) * 100:.1f} cm | "
          f"orientacao {ang(T_fk[:3, :3], T_tf[:3, :3]):.1f} graus")


if __name__ == "__main__":
    main()
