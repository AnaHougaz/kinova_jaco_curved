#!/usr/bin/env python3
"""Nao move o braco. Varre inclinacao x yaw x seed (cotovelo alto / postura atual), com e sem
colisao, e conta quantas combinacoes tem IK para a posicao dada.
Uso: python3 diag_grasp_reach.py X Y Z joint_states:=/j2n6s300/joint_states"""
import copy
import sys

import moveit_commander
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionIK, GetPositionIKRequest
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, "/root/catkin_ws/src/my_workspace/med_detector/core")
from gazebo_nbv_node import (compensate_ik_pose, matrix_to_ros_pose,  # noqa: E402
                             top_down_quaternion_xyzw)

BASE, EE = "j2n6s300_link_base", "j2n6s300_end_effector"
ELBOW_UP_SEED = [2.55, 2.50, 5.25, -2.0, 0.0, 0.0]
YAWS = (0, 45, -45, 90, -90, 135, -135, 180)
TILTS = (0, 10, 20, 30, 40)


def tilted(yaw, tilt, az):
    R0 = Rot.from_quat(top_down_quaternion_xyzw(yaw)).as_matrix()
    axis = np.array([-np.sin(az), np.cos(az), 0.0])
    return Rot.from_rotvec(np.radians(tilt) * axis).as_matrix() @ R0


def with_seed(state, names, q):
    s = copy.deepcopy(state)
    pos = list(s.joint_state.position)
    for n, v in zip(names, q):
        pos[s.joint_state.name.index(n)] = v
    s.joint_state.position = pos
    return s


def main():
    pos = np.array([float(v) for v in rospy.myargv()[1:4]])
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("diag_grasp_reach", anonymous=True)
    group = moveit_commander.MoveGroupCommander("arm")
    state = group.get_current_state()
    names = group.get_active_joints()
    rospy.wait_for_service("/compute_ik")
    ik = rospy.ServiceProxy("/compute_ik", GetPositionIK)
    az = float(np.arctan2(pos[1], pos[0]))
    seeds = {"ALTO": with_seed(state, names, ELBOW_UP_SEED), "ATUAL": state}
    cols = [(s, c) for s in seeds for c in (False, True)]

    print(f"alvo xyz={np.round(pos, 3)}  r={np.hypot(pos[0], pos[1]):.2f} m")
    print("tilt | " + " | ".join(f"{s}/{'com' if c else 'sem'}_col" for s, c in cols))
    first = {}
    for tilt in TILTS:
        row = []
        for sname, coll in cols:
            n = tot = 0
            for sgn in ((1,) if tilt == 0 else (1, -1)):
                for yaw in YAWS:
                    tot += 1
                    T = np.eye(4)
                    T[:3, :3] = tilted(yaw, sgn * tilt, az)
                    T[:3, 3] = pos
                    req = GetPositionIKRequest()
                    r = req.ik_request
                    r.group_name = "arm"
                    r.robot_state = seeds[sname]
                    r.avoid_collisions = coll
                    r.ik_link_name = EE
                    r.pose_stamped = PoseStamped()
                    r.pose_stamped.header.frame_id = BASE
                    r.pose_stamped.pose = compensate_ik_pose(matrix_to_ros_pose(T))
                    r.timeout = rospy.Duration(0.2)
                    resp = ik(req)
                    if resp.error_code.val == 1:
                        n += 1
                        sol = dict(zip(resp.solution.joint_state.name,
                                       resp.solution.joint_state.position))
                        first.setdefault((sname, coll),
                                         (sgn * tilt, yaw, sol[names[1]], sol[names[2]]))
            row.append(f"{n:2d}/{tot:<2d}")
        print(f"{tilt:4d} | " + " | ".join(f"{x:>11}" for x in row))
    print("\nprimeira solucao (tilt, yaw, q2, q3):")
    for k, v in first.items():
        print(f"  seed={k[0]} colisao={k[1]}: tilt={v[0]:+d} yaw={v[1]:+d} q2={v[2]:.2f} q3={v[3]:.2f}")


if __name__ == "__main__":
    main()
