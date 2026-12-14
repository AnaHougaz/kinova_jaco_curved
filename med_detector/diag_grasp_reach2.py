#!/usr/bin/env python3
"""Nao move o braco. (1) FK da pre-pega em cotovelo alto + ida e volta no IK.
(2) Em cada posicao dada, testa orientacoes aleatorias e mede a inclinacao do eixo de aproximacao.
Uso: python3 diag_grasp_reach2.py joint_states:=/j2n6s300/joint_states"""
import copy
import sys

import moveit_commander
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import (GetPositionFK, GetPositionFKRequest,
                             GetPositionIK, GetPositionIKRequest)
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, "/root/catkin_ws/src/my_workspace/med_detector/core")
from gazebo_nbv_node import (compensate_ik_pose, matrix_to_ros_pose,  # noqa: E402
                             top_down_quaternion_xyzw)

BASE, EE = "j2n6s300_link_base", "j2n6s300_end_effector"
SEED = [2.55, 2.50, 5.25, -2.0, 0.0, 0.0]
N = 800
POSITIONS = [(-0.443, -0.253, 0.17), (-0.443, -0.253, 0.07)]


def with_q(state, names, q):
    s = copy.deepcopy(state)
    pos = list(s.joint_state.position)
    for n, v in zip(names, q):
        pos[s.joint_state.name.index(n)] = v
    s.joint_state.position = pos
    return s


def main():
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("diag_grasp_reach2", anonymous=True)
    group = moveit_commander.MoveGroupCommander("arm")
    state = group.get_current_state()
    names = group.get_active_joints()
    rospy.wait_for_service("/compute_ik")
    rospy.wait_for_service("/compute_fk")
    ik = rospy.ServiceProxy("/compute_ik", GetPositionIK)
    fk = rospy.ServiceProxy("/compute_fk", GetPositionFK)

    def solve(T, st):
        req = GetPositionIKRequest()
        r = req.ik_request
        r.group_name = "arm"
        r.robot_state = st
        r.avoid_collisions = False
        r.ik_link_name = EE
        r.pose_stamped = PoseStamped()
        r.pose_stamped.header.frame_id = BASE
        r.pose_stamped.pose = compensate_ik_pose(matrix_to_ros_pose(T))
        r.timeout = rospy.Duration(0.05)
        resp = ik(req)
        if resp.error_code.val != 1:
            return None
        sol = dict(zip(resp.solution.joint_state.name, resp.solution.joint_state.position))
        return [sol[n] for n in names]

    # (1) FK da pre-pega e ida e volta
    f = GetPositionFKRequest()
    f.header.frame_id = BASE
    f.fk_link_names = [EE]
    f.robot_state = with_q(state, names, SEED)
    p = fk(f).pose_stamped[0].pose
    T_seed = np.eye(4)
    T_seed[:3, :3] = Rot.from_quat([p.orientation.x, p.orientation.y,
                                    p.orientation.z, p.orientation.w]).as_matrix()
    T_seed[:3, 3] = [p.position.x, p.position.y, p.position.z]
    print("FK do SEED: pos =", np.round(T_seed[:3, 3], 3))
    for i, a in enumerate("xyz"):
        print(f"  eixo {a} do EE na base =", np.round(T_seed[:3, i], 2))
    for nome, st in (("ALTO", with_q(state, names, SEED)), ("ATUAL", state)):
        q = solve(T_seed, st)
        print(f"ida e volta seed={nome}:", "SEM solucao" if q is None else np.round(q, 2))

    # eixo de aproximacao segundo top_down_quaternion_xyzw
    Rtd = Rot.from_quat(top_down_quaternion_xyzw(0.0)).as_matrix()
    k = int(np.argmin(Rtd[2, :]))
    print(f"\ntop_down(0): eixo {'xyz'[k]} do EE aponta para z_base={Rtd[2, k]:+.2f} "
          f"(esperado perto de -1). Matriz:\n{np.round(Rtd, 2)}")

    # (2) amostragem de orientacoes
    Rs = Rot.random(N, random_state=0).as_matrix()
    for pos in POSITIONS:
        pos = np.array(pos)
        az = np.arctan2(pos[1], pos[0])
        rad = np.array([np.cos(az), np.sin(az)])
        hits = []
        for R in Rs:
            T = np.eye(4)
            T[:3, :3] = R
            T[:3, 3] = pos
            q = solve(T, state)
            if q is None:
                continue
            a = R[:, k]
            tilt = np.degrees(np.arccos(np.clip(-a[2], -1, 1)))
            lean = float(np.dot(a[:2], rad))  # >0: ponta da garra para fora da base
            hits.append((tilt, lean, q))
        print(f"\nalvo {pos} r={np.hypot(pos[0], pos[1]):.2f} m: {len(hits)}/{N} orientacoes com IK")
        if hits:
            ts = np.array([h[0] for h in hits])
            print("  inclinacao do eixo de aproximacao: " +
                  " ".join(f"<={t}:{int((ts <= t).sum())}" for t in (10, 20, 30, 45, 60, 90)))
            for tilt, lean, q in sorted(hits, key=lambda h: h[0])[:5]:
                print(f"  tilt={tilt:5.1f}  lean={'fora' if lean > 0 else 'dentro'}  q={np.round(q, 2)}")


if __name__ == "__main__":
    main()
