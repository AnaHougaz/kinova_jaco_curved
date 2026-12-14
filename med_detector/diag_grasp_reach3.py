#!/usr/bin/env python3
"""Nao move o braco. Mede quando o /compute_ik falha numa pose que a FK garante alcancavel.
Uso: python3 diag_grasp_reach3.py joint_states:=/j2n6s300/joint_states"""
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
from gazebo_nbv_node import compensate_ik_pose, matrix_to_ros_pose  # noqa: E402

BASE, EE = "j2n6s300_link_base", "j2n6s300_end_effector"
SEED = [2.55, 2.50, 5.25, -2.0, 0.0, 0.0]
N = 300


def with_q(state, names, q):
    s = copy.deepcopy(state)
    pos = list(s.joint_state.position)
    for n, v in zip(names, q):
        pos[s.joint_state.name.index(n)] = float(v)
    s.joint_state.position = pos
    return s


def main():
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("diag_grasp_reach3", anonymous=True)
    group = moveit_commander.MoveGroupCommander("arm")
    robot = moveit_commander.RobotCommander()
    state = group.get_current_state()
    names = group.get_active_joints()
    rospy.wait_for_service("/compute_ik")
    rospy.wait_for_service("/compute_fk")
    ik = rospy.ServiceProxy("/compute_ik", GetPositionIK)
    fk = rospy.ServiceProxy("/compute_fk", GetPositionFK)

    def fk_T(q):
        f = GetPositionFKRequest()
        f.header.frame_id = BASE
        f.fk_link_names = [EE]
        f.robot_state = with_q(state, names, q)
        p = fk(f).pose_stamped[0].pose
        T = np.eye(4)
        T[:3, :3] = Rot.from_quat([p.orientation.x, p.orientation.y,
                                   p.orientation.z, p.orientation.w]).as_matrix()
        T[:3, 3] = [p.position.x, p.position.y, p.position.z]
        return T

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
        r.timeout = rospy.Duration(0.1)
        resp = ik(req)
        if resp.error_code.val != 1:
            return None
        sol = dict(zip(resp.solution.joint_state.name, resp.solution.joint_state.position))
        return [sol[n] for n in names]

    print("limites das juntas:")
    bounds = []
    for n in names:
        try:
            lo, hi = robot.get_joint(n).bounds()
        except Exception:
            lo, hi = -np.inf, np.inf
        bounds.append((lo, hi))
        print(f"  {n}: [{lo:.2f}, {hi:.2f}]")

    q_now = list(group.get_current_joint_values())[:6]
    print("\n(a) ida e volta, pose da FK:")
    cases = [("postura atual", q_now), ("SEED", SEED)]
    for q5 in (0.3, 0.6, 1.0, 2.0):
        cases.append((f"SEED q5={q5}", SEED[:4] + [q5, 0.0]))
    cases.append(("SEED q3 embrulhado", SEED[:2] + [SEED[2] - 2 * np.pi] + SEED[3:]))
    for nome, q in cases:
        T = fk_T(q)
        a = solve(T, state)
        b = solve(T, with_q(state, names, q))
        print(f"  {nome:20s} seed=atual: {'ok' if a else 'FALHA'} | seed=q exato: {'ok' if b else 'FALHA'}")

    print(f"\n(b) {N} juntas aleatorias nos limites -> FK -> IK:")
    rng = np.random.default_rng(0)
    rows = []
    for _ in range(N):
        q = []
        for lo, hi in bounds:
            if not np.isfinite(lo) or not np.isfinite(hi) or hi - lo > 6.3:
                lo, hi = -np.pi, np.pi
            q.append(rng.uniform(lo, hi))
        rows.append((q, solve(fk_T(q), state) is not None))
    ok = np.array([r[1] for r in rows])
    print(f"  taxa geral de sucesso: {ok.mean():.0%}")
    Q = np.array([r[0] for r in rows])
    for j in (1, 2):
        m = Q[:, j] >= np.pi
        print(f"  junta {j + 1}: q<pi {ok[~m].mean():.0%} ({(~m).sum()}) | q>=pi {ok[m].mean() if m.any() else float('nan'):.0%} ({m.sum()})")
    m = np.abs(np.arctan2(np.sin(Q[:, 4]), np.cos(Q[:, 4]))) < 0.3
    print(f"  |q5|<0.3 rad: {ok[m].mean() if m.any() else float('nan'):.0%} ({m.sum()}) | resto: {ok[~m].mean():.0%}")


if __name__ == "__main__":
    main()
