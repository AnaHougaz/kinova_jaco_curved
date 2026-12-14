#!/usr/bin/env python3
"""Nao move o braco. Descida por Jacobiano (DLS) a partir do SEED, sem /compute_ik.
Uso: python3 diag_dls_descent.py X Y Z_PRE Z_GRASP joint_states:=/j2n6s300/joint_states"""
import copy
import sys

import moveit_commander
import numpy as np
import rospy
from moveit_msgs.srv import (GetPositionFK, GetPositionFKRequest,
                             GetStateValidity, GetStateValidityRequest)
from scipy.spatial.transform import Rotation as Rot

BASE, EE = "j2n6s300_link_base", "j2n6s300_end_effector"
SEED = [2.55, 2.50, 5.25, -2.0, 0.0, 0.0]
LIM = {1: (0.82, 5.46), 2: (0.33, 5.95)}  # juntas 2 e 3, do diag anterior


def with_q(state, names, q):
    s = copy.deepcopy(state)
    pos = list(s.joint_state.position)
    for n, v in zip(names, q):
        pos[s.joint_state.name.index(n)] = float(v)
    s.joint_state.position = pos
    return s


def main():
    X, Y, ZP, ZG = [float(v) for v in rospy.myargv()[1:5]]
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("diag_dls_descent", anonymous=True)
    group = moveit_commander.MoveGroupCommander("arm")
    state = group.get_current_state()
    names = group.get_active_joints()
    rospy.wait_for_service("/compute_fk")
    rospy.wait_for_service("/check_state_validity")
    fk = rospy.ServiceProxy("/compute_fk", GetPositionFK)
    chk = rospy.ServiceProxy("/check_state_validity", GetStateValidity)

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

    def valid(q):
        r = GetStateValidityRequest()
        r.robot_state = with_q(state, names, q)
        r.group_name = "arm"
        resp = chk(r)
        if resp.valid:
            return True, ""
        c = resp.contacts[0] if resp.contacts else None
        return False, (f"{c.contact_body_1} x {c.contact_body_2}" if c else "limite/outro")

    def jac(q, T0, eps=1e-4):
        J = np.zeros((6, 6))
        for i in range(6):
            dq = np.array(q, float)
            dq[i] += eps
            T1 = fk_T(dq)
            J[:3, i] = (T1[:3, 3] - T0[:3, 3]) / eps
            J[3:, i] = Rot.from_matrix(T1[:3, :3] @ T0[:3, :3].T).as_rotvec() / eps
        return J

    def err(T, T_des):
        ep = T_des[:3, 3] - T[:3, 3]
        er = Rot.from_matrix(T_des[:3, :3] @ T[:3, :3].T).as_rotvec()
        return ep, er

    def dls(q, T_des, lam=0.03, iters=60):
        q = np.array(q, float)
        for _ in range(iters):
            T = fk_T(q)
            ep, er = err(T, T_des)
            if np.linalg.norm(ep) < 5e-4 and np.degrees(np.linalg.norm(er)) < 0.5:
                break
            J = jac(q, T)
            e = np.concatenate([ep, er])
            dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
            n = np.linalg.norm(dq)
            if n > 0.15:
                dq *= 0.15 / n
            q = q + dq
        T = fk_T(q)
        ep, er = err(T, T_des)
        s = np.linalg.svd(jac(q, T), compute_uv=False)[-1]
        return q, np.linalg.norm(ep) * 1000, np.degrees(np.linalg.norm(er)), s

    q = np.array(SEED, float)
    T0 = fk_T(q)
    R = T0[:3, :3]
    print("SEED pos =", np.round(T0[:3, 3], 3), "| valido:", valid(q))
    a0, a1, a2 = T0[:3, 3], np.array([X, Y, ZP]), np.array([X, Y, ZG])
    pts = []
    for a, b in ((a0, a1), (a1, a2)):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / 0.01)))
        pts += [(1 - t) * a + t * b for t in np.linspace(0, 1, n + 1)[1:]]

    print("   x      y      z  | err_pos(mm) err_rot(deg) sigma_min | max|dq|(deg) | limites | valido")
    n_ok = 0
    for p in pts:
        T_des = np.eye(4)
        T_des[:3, :3] = R
        T_des[:3, 3] = p
        q_new, ep, er, s = dls(q, T_des)
        dq = np.degrees(np.abs(q_new - q)).max()
        lim = all(LIM[j][0] <= q_new[j] <= LIM[j][1] for j in LIM)
        ok_conv = ep < 2.0 and er < 1.0
        v, why = valid(q_new)
        print(f"{p[0]:+.3f} {p[1]:+.3f} {p[2]:+.3f} | {ep:9.2f} {er:11.2f} {s:9.3f} | {dq:10.1f}   | "
              f"{'ok' if lim else 'FORA'} | {'ok' if v else 'COLIDE ' + why}"
              f"{'' if ok_conv else '  << NAO CONVERGIU'}")
        if ok_conv and lim and v:
            n_ok += 1
        q = q_new
    print(f"\n{n_ok}/{len(pts)} passos ok | q final = {np.round(q, 3).tolist()}")


if __name__ == "__main__":
    main()
