#!/usr/bin/env python3
"""Nao move o braco. Descida por Jacobiano (DLS, 5 DOF: posicao + eixo de aproximacao),
limites das 6 juntas, caixa removida da cena, varias sementes.
Uso: python3 diag_dls_v2.py X Y Z_PRE Z_GRASP [TILT_GRAUS] joint_states:=/j2n6s300/joint_states"""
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
BOX = "caixa_micofenolato"


def with_q(state, names, q):
    s = copy.deepcopy(state)
    pos = list(s.joint_state.position)
    for n, v in zip(names, q):
        pos[s.joint_state.name.index(n)] = float(v)
    s.joint_state.position = pos
    return s


def main():
    args = rospy.myargv()[1:]
    X, Y, ZP, ZG = [float(v) for v in args[:4]]
    tilt = float(args[4]) if len(args) > 4 else 23.0
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("diag_dls_v2", anonymous=True)
    group = moveit_commander.MoveGroupCommander("arm")
    robot = moveit_commander.RobotCommander()
    scene = moveit_commander.PlanningSceneInterface()
    state = group.get_current_state()
    names = group.get_active_joints()
    lo, hi = np.zeros(6), np.zeros(6)
    for i, n in enumerate(names):
        b = robot.get_joint(n).bounds()
        lo[i], hi[i] = b[0] + 0.01, b[1] - 0.01
    scene.remove_world_object(BOX)
    rospy.sleep(1.0)
    rospy.wait_for_service("/compute_fk")
    rospy.wait_for_service("/check_state_validity")
    fk = rospy.ServiceProxy("/compute_fk", GetPositionFK)
    chk = rospy.ServiceProxy("/check_state_validity", GetStateValidity)

    r = np.array([X, Y]) / np.hypot(X, Y)
    t = np.radians(tilt)
    a_des = np.array([np.sin(t) * r[0], np.sin(t) * r[1], -np.cos(t)])  # ponta para fora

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
        rq = GetStateValidityRequest()
        rq.robot_state = with_q(state, names, q)
        rq.group_name = "arm"
        resp = chk(rq)
        if resp.valid:
            return True, ""
        c = resp.contacts[0] if resp.contacts else None
        return False, (f"{c.contact_body_1} x {c.contact_body_2}" if c else "limite/outro")

    def jac6(q, T0, eps=1e-4):
        J = np.zeros((6, 6))
        for i in range(6):
            d = np.array(q, float)
            d[i] += eps
            T1 = fk_T(d)
            J[:3, i] = (T1[:3, 3] - T0[:3, 3]) / eps
            J[3:, i] = Rot.from_matrix(T1[:3, :3] @ T0[:3, :3].T).as_rotvec() / eps
        return J

    def basis(a):
        u = np.cross(a, [1.0, 0.0, 0.0])
        if np.linalg.norm(u) < 0.3:
            u = np.cross(a, [0.0, 1.0, 0.0])
        u /= np.linalg.norm(u)
        return u, np.cross(a, u)

    def task_err(T, p_des):
        a = T[:3, 2]
        c = np.cross(a, a_des)
        s = np.linalg.norm(c)
        ang = np.arctan2(s, float(np.dot(a, a_des)))
        er = c / s * ang if s > 1e-9 else np.zeros(3)
        return p_des - T[:3, 3], er, np.degrees(ang)

    def j5_of(J6, a):
        u, v = basis(a)
        return np.vstack([J6[:3], u @ J6[3:], v @ J6[3:]]), u, v

    def dls(q, p_des, q_ref, iters, lam=0.03):
        q = np.clip(np.array(q, float), lo, hi)
        for _ in range(iters):
            T = fk_T(q)
            ep, er, ang = task_err(T, p_des)
            if np.linalg.norm(ep) < 5e-4 and ang < 0.5:
                break
            J5, u, v = j5_of(jac6(q, T), T[:3, 2])
            e = np.concatenate([ep, [u @ er, v @ er]])
            Jp = J5.T @ np.linalg.inv(J5 @ J5.T + lam ** 2 * np.eye(5))
            dq = Jp @ e + (np.eye(6) - Jp @ J5) @ (0.1 * (q_ref - q))
            n = np.linalg.norm(dq)
            if n > 0.15:
                dq *= 0.15 / n
            q = np.clip(q + dq, lo, hi)
        T = fk_T(q)
        ep, er, ang = task_err(T, p_des)
        J6 = jac6(q, T)
        J5, _, _ = j5_of(J6, T[:3, 2])
        return (q, np.linalg.norm(ep) * 1000, ang,
                np.linalg.svd(J6, compute_uv=False)[-1], np.linalg.svd(J5, compute_uv=False)[-1])

    seeds = [("ATUAL", list(group.get_current_joint_values())[:6])]
    for q5 in (0.0, 0.8, 1.6, 2.4, -0.8, -1.6):
        seeds.append((f"SEED q5={q5:+.1f}", SEED[:4] + [q5, 0.0]))

    n = int(np.ceil((ZP - ZG) / 0.01))
    path = [np.array([X, Y, z]) for z in np.linspace(ZP, ZG, n + 1)]
    print(f"alvo xy=({X},{Y}) z_pre={ZP} z_grasp={ZG} tilt={tilt}  (eixo de aproximacao para fora)")
    results = []
    for name, q0 in seeds:
        q0 = np.clip(np.array(q0, float), lo, hi)
        q = q0
        rows = []
        for k, p in enumerate(path):
            q_new, ep, ang, s6, s5 = dls(q, p, q0, 120 if k == 0 else 30)
            dq = np.degrees(np.abs(q_new - q)).max()
            v, why = valid(q_new)
            ok = ep < 2.0 and ang < 1.0 and v
            rows.append((p[2], ep, ang, s6, s5, dq, ok, why, q_new.copy()))
            q = q_new
        n_ok = sum(r_[6] for r_ in rows)
        results.append((name, rows, n_ok))
        print(f"{name:14s}: {n_ok:2d}/{len(rows)} ok | min sigma6={min(r_[3] for r_ in rows):.3f} "
              f"min sigma5={min(r_[4] for r_ in rows):.3f} | max dq/passo={max(r_[5] for r_ in rows):.0f} deg")

    name, rows, n_ok = max(results, key=lambda r_: (r_[2], min(x[3] for x in r_[1])))
    print(f"\nMelhor semente: {name}")
    print("   z   | err_pos(mm) err_eixo(deg) sigma6 sigma5 | max|dq|(deg) | status")
    for z, ep, ang, s6, s5, dq, ok, why, _ in rows:
        print(f"{z:+.3f} | {ep:9.2f} {ang:11.2f} {s6:8.3f} {s5:6.3f} | {dq:9.1f}   | "
              f"{'ok' if ok else 'FALHA ' + why}")
    print("q pre-pega :", np.round(rows[0][8], 3).tolist())
    print("q pega     :", np.round(rows[-1][8], 3).tolist())


if __name__ == "__main__":
    main()
