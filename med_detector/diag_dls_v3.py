#!/usr/bin/env python3
"""Nao move o braco. Resolve a pose de PEGA (bem condicionada) e sobe ate a pre-pega.
Varre inclinacoes e sementes. Uso: python3 diag_dls_v3.py X Y Z_PRE Z_GRASP joint_states:=/j2n6s300/joint_states"""
import copy
import sys

import moveit_commander
import numpy as np
import rospy
from moveit_msgs.srv import (GetPositionFK, GetPositionFKRequest,
                             GetStateValidity, GetStateValidityRequest)
from scipy.spatial.transform import Rotation as Rot

BASE, EE = "j2n6s300_link_base", "j2n6s300_end_effector"
BOX = "caixa_micofenolato"
SEED = [2.55, 2.50, 5.25, -2.0, 0.0, 0.0]
Q_PEGA_V2 = [2.782, 2.216, 5.115, 0.141, 0.431, 0.0]
TILTS = (25, 30, 35, 40, 45)
S5_MIN = 0.03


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
    rospy.init_node("diag_dls_v3", anonymous=True)
    group = moveit_commander.MoveGroupCommander("arm")
    robot = moveit_commander.RobotCommander()
    scene = moveit_commander.PlanningSceneInterface()
    state = group.get_current_state()
    names = group.get_active_joints()
    q_now = np.array(group.get_current_joint_values()[:6])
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

    def task_err(T, p_des, a_des):
        a = T[:3, 2]
        c = np.cross(a, a_des)
        s = np.linalg.norm(c)
        ang = np.arctan2(s, float(np.dot(a, a_des)))
        er = c / s * ang if s > 1e-9 else np.zeros(3)
        return p_des - T[:3, 3], er, np.degrees(ang)

    def j5_of(J6, a):
        u, v = basis(a)
        return np.vstack([J6[:3], u @ J6[3:], v @ J6[3:]]), u, v

    def dls(q, p_des, a_des, q_ref, iters, lam=0.03):
        q = np.clip(np.array(q, float), lo, hi)
        for _ in range(iters):
            T = fk_T(q)
            ep, er, ang = task_err(T, p_des, a_des)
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
        ep, er, ang = task_err(T, p_des, a_des)
        J5, _, _ = j5_of(jac6(q, T), T[:3, 2])
        return q, np.linalg.norm(ep) * 1000, ang, np.linalg.svd(J5, compute_uv=False)[-1]

    rng = np.random.default_rng(0)
    seeds = [np.array(Q_PEGA_V2), np.array(SEED[:4] + [0.8, 0.0])]
    for _ in range(8):
        s = rng.uniform(lo, hi)
        s[0] = rng.uniform(2.0, 3.1)
        s[1] = rng.uniform(1.6, 2.8)
        s[2] = rng.uniform(4.0, 5.8)
        s[5] = 0.0
        seeds.append(s)

    p_g = np.array([X, Y, ZG])
    n = int(np.ceil((ZP - ZG) / 0.01))
    up = [np.array([X, Y, z]) for z in np.linspace(ZG, ZP, n + 1)[1:]]
    summary = []
    for tilt in TILTS:
        t = np.radians(tilt)
        a_des = np.array([np.sin(t) * r[0], np.sin(t) * r[1], -np.cos(t)])
        best = None
        for s in seeds:
            q, ep, ang, s5 = dls(s, p_g, a_des, s, 150)
            v, _ = valid(q)
            if ep < 2.0 and ang < 1.0 and v and s5 >= S5_MIN and (best is None or s5 > best[3]):
                best = (q, ep, ang, s5)
        if best is None:
            print(f"tilt {tilt:2d}: nenhuma pose de pega valida (sigma5>={S5_MIN})")
            continue
        qg = best[0]
        q = qg
        rows = [(ZG, best[1], best[2], best[3], 0.0, True, "", qg.copy())]
        for p in up:
            q_new, ep, ang, s5 = dls(q, p, a_des, qg, 60)
            v, why = valid(q_new)
            dq = np.degrees(np.abs(q_new - q)).max()
            rows.append((p[2], ep, ang, s5, dq, ep < 2.0 and ang < 1.0 and v and s5 >= S5_MIN, why, q_new.copy()))
            q = q_new
        n_ok = sum(x[5] for x in rows)
        summary.append((tilt, n_ok, len(rows), min(x[3] for x in rows), rows))
        print(f"tilt {tilt:2d}: pega sigma5={best[3]:.3f} | subida {n_ok}/{len(rows)} ok | "
              f"min sigma5={min(x[3] for x in rows):.3f} | max dq/passo={max(x[4] for x in rows):.0f} deg")

    if not summary:
        print("sem solucao em nenhuma inclinacao")
        return
    tilt, n_ok, tot, _, rows = max(summary, key=lambda s: (s[1] == s[2], s[1], s[3]))
    print(f"\nMelhor: tilt={tilt}   (z de baixo para cima)")
    print("   z   | err_pos(mm) err_eixo(deg) sigma5 | max|dq|(deg) | status")
    for z, ep, ang, s5, dq, ok, why, _ in rows:
        print(f"{z:+.3f} | {ep:9.2f} {ang:11.2f} {s5:7.3f} | {dq:9.1f}   | {'ok' if ok else 'FALHA ' + why}")
    qg, qp = rows[0][7], rows[-1][7]
    wrap = lambda d: np.degrees(np.arctan2(np.sin(d), np.cos(d)))
    print("q pega     :", np.round(qg, 3).tolist())
    print("q pre-pega :", np.round(qp, 3).tolist())
    print("dist. da postura atual a pre-pega (deg):", np.round(wrap(qp - q_now), 0).tolist())


if __name__ == "__main__":
    main()
