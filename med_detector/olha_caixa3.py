#!/usr/bin/env python3
"""
Teste de pontaria v3: acha uma pose em que a CAMERA olha a caixa, usando
/compute_ik (timeout maior) e o T_ee_cam real do TF. Varre azimute, vista e roll,
mostra o que e viavel e, se achar, executa a de menor movimento.

  python3 olha_caixa3.py            # varre e executa a melhor
  python3 olha_caixa3.py --no-exec  # so varre e mostra a tabela
"""
import argparse
import sys

import moveit_commander
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.srv import GetPositionIK, GetPositionIKRequest

sys.path.insert(0, "/root/catkin_ws/src/my_workspace/jaco_sim/scripts")
from sync_gazebo_lab import mat_to_pose, pose_to_mat  # noqa: E402

BASE = "j2n6s300_link_base"
EE = "j2n6s300_end_effector"
CAM = "camera_color_optical_frame"
ROLLS = [0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180]
AZIMS = [0, 45, -45, 90, -90, 135, -135]
VIEWS = [(65.0, 0.45), (50.0, 0.40)]            # (elevacao em graus, distancia em m)
CONT = np.array([True, False, False, True, True, True])  # juntas continuas do j2n6s300


def wrap_pi(a):
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi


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
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", type=float, nargs=3, default=[-0.45, -0.26, 0.04])
    ap.add_argument("--ik-timeout", type=float, default=0.3)
    ap.add_argument("--no-exec", action="store_true")
    args = ap.parse_args(rospy.myargv()[1:])

    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("olha_caixa3", anonymous=True)
    buf = tf2_ros.Buffer()
    lst = tf2_ros.TransformListener(buf)  # guardado para nao ser descartado
    if not buf.can_transform(EE, CAM, rospy.Time(0), rospy.Duration(10.0)):
        raise RuntimeError(f"TF {EE} -> {CAM} indisponivel")
    T_ee_cam = tf_to_mat(buf.lookup_transform(EE, CAM, rospy.Time(0), rospy.Duration(2.0)))
    print("T_ee_cam (translacao):", np.round(T_ee_cam[:3, 3], 3))

    group = moveit_commander.MoveGroupCommander("arm")
    group.set_end_effector_link(EE)
    group.set_pose_reference_frame(BASE)
    names = group.get_active_joints()
    q0 = np.array(group.get_current_joint_values())
    seed = group.get_current_state()

    rospy.wait_for_service("/compute_ik")
    ik = rospy.ServiceProxy("/compute_ik", GetPositionIK)

    def solve(pose, collisions):
        req = GetPositionIKRequest()
        r = req.ik_request
        r.group_name = "arm"
        r.robot_state = seed
        r.avoid_collisions = collisions
        r.ik_link_name = EE
        r.pose_stamped = PoseStamped()
        r.pose_stamped.header.frame_id = BASE
        r.pose_stamped.pose = pose
        r.timeout = rospy.Duration(args.ik_timeout)
        resp = ik(req)
        if resp.error_code.val != 1:
            return None
        pos = dict(zip(resp.solution.joint_state.name, resp.solution.joint_state.position))
        return np.array([pos[n] for n in names])

    tgt = np.array(args.target, float)
    found = []
    print("\nazimute  elev  dist | IK existe | IK sem colisao")
    for az in AZIMS:
        for el, d in VIEWS:
            horiz = d * np.cos(np.radians(el))
            cam_pos = tgt + np.array([horiz * np.cos(np.radians(az)),
                                      horiz * np.sin(np.radians(az)),
                                      d * np.sin(np.radians(el))])
            n_ik = n_ok = 0
            for roll in ROLLS:
                T_ee = cam_look_at(cam_pos, tgt).dot(rot_z(roll)).dot(np.linalg.inv(T_ee_cam))
                pose = mat_to_pose(T_ee)
                if solve(pose, False) is None:
                    continue
                n_ik += 1
                qc = solve(pose, True)
                if qc is None:
                    continue
                n_ok += 1
                qa = np.where(CONT, q0 + wrap_pi(qc - q0), qc)
                custo = float(np.sum(np.abs(qa - q0))) + 0.01 * abs(roll)
                found.append((custo, qa, az, roll, el, d, cam_pos))
            print(f"{az:+5d}   {el:4.0f}  {d:.2f} |  {n_ik:2d}/{len(ROLLS)}    |  {n_ok:2d}/{len(ROLLS)}")

    if not found:
        print("\nNenhuma pose viavel. Se 'IK existe' for 0 em tudo, e alcance/orientacao; "
              "se for > 0 e 'sem colisao' for 0, e colisao com a cena (mesa, parede, caixa).")
        return

    found.sort(key=lambda f: f[0])
    custo, q, az, roll, el, d, cam_pos = found[0]
    print(f"\nMelhor: azim={az:+d} elev={el:.0f} dist={d:.2f} roll={roll:+d} | camera em {np.round(cam_pos, 3)}")
    if args.no_exec:
        return

    group.set_planning_time(5.0)
    group.set_joint_value_target(q.tolist())
    res = group.plan()
    ok, traj = (bool(res[0]), res[1]) if isinstance(res, tuple) else (bool(res.joint_trajectory.points), res)
    if not ok:
        print("Sem trajetoria ate essa pose (caminho bloqueado).")
        return
    group.execute(traj, wait=True)
    group.stop()

    rospy.sleep(1.5)
    T_bc = tf_to_mat(buf.lookup_transform(BASE, CAM, rospy.Time(0), rospy.Duration(3.0)))
    to_tgt = tgt - T_bc[:3, 3]
    to_tgt /= np.linalg.norm(to_tgt)
    erro = np.degrees(np.arccos(np.clip(np.dot(T_bc[:3, 2], to_tgt), -1.0, 1.0)))
    print("camera real:", np.round(T_bc[:3, 3], 3))
    print(f"erro de pontaria: {erro:.1f} graus  (deve ser < 3)")


if __name__ == "__main__":
    main()
