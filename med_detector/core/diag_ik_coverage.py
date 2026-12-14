"""Diagnostico de cobertura do /compute_ik. So consulta servicos: NAO move o braco.

Teste A (ida e volta FK -> IK): sorteia configuracoes de juntas validas (dentro dos
limites do MoveIt), calcula a pose do efetuador por /compute_fk e pede o IK dessa
pose. Toda pose vinda de juntas validas TEM solucao; se o IK falha, o problema e do
plugin (ex.: IKFast que devolve angulos em [-pi, pi] e descarta j2/j3 > pi).

Teste B (pega): orientacoes aleatorias uniformes no ponto de pega, sem colisao, para
ver quais direcoes de aproximacao (z_ee) o IK aceita.

Uso: PYTHONPATH="$PYTHONPATH:.:core" python3 core/diag_ik_coverage.py [x y]
"""
import sys

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from moveit_commander import RobotCommander
from moveit_msgs.srv import GetPositionFK, GetPositionFKRequest, GetPositionIK, GetPositionIKRequest
from scipy.spatial.transform import Rotation as Rot

from gazebo_nbv_node import compensate_ik_pose

BASE, EE, GROUP = "j2n6s300_link_base", "j2n6s300_end_effector", "arm"
JOINTS = [f"j2n6s300_joint_{i}" for i in range(1, 7)]


def ik(srv, robot, pose, compensate=True, collisions=False):
    req = GetPositionIKRequest()
    req.ik_request.group_name = GROUP
    req.ik_request.robot_state = robot.get_current_state()
    req.ik_request.avoid_collisions = collisions
    ps = PoseStamped()
    ps.header.frame_id = BASE
    ps.pose = compensate_ik_pose(pose) if compensate else pose
    req.ik_request.pose_stamped = ps
    req.ik_request.timeout = rospy.Duration(0.05)
    resp = srv(req)
    if resp.error_code.val != 1:
        return None
    d = dict(zip(resp.solution.joint_state.name, resp.solution.joint_state.position))
    return [d[j] for j in JOINTS]


def main():
    args = rospy.myargv(argv=sys.argv)[1:]
    tx, ty = (float(args[0]), float(args[1])) if len(args) >= 2 else (-0.365, -0.240)
    rospy.init_node("diag_ik_coverage", anonymous=True)
    robot = RobotCommander()
    rospy.wait_for_service("/compute_ik", timeout=5.0)
    rospy.wait_for_service("/compute_fk", timeout=5.0)
    ik_srv = rospy.ServiceProxy("/compute_ik", GetPositionIK)
    fk_srv = rospy.ServiceProxy("/compute_fk", GetPositionFK)

    bounds = []
    print("Limites do MoveIt:")
    for j in JOINTS:
        jt = robot.get_joint(j)
        lo, hi = float(jt.min_bound()), float(jt.max_bound())
        bounds.append((lo, hi))
        print(f"  {j}: [{lo:+.3f}, {hi:+.3f}]")

    # ---------------- Teste A ----------------
    rng = np.random.default_rng(0)
    N = 300
    stats = {}  # (j2>pi, j3>pi) -> [ok_comp, ok_sem_comp, total]
    for _ in range(N):
        q = [float(rng.uniform(max(lo, -np.pi), min(hi, 2 * np.pi))) for lo, hi in bounds]
        req = GetPositionFKRequest()
        req.header.frame_id = BASE
        req.fk_link_names = [EE]
        req.robot_state = robot.get_current_state()
        names = list(req.robot_state.joint_state.name)
        pos = list(req.robot_state.joint_state.position)
        for j, v in zip(JOINTS, q):
            pos[names.index(j)] = v
        req.robot_state.joint_state.position = pos
        fk = fk_srv(req)
        if fk.error_code.val != 1 or not fk.pose_stamped:
            continue
        pose = fk.pose_stamped[0].pose
        key = (q[1] > np.pi, q[2] > np.pi)
        s = stats.setdefault(key, [0, 0, 0])
        s[0] += ik(ik_srv, robot, pose, compensate=True) is not None
        s[1] += ik(ik_srv, robot, pose, compensate=False) is not None
        s[2] += 1
        if rospy.is_shutdown():
            return

    print("\nTeste A: IK de poses vindas de juntas VALIDAS (o esperado e ~100%)")
    print("  j2>pi  j3>pi   total   ok(com compensate)   ok(sem compensate)")
    for key in sorted(stats):
        a, b, n = stats[key]
        print(f"  {str(key[0]):5}  {str(key[1]):5}  {n:5d}   {a:5d} ({100*a/n:5.1f}%)       {b:5d} ({100*b/n:5.1f}%)")

    # ---------------- Teste B ----------------
    print(f"\nTeste B: pega em ({tx:.3f}, {ty:.3f}) com 600 orientacoes aleatorias, sem colisao")
    R_all = Rot.random(600, random_state=1)
    for z in (0.045, 0.10, 0.20):
        tilts = []
        for R in R_all:
            qx, qy, qz, qw = R.as_quat()
            p = PoseStamped().pose
            p.position.x, p.position.y, p.position.z = tx, ty, z
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = qx, qy, qz, qw
            sol = ik(ik_srv, robot, p, compensate=True)
            if sol is not None:
                z_ee = R.apply([0.0, 0.0, 1.0])
                tilts.append(np.degrees(np.arccos(np.clip(-z_ee[2], -1, 1))))
            if rospy.is_shutdown():
                return
        if tilts:
            h, _ = np.histogram(tilts, bins=[0, 30, 60, 90, 120, 180])
            print(f"  z={z:.3f}: {len(tilts)}/600 com IK | tilt(graus) 0-30:{h[0]} 30-60:{h[1]} "
                  f"60-90:{h[2]} 90-120:{h[3]} 120-180:{h[4]}")
        else:
            print(f"  z={z:.3f}: 0/600 com IK")


if __name__ == "__main__":
    main()
