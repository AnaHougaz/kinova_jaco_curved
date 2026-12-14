import re

p = "core/gazebo_nbv_node.py"
src = open(p, encoding="utf-8").read()
assert "    def move_ee_topdown(" in src, "nao achei move_ee_topdown"
assert "import numpy as np" in src, "numpy nao importado"

NEW = '''    def move_ee_topdown(self, pos: Sequence[float], label: str = "EE TopDown") -> bool:
        if self.dry_run or self.move_group is None:
            rospy.loginfo(
                f"[Dry-Run] [{label}] Alvo EE em {self.base_frame}: "
                f"xyz=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})"
            )
            return True
        if self.ik_srv is None:
            rospy.logerr(f"[{label}] /compute_ik indisponivel; nao ha como resolver a pega.")
            return False

        from scipy.spatial.transform import Rotation as Rot

        curr_q = list(self.move_group.get_current_joint_values())
        yaws = (0.0, 45.0, -45.0, 90.0, -90.0, 135.0, -135.0, 180.0)
        tilts_deg = (0.0, 5.0, 10.0, 15.0, 20.0, 25.0)
        phi = float(np.arctan2(pos[1], pos[0]))
        tang = np.array([-np.sin(phi), np.cos(phi), 0.0])  # eixo tangencial na base

        best = None  # (cost, q_adj, tilt, sign, yaw)
        for tilt in tilts_deg:
            signs = (1.0,) if tilt == 0.0 else (1.0, -1.0)
            for sign in signs:
                for yaw in yaws:
                    q_top = top_down_quaternion_xyzw(yaw)
                    R = Rot.from_rotvec(np.radians(sign * tilt) * tang) * Rot.from_quat(q_top)
                    quat = R.as_quat()

                    pose_goal = PoseStamped()
                    pose_goal.header.frame_id = self.base_frame
                    pose_goal.header.stamp = rospy.Time.now()
                    pose_goal.pose.position.x = float(pos[0])
                    pose_goal.pose.position.y = float(pos[1])
                    pose_goal.pose.position.z = float(pos[2])
                    pose_goal.pose.orientation.x = float(quat[0])
                    pose_goal.pose.orientation.y = float(quat[1])
                    pose_goal.pose.orientation.z = float(quat[2])
                    pose_goal.pose.orientation.w = float(quat[3])

                    ik_joints = self._solve_ik_fast(pose_goal, seed_joints=curr_q)
                    if ik_joints is None:
                        continue
                    ok, _, cost, q_adj = self.evaluate_ik_anti_contortion(ik_joints, curr_q)
                    if ok and (best is None or cost < best[0]):
                        best = (cost, [float(v) for v in q_adj], tilt, sign, yaw)
            if best is not None:
                break  # menor inclinacao que funcionou; nao procura inclinacoes maiores

        if best is None:
            rospy.logerr(
                f"[{label}] Nenhuma orientacao com tilt <= 25 graus alcanca "
                f"xyz=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})"
            )
            return False

        rospy.loginfo(
            f"[{label}] tilt={best[2]:.0f} graus (lado {best[3]:+.0f}), "
            f"yaw={best[4]:+.0f} graus, custo={best[0]:.2f} -> "
            f"xyz=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})"
        )
        return self.move_joints_safe(best[1], label=label)
'''

start = src.index("    def move_ee_topdown(")
m = re.compile(r"\n    def ").search(src, start + 10)
end = m.start() + 1 if m else len(src)
src = src[:start] + NEW + "\n" + src[end:]
open(p, "w", encoding="utf-8").write(src)
print("move_ee_topdown substituido")
