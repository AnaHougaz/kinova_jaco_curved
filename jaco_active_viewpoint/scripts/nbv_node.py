#!/usr/bin/env python3
import json
import math
import os
import sys
import yaml
import numpy as np
import rospy
import rospkg
import tf2_ros
import moveit_commander
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, TransformStamped
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
import sensor_msgs.point_cloud2 as pc2
from tf.transformations import quaternion_from_matrix, quaternion_matrix, rotation_matrix

try:
    import PyKDL
    from kdl_parser_py.urdf import treeFromParam
    from urdf_parser_py.urdf import URDF
    HAS_KDL = True
except ImportError:
    HAS_KDL = False

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ocr_validator import OCRValidator

UNKNOWN, FREE, OCCUPIED = 0, 1, 2


class VoxelGridNBV:
    def __init__(self, center, box_size, margin, res):
        self.res = float(res)
        half = np.array(box_size, dtype=float) / 2.0 + float(margin)
        self.min_bound = np.array(center, dtype=float) - half
        self.max_bound = np.array(center, dtype=float) + half
        self.dims = np.ceil((self.max_bound - self.min_bound) / self.res).astype(int)
        self.grid = np.full(self.dims, UNKNOWN, dtype=np.uint8)

        ix, iy, iz = np.indices(self.dims)
        self.voxel_centers = np.stack([
            self.min_bound[0] + (ix + 0.5) * self.res,
            self.min_bound[1] + (iy + 0.5) * self.res,
            self.min_bound[2] + (iz + 0.5) * self.res,
        ], axis=-1).reshape(-1, 3)

    def _world_to_idx(self, pts):
        idx = np.floor((pts - self.min_bound) / self.res).astype(int)
        valid = np.all((idx >= 0) & (idx < self.dims), axis=1)
        return idx[valid]

    def update_from_points(self, cam_origin, pts_base):
        if pts_base.size == 0:
            return
        mask = np.all((pts_base >= self.min_bound) & (pts_base <= self.max_bound), axis=1)
        roi_pts = pts_base[mask]
        if roi_pts.size == 0:
            return

        if len(roi_pts) > 1500:
            step = max(1, len(roi_pts) // 1500)
            roi_pts = roi_pts[::step]

        occ_idx = self._world_to_idx(roi_pts)
        self.grid[occ_idx[:, 0], occ_idx[:, 1], occ_idx[:, 2]] = OCCUPIED

        t_vals = np.linspace(0.05, 0.92, 18)[:, None]
        for pt in roi_pts:
            ray_pts = cam_origin + t_vals * (pt - cam_origin)
            free_idx = self._world_to_idx(ray_pts)
            if len(free_idx) > 0:
                cur = self.grid[free_idx[:, 0], free_idx[:, 1], free_idx[:, 2]]
                upd = free_idx[cur == UNKNOWN]
                if len(upd) > 0:
                    self.grid[upd[:, 0], upd[:, 1], upd[:, 2]] = FREE

    def coverage_ratio(self):
        known = np.count_nonzero(self.grid != UNKNOWN)
        return float(known) / float(self.grid.size)

    def score_viewpoint(self, T_base_cam, K, width, height):
        R = T_base_cam[:3, :3]
        t = T_base_cam[:3, 3]
        pts_cam = (self.voxel_centers - t) @ R
        states = self.grid.reshape(-1)

        in_front = pts_cam[:, 2] > 0.15
        pts_cam = pts_cam[in_front]
        states = states[in_front]
        if len(pts_cam) == 0:
            return 0

        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        u = (fx * pts_cam[:, 0] / pts_cam[:, 2] + cx).astype(int)
        v = (fy * pts_cam[:, 1] / pts_cam[:, 2] + cy).astype(int)
        in_img = (u >= 0) & (u < width) & (v >= 0) & (v < height)

        u, v, z, states = u[in_img], v[in_img], pts_cam[in_img, 2], states[in_img]
        if len(u) == 0:
            return 0

        bu = (u * 32) // width
        bv = (v * 24) // height
        bins = bv * 32 + bu

        order = np.argsort(z)
        occluded_bins = set()
        visible_unknown = 0
        for i in order:
            b = int(bins[i])
            if b in occluded_bins:
                continue
            st = states[i]
            if st == OCCUPIED:
                occluded_bins.add(b)
            elif st == UNKNOWN:
                visible_unknown += 1
        return visible_unknown


def look_at_matrix(cam_pos, target_pos):
    z_axis = target_pos - cam_pos
    z_axis /= np.linalg.norm(z_axis)
    world_up = np.array([0.0, 0.0, 1.0])
    if abs(np.dot(z_axis, world_up)) > 0.98:
        world_up = np.array([1.0, 0.0, 0.0])
    x_axis = np.cross(z_axis, world_up)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)

    T = np.eye(4)
    T[:3, 0] = x_axis
    T[:3, 1] = y_axis
    T[:3, 2] = z_axis
    T[:3, 3] = cam_pos
    return T


class ActiveViewpointNode:
    def __init__(self):
        rospy.init_node("nbv_active_viewpoint")
        moveit_commander.roscpp_initialize(sys.argv)

        self.base_frame = rospy.get_param("~base_frame", "j2n6s300_link_base")
        self.ee_frame = rospy.get_param("~ee_frame", "j2n6s300_end_effector")
        self.cam_frame = rospy.get_param("~camera_frame", "camera_calibrada_optical")
        self.target = np.array(rospy.get_param("~target_center", [0.28, -0.15, 0.045]), dtype=float)
        self.box_size = rospy.get_param("~box_size", [0.06, 0.13, 0.09])

        self.voxel_grid = VoxelGridNBV(
            self.target,
            self.box_size,
            rospy.get_param("~roi_margin", 0.04),
            rospy.get_param("~voxel_resolution", 0.015),
        )
        self.ocr = OCRValidator(
            rospy.get_param("~ocr_target_tokens", ["MICOFENOLATO", "MOFETILA"]),
            rospy.get_param("~ocr_min_similarity", 0.72),
        )

        self.group = moveit_commander.MoveGroupCommander("arm")
        self.group.set_max_velocity_scaling_factor(rospy.get_param("~moveit_velocity_scale", 0.30))
        self.group.set_max_acceleration_scaling_factor(rospy.get_param("~moveit_accel_scale", 0.30))
        self.group.set_planning_time(5.0)
        self.group.set_goal_joint_tolerance(0.01)

        self.kdl_ik = None
        self.kdl_joints = []
        self.joint_limits = {}
        if HAS_KDL:
            ok, tree = treeFromParam("/robot_description")
            if ok:
                chain = tree.getChain(self.base_frame, self.ee_frame)
                self.kdl_ik = PyKDL.ChainIkSolverPos_LMA(chain)
                for i in range(chain.getNrOfSegments()):
                    j = chain.getSegment(i).getJoint()
                    if j.getType() != getattr(PyKDL.Joint, "None"):
                        self.kdl_joints.append(j.getName())
                urdf_model = URDF.from_parameter_server()
                for j in urdf_model.joints:
                    if j.name in self.kdl_joints and j.limit is not None and j.type != "continuous":
                        self.joint_limits[j.name] = (j.limit.lower, j.limit.upper)
                rospy.loginfo(f"PyKDL IK pronto para {len(self.kdl_joints)} juntas: {self.kdl_joints}")

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.static_broadcaster = None
        self.bridge = CvBridge()

        self.latest_rgb = None
        self.latest_rgb_seq = -1
        self.latest_cloud = None
        self.K = None
        self.img_w = 640
        self.img_h = 480

        rospy.Subscriber(rospy.get_param("~rgb_topic", "/camera/color/image_raw"), Image, self._rgb_cb, queue_size=1)
        rospy.Subscriber(rospy.get_param("~camera_info_topic", "/camera/color/camera_info"), CameraInfo, self._info_cb, queue_size=1)
        rospy.Subscriber(rospy.get_param("~cloud_topic", "/camera/depth/color/points"), PointCloud2, self._cloud_cb, queue_size=1)

    def _ensure_calibrated_camera_tf(self):
        try:
            self.tf_buffer.lookup_transform(self.ee_frame, self.cam_frame, rospy.Time(0), rospy.Duration(1.0))
            return
        except Exception:
            pass

        rospack = rospkg.RosPack()
        yaml_path = os.path.join(rospack.get_path("jaco_perception"), "config", "handeye.yaml")
        T = None
        if os.path.exists(yaml_path):
            with open(yaml_path, "r") as f:
                data = yaml.safe_load(f) or {}
            for key in ("T_ee_cam", "transformation_matrix", "transform", "matrix", "handeye_matrix"):
                if key in data:
                    arr = np.array(data[key], dtype=float)
                    if arr.size == 16:
                        T = arr.reshape(4, 4)
                        break
            if T is None and "translation" in data and ("rotation" in data or "quaternion" in data):
                t = data["translation"]
                q = data.get("quaternion", data.get("rotation"))
                if isinstance(t, dict):
                    t = [t["x"], t["y"], t["z"]]
                if isinstance(q, dict):
                    q = [q["x"], q["y"], q["z"], q["w"]]
                T = quaternion_matrix(q)
                T[:3, 3] = t

        if T is None:
            rospy.logwarn("handeye.yaml nao reconhecido; usando TF nominal 'camera_color_optical_frame'.")
            self.cam_frame = "camera_color_optical_frame"
            return

        q = quaternion_from_matrix(T)
        tf_msg = TransformStamped()
        tf_msg.header.stamp = rospy.Time.now()
        tf_msg.header.frame_id = self.ee_frame
        tf_msg.child_frame_id = self.cam_frame
        tf_msg.transform.translation.x = float(T[0, 3])
        tf_msg.transform.translation.y = float(T[1, 3])
        tf_msg.transform.translation.z = float(T[2, 3])
        tf_msg.transform.rotation.x = float(q[0])
        tf_msg.transform.rotation.y = float(q[1])
        tf_msg.transform.rotation.z = float(q[2])
        tf_msg.transform.rotation.w = float(q[3])

        self.static_broadcaster = tf2_ros.StaticTransformBroadcaster()
        self.static_broadcaster.sendTransform(tf_msg)
        rospy.sleep(0.3)
        rospy.loginfo(f"TF '{self.ee_frame} -> {self.cam_frame}' publicada a partir de {yaml_path}")

    def _rgb_cb(self, msg):
        self.latest_rgb = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        self.latest_rgb_seq = msg.header.seq

    def _info_cb(self, msg):
        if self.K is None:
            self.K = np.array(msg.K, dtype=float).reshape(3, 3)
            self.img_w, self.img_h = msg.width, msg.height

    def _cloud_cb(self, msg):
        self.latest_cloud = msg

    def _lookup_matrix(self, target_frame, source_frame):
        tf_msg = self.tf_buffer.lookup_transform(target_frame, source_frame, rospy.Time(0), rospy.Duration(2.0))
        t = tf_msg.transform.translation
        q = tf_msg.transform.rotation
        T = quaternion_matrix([q.x, q.y, q.z, q.w])
        T[:3, 3] = [t.x, t.y, t.z]
        return T

    def _wait_fresh_frame(self):
        ref_seq = self.latest_rgb_seq
        timeout = rospy.Time.now() + rospy.Duration(5.0)
        while not rospy.is_shutdown() and self.latest_rgb_seq < ref_seq + 2:
            if rospy.Time.now() > timeout:
                break
            rospy.sleep(0.05)

    def _generate_candidates(self):
        radii = rospy.get_param("~candidate_radii", [0.38, 0.45])
        azs = rospy.get_param("~azimuth_deg", [-135, -90, -45, -10, 25, 60, 100, 140])
        els = rospy.get_param("~elevation_deg", [30, 48])
        min_z = rospy.get_param("~min_z_clearance", 0.20)

        candidates = []
        for r in radii:
            for el_deg in els:
                el = math.radians(el_deg)
                for az_deg in azs:
                    az = math.radians(az_deg)
                    pos = self.target + np.array([
                        r * math.cos(el) * math.cos(az),
                        r * math.cos(el) * math.sin(az),
                        r * math.sin(el),
                    ])
                    # Evita altura baixa ou colisao com a coluna central do robo (x=0, y=0)
                    if pos[2] < min_z or math.hypot(pos[0], pos[1]) < 0.24:
                        continue
                    candidates.append({
                        "r": r, "az_deg": az_deg, "el_deg": el_deg,
                        "T_base_cam": look_at_matrix(pos, self.target),
                        "visited": False,
                    })
        return candidates

    def _solve_ik_for_camera(self, T_base_cam_des, T_cam_ee):
        if self.kdl_ik is None:
            return None

        active_names = self.group.get_active_joints()
        active_vals = self.group.get_current_joint_values()
        cur_map = dict(zip(active_names, active_vals))

        q_init = PyKDL.JntArray(len(self.kdl_joints))
        for i, name in enumerate(self.kdl_joints):
            q_init[i] = cur_map.get(name, 0.0)

        # Testa 4 rotacoes ao redor do eixo optico +Z da camera para maximizar solucoes validas
        for roll_deg in (0.0, 90.0, -90.0, 180.0):
            T_cam_rolled = T_base_cam_des @ rotation_matrix(math.radians(roll_deg), [0, 0, 1])
            T_base_ee = T_cam_rolled @ T_cam_ee

            rot = PyKDL.Rotation(
                T_base_ee[0, 0], T_base_ee[0, 1], T_base_ee[0, 2],
                T_base_ee[1, 0], T_base_ee[1, 1], T_base_ee[1, 2],
                T_base_ee[2, 0], T_base_ee[2, 1], T_base_ee[2, 2],
            )
            pos = PyKDL.Vector(T_base_ee[0, 3], T_base_ee[1, 3], T_base_ee[2, 3])
            frame = PyKDL.Frame(rot, pos)

            q_out = PyKDL.JntArray(len(self.kdl_joints))
            if self.kdl_ik.CartToJnt(q_init, frame, q_out) < 0:
                continue

            sol_map = {}
            valid = True
            for i, name in enumerate(self.kdl_joints):
                val = float(q_out[i])
                if name in self.joint_limits:
                    lo, hi = self.joint_limits[name]
                    if val < lo + 0.02 or val > hi - 0.02:
                        valid = False
                        break
                sol_map[name] = val
            if valid:
                return sol_map
        return None

    def _move_camera_to(self, T_base_cam_des, T_cam_ee):
        sol_map = self._solve_ik_for_camera(T_base_cam_des, T_cam_ee)
        if sol_map is not None:
            self.group.set_joint_value_target(sol_map)
            ok = self.group.go(wait=True)
            self.group.stop()
            self.group.clear_pose_targets()
            return ok

        # Fallback cartesiano com tolerancia moderada
        T_base_ee = T_base_cam_des @ T_cam_ee
        q = quaternion_from_matrix(T_base_ee)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = T_base_ee[:3, 3]
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
        self.group.set_goal_position_tolerance(0.015)
        self.group.set_goal_orientation_tolerance(0.08)
        self.group.set_pose_target(pose)
        ok = self.group.go(wait=True)
        self.group.stop()
        self.group.clear_pose_targets()
        return ok

    def _observe_and_evaluate(self, step_num, meta, history):
        rospy.sleep(0.4)
        self._wait_fresh_frame()

        T_obs = self._lookup_matrix(self.base_frame, self.cam_frame)
        if self.latest_cloud is not None:
            pts_list = list(pc2.read_points(self.latest_cloud, field_names=("x", "y", "z"), skip_nans=True))
            if len(pts_list) > 0:
                pts = np.asarray(pts_list, dtype=float).reshape(-1, 3)
                if self.latest_cloud.header.frame_id != self.base_frame:
                    T_cl = self._lookup_matrix(self.base_frame, self.latest_cloud.header.frame_id)
                    pts = (pts @ T_cl[:3, :3].T) + T_cl[:3, 3]
                self.voxel_grid.update_from_points(T_obs[:3, 3], pts)

        import cv2
        cv2.imwrite(f"/tmp/nbv_passo_{step_num}.png", self.latest_rgb)
        cov = self.voxel_grid.coverage_ratio()
        ocr_res = self.ocr.evaluate(self.latest_rgb)
        rospy.loginfo(f"[Passo {step_num}] Cobertura={cov*100:.1f}% | OCR={ocr_res['success']} ({ocr_res['token_scores']}) | Texto='{ocr_res['raw_text'][:50]}'")

        entry = {
            "step": step_num,
            "coverage_ratio": round(cov, 4),
            "ocr": ocr_res,
        }
        entry.update(meta)
        history.append(entry)
        return cov, ocr_res

    def run(self):
        rospy.loginfo("Aguardando CameraInfo, RGB e TF...")
        while not rospy.is_shutdown() and (self.K is None or self.latest_rgb is None):
            rospy.sleep(0.1)

        self._ensure_calibrated_camera_tf()
        T_ee_cam = self._lookup_matrix(self.ee_frame, self.cam_frame)
        T_cam_ee = np.linalg.inv(T_ee_cam)

        candidates = self._generate_candidates()
        rospy.loginfo(f"Candidatas validas geradas: {len(candidates)}")

        max_views = rospy.get_param("~max_views", 8)
        min_cov = rospy.get_param("~min_coverage_ratio", 0.85)
        penalty = rospy.get_param("~travel_penalty", 15.0)
        stop_ocr = rospy.get_param("~stop_on_ocr_success", True)
        history = []

        # Passo 0: avalia a vista inicial antes de mover o robo
        cov, ocr_res = self._observe_and_evaluate(0, {"az_deg": "init", "el_deg": "init", "info_gain": 0}, history)
        executed_steps = 0

        while not rospy.is_shutdown() and executed_steps < max_views:
            if (stop_ocr and ocr_res["success"]) or cov >= min_cov:
                rospy.loginfo("Criterio de parada atingido.")
                break

            T_cur = self._lookup_matrix(self.base_frame, self.cam_frame)
            cur_pos = T_cur[:3, 3]

            best_idx, best_score, best_gain = -1, -1e9, 0
            for idx, cand in enumerate(candidates):
                if cand["visited"]:
                    continue
                gain = self.voxel_grid.score_viewpoint(cand["T_base_cam"], self.K, self.img_w, self.img_h)
                dist = float(np.linalg.norm(cand["T_base_cam"][:3, 3] - cur_pos))
                score = gain - penalty * dist
                if score > best_score:
                    best_score, best_idx, best_gain = score, idx, gain

            if best_idx < 0:
                rospy.logwarn("Sem vistas candidatas restantes.")
                break

            cand = candidates[best_idx]
            cand["visited"] = True
            rospy.loginfo(f"[Tentando] az={cand['az_deg']} el={cand['el_deg']} r={cand['r']} (gain={best_gain})")

            if not self._move_camera_to(cand["T_base_cam"], T_cam_ee):
                rospy.logwarn("Pose inalcancavel ou em colisao; descartando candidata.")
                continue

            executed_steps += 1
            cov, ocr_res = self._observe_and_evaluate(
                executed_steps,
                {"az_deg": cand["az_deg"], "el_deg": cand["el_deg"], "info_gain": int(best_gain)},
                history,
            )

        out_path = rospy.get_param("~log_output_path")
        with open(out_path, "w") as f:
            json.dump(history, f, indent=2, ensure_ascii=False)
        rospy.loginfo(f"Relatorio NBV salvo em: {out_path}")


if __name__ == "__main__":
    try:
        ActiveViewpointNode().run()
    except rospy.ROSInterruptException:
        pass
