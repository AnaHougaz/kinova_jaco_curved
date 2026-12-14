"""Mapa de alcance do IK ao redor do alvo. So consulta /compute_ik: NAO move o braco.
Uso: PYTHONPATH="$PYTHONPATH:.:core" python3 core/diag_ik.py [x y z]
"""
import sys

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionIK, GetPositionIKRequest

from gazebo_nbv_node import compensate_ik_pose, look_at_pose_base, matrix_to_ros_pose, quat_to_matrix_4x4

BASE, CAM, EE = "j2n6s300_link_base", "camera_color_optical_frame", "j2n6s300_end_effector"


def tf_matrix(buf, parent, child):
    tf = buf.lookup_transform(parent, child, rospy.Time(0), rospy.Duration(10.0)).transform
    t, q = tf.translation, tf.rotation
    return quat_to_matrix_4x4(t.x, t.y, t.z, q.x, q.y, q.z, q.w)


def has_ik(srv, T_ee):
    req = GetPositionIKRequest()
    req.ik_request.group_name = "arm"
    req.ik_request.avoid_collisions = False  # so alcance geometrico
    pose = PoseStamped()
    pose.header.frame_id = BASE
    pose.pose = compensate_ik_pose(matrix_to_ros_pose(T_ee))
    req.ik_request.pose_stamped = pose
    req.ik_request.timeout = rospy.Duration(0.05)
    return srv(req).error_code.val == 1


def main():
    args = rospy.myargv(argv=sys.argv)[1:]
    tgt = np.array([float(v) for v in args[:3]] if len(args) >= 3 else [-0.414, -0.254, 0.016])
    rospy.init_node("diag_ik", anonymous=True)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf)
    rospy.wait_for_service("/compute_ik", timeout=5.0)
    srv = rospy.ServiceProxy("/compute_ik", GetPositionIK)

    T_cam_ee = np.linalg.inv(tf_matrix(buf, EE, CAM))
    T_now = tf_matrix(buf, BASE, CAM)
    print("Controle (pose atual da camera, deve ser True):", has_ik(srv, T_now @ T_cam_ee))
    print("Distancia atual ao alvo: %.3f m" % np.linalg.norm(T_now[:3, 3] - tgt))

    front = np.arctan2(-tgt[1], -tgt[0])
    elevs = (40, 48, 56, 65, 72)
    print("\nOrientacoes com IK (de 168 = 7 azimutes x 24 rolls)")
    print("dist  " + "".join("el=%-5d" % e for e in elevs))
    for dist in (0.33, 0.40, 0.44, 0.50, 0.55, 0.60):
        row = []
        for el in np.radians(elevs):
            n = 0
            for az in front + np.radians([0, 25, -25, 50, -50, 75, -75]):
                cam = tgt + dist * np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
                T_look = look_at_pose_base(cam.astype(np.float32), tgt.astype(np.float32))
                for roll in np.radians(np.arange(-180, 180, 15)):
                    Rz = np.eye(4)
                    Rz[:2, :2] = [[np.cos(roll), -np.sin(roll)], [np.sin(roll), np.cos(roll)]]
                    n += has_ik(srv, T_look @ Rz @ T_cam_ee)
                if rospy.is_shutdown():
                    return
            row.append("%-8d" % n)
        print("%.2f  %s" % (dist, "".join(row)), flush=True)


if __name__ == "__main__":
    main()