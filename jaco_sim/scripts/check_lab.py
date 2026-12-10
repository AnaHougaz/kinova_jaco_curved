#!/usr/bin/env python3
import sys, numpy as np, rospy, tf2_ros
sys.path.insert(0, "/root/catkin_ws/src/my_workspace/jaco_sim/scripts")
from sync_gazebo_lab import pose_to_mat
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Pose

rospy.init_node("check_lab", anonymous=True)
ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=10)
poses = dict(zip(ms.name, ms.pose))
buf = tf2_ros.Buffer(); lst = tf2_ros.TransformListener(buf); rospy.sleep(0.5)
T_rb = np.eye(4)
for parent in ("root", "world"):
    try:
        tr = buf.lookup_transform(parent, "j2n6s300_link_base", rospy.Time(0), rospy.Duration(2))
        p = Pose(); t = tr.transform.translation
        p.position.x, p.position.y, p.position.z = t.x, t.y, t.z
        p.orientation = tr.transform.rotation
        T_rb = pose_to_mat(p); break
    except Exception:
        pass
T_bw = np.linalg.inv(pose_to_mat(poses["jaco"]).dot(T_rb))
for n in ("impressora_3d", "caixa_micofenolato", "pc_frente", "mesa_robo"):
    v = T_bw.dot(pose_to_mat(poses[n]))[:3, 3]
    print(f"{n:20s} x={v[0]:+.3f} y={v[1]:+.3f} z={v[2]:+.3f}")
