#!/usr/bin/env python3
"""
Roda em paralelo ao gazebo_nbv_node.py. A cada ~2 s:
- calcula onde a caixa_micofenolato cai na imagem da camera (pixel, distancia)
- calcula quantos graus a imagem precisa girar para o "cima" do mundo ficar em pe
- salva o quadro em /tmp/diag/fNNN.png com um circulo na posicao prevista da caixa
Uso:  python3 diag_camera.py        (Ctrl-C para parar)
"""
import os
import sys

import cv2
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Pose
from gazebo_msgs.msg import ModelStates
from sensor_msgs.msg import CameraInfo, Image

sys.path.insert(0, "/root/catkin_ws/src/my_workspace/jaco_sim/scripts")
from sync_gazebo_lab import pose_to_mat  # noqa: E402

BASE = "j2n6s300_link_base"
CAM = "camera_color_optical_frame"
RGB = "/camera/color/image_raw"
INFO = "/camera/color/camera_info"
OBJ = "caixa_micofenolato"
OUT = "/tmp/diag"


def tf_to_mat(tr):
    p = Pose()
    t = tr.transform.translation
    p.position.x, p.position.y, p.position.z = t.x, t.y, t.z
    p.orientation = tr.transform.rotation
    return pose_to_mat(p)


def main():
    rospy.init_node("diag_camera", anonymous=True)
    os.makedirs(OUT, exist_ok=True)
    buf = tf2_ros.Buffer()
    lst = tf2_ros.TransformListener(buf)  # guardado para nao ser descartado
    rospy.sleep(1.0)

    info = rospy.wait_for_message(INFO, CameraInfo, timeout=10)
    fx, fy, cx, cy = info.K[0], info.K[4], info.K[2], info.K[5]
    print(f"Intrinsecos: fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f} ({info.width}x{info.height})")

    # transformacao root/world -> base (igual ao check_lab)
    T_rb = np.eye(4)
    for parent in ("root", "world"):
        try:
            T_rb = tf_to_mat(buf.lookup_transform(parent, BASE, rospy.Time(0), rospy.Duration(2.0)))
            break
        except Exception:
            pass

    i = 0
    rate = rospy.Rate(0.5)
    while not rospy.is_shutdown():
        i += 1
        try:
            ms = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=5)
            poses = dict(zip(ms.name, ms.pose))
            T_base_world = np.linalg.inv(pose_to_mat(poses["jaco"]).dot(T_rb))
            box_b = T_base_world.dot(pose_to_mat(poses[OBJ]))[:3, 3]

            T_cb = tf_to_mat(buf.lookup_transform(CAM, BASE, rospy.Time(0), rospy.Duration(1.0)))
            p_cam = T_cb.dot(np.append(box_b, 1.0))[:3]
            cam_in_base = np.linalg.inv(T_cb)[:3, 3]

            msg = rospy.wait_for_message(RGB, Image, timeout=5)
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
            if msg.encoding == "rgb8":
                img = img[:, :, ::-1]
            img = np.ascontiguousarray(img)
        except Exception as e:
            print(f"[{i:03d}] erro: {e}")
            rate.sleep()
            continue

        z = p_cam[2]
        if z > 0.05:
            u, v = fx * p_cam[0] / z + cx, fy * p_cam[1] / z + cy
            dentro = 0 <= u < msg.width and 0 <= v < msg.height
            pix = f"pixel=({u:5.0f},{v:5.0f}) {'DENTRO' if dentro else 'FORA  '}"
            if dentro:
                cv2.circle(img, (int(u), int(v)), 30, (0, 0, 255), 3)
        else:
            pix = "caixa ATRAS da camera"

        # giro da imagem para o "cima" do mundo (z da base) apontar para cima na imagem
        u_c = T_cb[:3, :3].dot(np.array([0.0, 0.0, 1.0]))
        if np.hypot(u_c[0], u_c[1]) < 0.2:
            giro = "visao quase de topo (giro indefinido)"
        else:
            giro = f"giro necessario = {np.degrees(np.arctan2(u_c[0], -u_c[1])):+6.0f} graus"

        print(f"[{i:03d}] cam_na_base=({cam_in_base[0]:+.2f},{cam_in_base[1]:+.2f},{cam_in_base[2]:+.2f}) "
              f"| caixa dist={np.linalg.norm(p_cam):.2f} m {pix} | {giro}")
        cv2.imwrite(f"{OUT}/f{i:03d}.png", img)
        rate.sleep()


if __name__ == "__main__":
    main()
