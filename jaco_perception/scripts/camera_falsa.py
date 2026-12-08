#!/usr/bin/env python3
"""Camera falsa: publica a imagem fixa de um tabuleiro 9x6 cantos internos."""
import numpy as np, cv2, rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo

W, H = 640, 480
LADO = 50                      # px por quadrado
NX, NY = 10, 7                 # quadrados (cantos internos 9x6)

def tabuleiro():
    img = np.full((H, W, 3), 255, np.uint8)
    x0 = (W - NX * LADO) // 2
    y0 = (H - NY * LADO) // 2
    for i in range(NY):
        for j in range(NX):
            if (i + j) % 2 == 0:
                cv2.rectangle(img, (x0 + j*LADO, y0 + i*LADO),
                              (x0 + (j+1)*LADO - 1, y0 + (i+1)*LADO - 1), (0, 0, 0), -1)
    return img

def main():
    rospy.init_node("camera_falsa")
    bridge = CvBridge()
    pub_i = rospy.Publisher("/camera/color/image_raw", Image, queue_size=1)
    pub_c = rospy.Publisher("/camera/color/camera_info", CameraInfo, queue_size=1)
    img = tabuleiro()
    info = CameraInfo()
    info.header.frame_id = "camera_link"
    info.width, info.height = W, H
    fx = fy = 600.0
    info.K = [fx, 0, W/2, 0, fy, H/2, 0, 0, 1]
    info.P = [fx, 0, W/2, 0, 0, fy, H/2, 0, 0, 0, 1, 0]
    info.R = [1, 0, 0, 0, 1, 0, 0, 0, 1]
    info.D = [0.0] * 5
    info.distortion_model = "plumb_bob"
    r = rospy.Rate(10)
    while not rospy.is_shutdown():
        msg = bridge.cv2_to_imgmsg(img, "bgr8")
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "camera_link"
        info.header.stamp = msg.header.stamp
        pub_i.publish(msg); pub_c.publish(info)
        r.sleep()

if __name__ == "__main__":
    main()
