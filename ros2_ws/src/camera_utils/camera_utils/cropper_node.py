#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import numpy as np

class ForceCropper(Node):
    def __init__(self):
        super().__init__('force_cropper')
        # 订阅原始话题 (640x480)
        self.sub_img = self.create_subscription(Image, '/camera/color/image_raw', self.img_cb, 10)
        self.sub_info = self.create_subscription(CameraInfo, '/camera/color/camera_info', self.info_cb, 10)
        
        # 发布裁切后的“完美”话题 (640x400)
        self.pub_img = self.create_publisher(Image, '/camera/color/image_cropped', 10)
        self.pub_info = self.create_publisher(CameraInfo, '/camera/color/camera_info_cropped', 10)
        
        self.br = CvBridge()
        self.current_info = None
        self.get_logger().info("Force Cropper Started: 暴力裁切 640x480 -> 640x400")

    def info_cb(self, msg):
        # === 核心黑魔法：直接修改相机参数 ===
        msg.height = 400  # 强行改为 400
        # 修改内参矩阵 K (第6个元素是 cy)
        k = list(msg.k)
        k[5] -= 40.0      # 光心下移 40 像素
        msg.k = tuple(k)
        # 修改投影矩阵 P (第7个元素是 cy)
        p = list(msg.p)
        p[6] -= 40.0
        msg.p = tuple(p)
        # 清空 ROI，防止干扰
        msg.roi.do_rectify = False
        msg.roi.height = 0
        msg.roi.width = 0
        
        self.current_info = msg

    def img_cb(self, msg):
        if self.current_info is None: return
        
        # 1. 转成 OpenCV 图片
        cv_img = self.br.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        
        # 2. 暴力裁切：取中间 400 行 (从第40行到第440行)
        # 数组切片操作：[y_start:y_end, x_start:x_end]
        cropped_img = cv_img[40:440, :] 
        
        # 3. 转回 ROS 消息并发布
        out_msg = self.br.cv2_to_imgmsg(cropped_img, encoding='bgr8')
        out_msg.header = msg.header
        out_msg.header.frame_id = "camera_color_optical_frame"
        
        # 4. 发布匹配的 CameraInfo
        self.current_info.header = out_msg.header
        self.pub_img.publish(out_msg)
        self.pub_info.publish(self.current_info)

def main(args=None):
    rclpy.init(args=args)
    node = ForceCropper()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()