"""R-R6: tektifikasi citra memakai camera_info hasil kalibrasi. Satu citra terektifikasi dipakai apriltag_ros,
floor_seg, dan box_detector (distorsi nol, K baru)."""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .camera_model import load_camera_info_yaml


class ImageRectifier(Node):
    def __init__(self):
        super().__init__('image_rectifier')
        self.frame = self.declare_parameter('optical_frame', 'camera_optical_frame').value
        path = self.declare_parameter('camera_info_file', '').value
        self.intr, self.D = load_camera_info_yaml(path)
        size = (self.intr.width, self.intr.height)
        self.newK, _ = cv2.getOptimalNewCameraMatrix(self.intr.K, self.D, size, 0.0)
        self.m1, self.m2 = cv2.initUndistortRectifyMap(self.intr.K, self.D, None, self.newK, size, cv2.CV_16SC2)
        self.br = CvBridge()
        self.pub = self.create_publisher(Image, '/camera/image_rect', qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, '/camera/camera_info_rect', 1)
        self.create_subscription(Image, '/camera/image_raw', self._on_img, qos_profile_sensor_data)
        self.info = CameraInfo()
        self.info.width, self.info.height = size
        self.info.distortion_model = 'plumb_bob'
        self.info.d = [0.0] * 5
        self.info.k = [float(v) for v in self.newK.ravel()]
        self.info.r = [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]
        self.info.p = [float(self.newK[0, 0]), 0.0, float(self.newK[0, 2]), 0.0,
                       0.0, float(self.newK[1, 1]), float(self.newK[1, 2]), 0.0, 0.0, 0.0, 1.0, 0.0]
        self.warned = False

    def _on_img(self, msg: Image):
        img = self.br.imgmsg_to_cv2(msg, 'bgr8')
        if (img.shape[1], img.shape[0]) != (self.intr.width, self.intr.height):
            if not self.warned:
                self.get_logger().error(f'ukuran citra {img.shape[1]}x{img.shape[0]} != kalibrasi '
                                        f'{self.intr.width}x{self.intr.height}: kalibrasi ulang atau samakan resolusi kamera')
                self.warned = True
            return
        rect = cv2.remap(img, self.m1, self.m2, cv2.INTER_LINEAR)
        out = self.br.cv2_to_imgmsg(rect, 'bgr8')
        out.header.stamp, out.header.frame_id = msg.header.stamp, self.frame
        self.info.header = out.header
        self.pub.publish(out)
        self.pub_info.publish(self.info)


def main(args=None):
    rclpy.init(args=args)
    n = ImageRectifier()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
