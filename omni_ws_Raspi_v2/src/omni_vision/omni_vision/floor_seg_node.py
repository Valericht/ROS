"""R-R9: node floor_seg. /camera/image_rect -> /vision/scan (LaserScan, >= 10 Hz, 0,3..2,0 m) dan /vision/obstacles (v2: titik obstacle base_link)."""
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener
from omni_interfaces.msg import BoxTrackArray, VisionObstacle, VisionObstacleArray

from .camera_model import Intrinsics, T_from_tf_parts, ground_to_pixel
from .floor_seg_core import FloorModel, FloorSegParams, ObstacleParams, build_scan, floor_mask, scan_to_obstacles


class FloorSeg(Node):
    def __init__(self):
        super().__init__('floor_seg')
        d = self.declare_parameter
        self.base_frame = d('base_frame', 'base_link').value
        self.cam_frame = d('camera_optical_frame', 'camera_optical_frame').value
        self.proc_width = int(d('proc_width', 320).value)
        self.max_rate = float(d('max_rate_hz', 15.0).value)
        self.publish_debug = bool(d('publish_debug', False).value)
        self.p = FloorSegParams(
            roi_rows=tuple(d('roi_rows', [0.80, 0.97]).value), roi_cols=tuple(d('roi_cols', [0.30, 0.70]).value),
            alpha=float(d('alpha', 0.05).value), max_roi_std=float(d('max_roi_std', 14.0).value),
            max_roi_shift=float(d('max_roi_shift', 4.0).value), reseed_after=int(d('reseed_after', 90).value),
            chroma_k=float(d('chroma_k', 3.2).value), min_chroma_std=float(d('min_chroma_std', 3.0).value),
            dark_tol=float(d('dark_tol', 90.0).value), bright_tol=float(d('bright_tol', 55.0).value),
            morph_kernel=int(d('morph_kernel', 5).value), col_step=int(d('col_step', 4).value),
            min_obstacle_run=int(d('min_obstacle_run', 6).value), range_min=float(d('range_min', 0.3).value),
            range_max=float(d('range_max', 2.0).value), angle_min=float(d('angle_min', -0.8).value),
            angle_max=float(d('angle_max', 0.8).value), angle_inc=float(d('angle_inc', 0.0175).value),
            unseen_is_obstacle=bool(d('unseen_is_obstacle', True).value),
            horizon_margin_px=int(d('horizon_margin_px', 3).value))
        self.op = ObstacleParams(max_range_m=float(d('obs_max_range_m', 0.8).value), gap_m=float(d('obs_gap_m', 0.12).value),
                                 min_bins=int(d('obs_min_bins', 2).value), min_radius_m=float(d('obs_min_radius_m', 0.04).value),
                                 max_points=int(d('obs_max_points', 8).value))
        self.box_half_w = float(d('box_half_width_m', 0.08).value)
        self.model = FloorModel(self.p)
        self.br = CvBridge()
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.T = None
        self.intr = None
        self.mask_boxes = False
        self.last_tracks = None
        self.last_t = 0.0
        self.pub = self.create_publisher(LaserScan, '/vision/scan', 5)
        self.pub_obs = self.create_publisher(VisionObstacleArray, '/vision/obstacles', 5)
        self.pub_dbg = self.create_publisher(Image, '/vision/floor_mask', 1) if self.publish_debug else None
        self.create_subscription(CameraInfo, '/camera/camera_info_rect', self._on_info, 1)
        self.create_subscription(Image, '/camera/image_rect', self._on_img, qos_profile_sensor_data)
        self.create_subscription(BoxTrackArray, '/box/tracks', self._on_tracks, 5)
        self.create_service(SetBool, '~/mask_boxes', self._srv_mask)
        self.fps_n, self.fps_t = 0, time.monotonic()

    def _srv_mask(self, req, res):
        self.mask_boxes = bool(req.data)
        res.success, res.message = True, f'mask_boxes={self.mask_boxes}'
        return res

    def _on_tracks(self, m):
        self.last_tracks = (time.monotonic(), m)

    def _on_info(self, m: CameraInfo):
        if self.intr is None:
            self.intr = Intrinsics.from_K(m.k, m.width, m.height)

    def _extrinsics(self):
        if self.T is None:
            try:
                tf = self.buf.lookup_transform(self.base_frame, self.cam_frame, Time(), Duration(seconds=0.1))
            except TransformException:
                return None
            t, q = tf.transform.translation, tf.transform.rotation
            self.T = T_from_tf_parts([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
        return self.T

    def _on_img(self, msg: Image):
        now = time.monotonic()
        if now - self.last_t < 1.0 / self.max_rate:
            return
        T = self._extrinsics()
        if self.intr is None or T is None:
            self.get_logger().warn('menunggu camera_info_rect dan TF kamera', throttle_duration_sec=2.0)
            return
        self.last_t = now
        img = self.br.imgmsg_to_cv2(msg, 'bgr8')
        s = self.proc_width / img.shape[1]
        small = cv2.resize(img, (self.proc_width, int(round(img.shape[0] * s))), interpolation=cv2.INTER_AREA)
        intr = self.intr.scaled(s)
        ignore = None
        if self.mask_boxes and self.last_tracks and now - self.last_tracks[0] < 0.5:
            ignore = []                                   # kolom kotak target (dari /box/tracks) tidak dihitung halangan
            for tr in self.last_tracks[1].tracks:
                pos = tr.pose_base.position
                a = ground_to_pixel(pos.x, pos.y + self.box_half_w, intr, T)
                b = ground_to_pixel(pos.x, pos.y - self.box_half_w, intr, T)
                if a is not None and b is not None:
                    ignore.append((int(min(a[0], b[0]) - 8), int(max(a[0], b[0]) + 8)))
        mask = floor_mask(small, self.model, self.p)
        ranges = build_scan(mask, intr, T, self.p, ignore)
        sc = LaserScan()
        sc.header.stamp, sc.header.frame_id = msg.header.stamp, self.base_frame
        sc.angle_min, sc.angle_max, sc.angle_increment = self.p.angle_min, self.p.angle_max, self.p.angle_inc
        sc.range_min, sc.range_max = self.p.range_min, self.p.range_max
        sc.ranges = [float(r) for r in ranges]
        self.pub.publish(sc)
        oa = VisionObstacleArray()
        oa.header.stamp, oa.header.frame_id = msg.header.stamp, self.base_frame
        for (ox, oy, orad, oconf) in scan_to_obstacles(ranges, self.p, self.op):
            o = VisionObstacle()
            o.x, o.y, o.radius, o.confidence = float(ox), float(oy), float(orad), float(oconf)
            oa.obstacles.append(o)
        self.pub_obs.publish(oa)
        if self.pub_dbg is not None:
            self.pub_dbg.publish(self.br.cv2_to_imgmsg((mask * 255).astype(np.uint8), 'mono8'))
        self.fps_n += 1
        if now - self.fps_t > 10.0:
            self.get_logger().info(f'floor_seg {self.fps_n / (now - self.fps_t):.1f} Hz, model_seeded={self.model.seeded}')
            self.fps_n, self.fps_t = 0, now


def main(args=None):
    rclpy.init(args=args)
    n = FloorSeg()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
