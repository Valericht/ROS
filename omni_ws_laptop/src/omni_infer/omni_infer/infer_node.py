"""R-R11/DESIGN §6.4: node inferensi kotak Earth/Sky di laptop.

Sub: /camera/image_rect + /camera/camera_info_rect (dari Pi), TF base_link <- camera_optical_frame.
Pub: /box/tracks (BoxTrackArray, frame base_link) + /box/poses (PoseStamped kotak terdekat untuk RViz).
Logika deteksi/pose/pelacak dipakai ulang dari omni_vision/box_core.py (disalin lokal). Tanpa ROS di inti.
Model ONNX dibaca lewat cv2.dnn (backend yang sudah teruji di box_core); onnxruntime opsional di masa depan.
"""
import math
import os
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from omni_interfaces.msg import BoxTrack, BoxTrackArray

from . import box_core as B
from .camera_model import T_from_tf_parts


def _quat_yaw(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class InferNode(Node):
    def __init__(self):
        super().__init__('omni_infer')
        d = self.declare_parameter
        self.base_frame = d('base_frame', 'base_link').value
        self.map_frame = d('map_frame', 'map').value
        self.cam_frame = d('camera_optical_frame', 'camera_optical_frame').value
        self.image_topic = d('image_topic', '/camera/image_rect').value
        self.info_topic = d('info_topic', '/camera/camera_info_rect').value
        model = d('model_path', '').value
        size = int(d('input_size', 320).value)
        conf = float(d('conf_threshold', 0.5).value)
        # ukuran muka kotak: [lebar, tinggi, dalam] cm. TODO(lapangan): ukuran fisik kotak Earth/Sky.
        sz = list(d('box_size_cm', [10.0, 10.0, 10.0]).value)
        self.face_w, self.face_h = sz[0] / 100.0, sz[1] / 100.0
        self.max_fps = float(d('max_fps', 15.0).value)
        self.min_dist_m = float(d('min_valid_dist_m', 0.1).value)
        self.max_dist_m = float(d('max_valid_dist_m', 1.5).value)
        self.tracker = B.Tracker(int(d('stable_frames', 3).value), int(d('max_missed', 5).value),
                                 float(d('iou_threshold', 0.3).value), conf)

        self.det = None
        if not model:
            self.get_logger().error('model_path kosong: set di infer.yaml (models/boxes_320.onnx)')
        elif not os.path.exists(model):
            self.get_logger().error(f'model ONNX tidak ditemukan: {model} (unduh/dokumentasikan di models/)')
        else:
            self.det = B.OnnxDetector(model, size, conf, float(d('nms_iou', 0.5).value))
            self.get_logger().info(f'model termuat: {model} (input {size})')

        self.br = CvBridge()
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.K = None
        self.T_bo = None
        self.last_t = 0.0
        self.pub_tracks = self.create_publisher(BoxTrackArray, '/box/tracks', 5)
        self.pub_pose = self.create_publisher(PoseStamped, '/box/poses', 5)
        self.create_subscription(CameraInfo, self.info_topic, self._on_info, 1)
        self.create_subscription(Image, self.image_topic, self._on_img, qos_profile_sensor_data)
        self.fps_n, self.fps_t, self.infer_ms = 0, time.monotonic(), 0.0

    def _on_info(self, m: CameraInfo):
        if self.K is None:
            self.K = np.array(m.k, dtype=np.float64).reshape(3, 3)

    def _extrinsics(self):
        if self.T_bo is None:
            try:
                tf = self.buf.lookup_transform(self.base_frame, self.cam_frame, Time(), Duration(seconds=0.1))
            except TransformException:
                return None
            t, q = tf.transform.translation, tf.transform.rotation
            self.T_bo = T_from_tf_parts([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
        return self.T_bo

    def _map_from_base(self, stamp):
        """(x, y, yaw) robot di map bila TF map<-base tersedia, selain itu None."""
        try:
            tf = self.buf.lookup_transform(self.map_frame, self.base_frame, stamp, Duration(seconds=0.05))
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.x, t.y, yaw

    def _on_img(self, msg: Image):
        if self.det is None:
            return
        now = time.monotonic()
        if now - self.last_t < 1.0 / self.max_fps:
            return
        T = self._extrinsics()
        if self.K is None or T is None:
            self.get_logger().warn('menunggu camera_info_rect dan TF kamera', throttle_duration_sec=2.0)
            return
        self.last_t = now
        img = self.br.imgmsg_to_cv2(msg, 'bgr8')
        t0 = time.monotonic()
        dets = self.det.detect(img)
        self.infer_ms = 0.9 * self.infer_ms + 0.1 * (time.monotonic() - t0) * 1e3
        pairs = self.tracker.update(dets)

        for tr, dd in pairs:
            if tr.hits >= 1:
                q, _ = B.refine_quad(img, dd)
                pose = B.estimate_pose(q, self.face_w, self.face_h, self.K, T)
                if pose is not None and self.min_dist_m <= pose.dist <= self.max_dist_m:
                    tr.poses.append(pose)

        robot_map = self._map_from_base(msg.header.stamp)
        arr = BoxTrackArray()
        arr.header.stamp, arr.header.frame_id = msg.header.stamp, self.base_frame
        nearest = None
        for tr in self.tracker.stable():
            sp = tr.smoothed_pose()
            if sp is None:
                continue
            bt = BoxTrack()
            bt.header = arr.header
            bt.track_id, bt.class_name = tr.id, B.CLASS_NAMES[tr.cls]
            bt.confidence, bt.stable_frames = float(tr.conf), int(tr.hits)
            bt.pose_base.position.x, bt.pose_base.position.y, bt.pose_base.position.z = sp.x, sp.y, sp.z
            bt.pose_base.orientation.z, bt.pose_base.orientation.w = _quat_yaw(sp.yaw)
            if robot_map is not None:
                rx, ry, ryaw = robot_map
                c, s = math.cos(ryaw), math.sin(ryaw)
                bt.pose_map.position.x = rx + c * sp.x - s * sp.y
                bt.pose_map.position.y = ry + s * sp.x + c * sp.y
                bt.pose_map.position.z = sp.z
                bt.pose_map.orientation.z, bt.pose_map.orientation.w = _quat_yaw(ryaw + sp.yaw)
                bt.map_valid = True
            arr.tracks.append(bt)
            if nearest is None or sp.dist < nearest[0]:
                nearest = (sp.dist, bt)
        self.pub_tracks.publish(arr)
        if nearest is not None:
            ps = PoseStamped()
            ps.header = arr.header
            ps.pose = nearest[1].pose_base
            self.pub_pose.publish(ps)

        self.fps_n += 1
        if now - self.fps_t > 10.0:
            self.get_logger().info(f'omni_infer {self.fps_n / (now - self.fps_t):.1f} fps, '
                                   f'inferensi {self.infer_ms:.0f} ms, track stabil {len(arr.tracks)}')
            self.fps_n, self.fps_t = 0, now


def main(args=None):
    rclpy.init(args=args)
    n = InferNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
