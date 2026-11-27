"""R-R11: node box_detector. Deteksi Earth/Sky + pose solvePnP -> /box/detections, /box/poses, /box/tracks."""
import math
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from omni_interfaces.msg import BoxTrack, BoxTrackArray

from . import box_core as B
from .camera_model import T_from_tf_parts


def _quat_yaw(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class BoxDetector(Node):
    def __init__(self):
        super().__init__('box_detector')
        d = self.declare_parameter
        self.base_frame = d('base_frame', 'base_link').value
        self.map_frame = d('map_frame', 'map').value
        self.cam_frame = d('camera_optical_frame', 'camera_optical_frame').value
        backend = d('backend', 'onnx').value
        model = d('model_path', '').value
        param = d('ncnn_param', '').value
        size = int(d('input_size', 320).value)
        conf = float(d('conf_threshold', 0.5).value)
        # ukuran muka kotak: [lebar, tinggi, dalam] cm. TODO(lapangan): ukuran fisik kotak Earth dan Sky (PRD §11)
        sz = list(d('box_size_cm', [10.0, 10.0, 10.0]).value)
        self.face_w, self.face_h = sz[0] / 100.0, sz[1] / 100.0
        self.max_fps = float(d('max_fps', 15.0).value)
        self.loc_tag_age = float(d('loc_good_tag_age_s', 5.0).value)
        self.min_dist_m = float(d('min_valid_dist_m', 0.1).value)
        self.max_dist_m = float(d('max_valid_dist_m', 1.5).value)
        self.tracker = B.Tracker(int(d('stable_frames', 3).value), int(d('max_missed', 5).value),
                                 float(d('iou_threshold', 0.3).value), conf)
        if backend == 'ncnn':
            self.det = B.NcnnDetector(param, model, size, conf, float(d('nms_iou', 0.5).value))
        else:
            self.det = B.OnnxDetector(model, size, conf, float(d('nms_iou', 0.5).value))
        self.br = CvBridge()
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.K = None
        self.T_bo = None
        self.last_t = 0.0
        self.last_tag = -1e9
        self.pub_det = self.create_publisher(Detection2DArray, '/box/detections', 5)
        self.pub_pose = self.create_publisher(PoseStamped, '/box/poses', 5)
        self.pub_tracks = self.create_publisher(BoxTrackArray, '/box/tracks', 5)
        self.create_subscription(CameraInfo, '/camera/camera_info_rect', self._on_info, 1)
        self.create_subscription(Image, '/camera/image_rect', self._on_img, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/tag_pose', lambda m: setattr(self, 'last_tag', time.monotonic()), 5)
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
        """(x, y, yaw) robot di map bila lokalisasi baik, selain itu None."""
        if time.monotonic() - self.last_tag > self.loc_tag_age:
            return None
        try:
            tf = self.buf.lookup_transform(self.map_frame, self.base_frame, Time(), Duration(seconds=0.05))
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.x, t.y, yaw

    def _on_img(self, msg: Image):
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

        da = Detection2DArray()
        da.header = msg.header
        for tr, dd in pairs:
            if tr.hits >= 1:
                q, refined = B.refine_quad(img, dd)
                pose = B.estimate_pose(q, self.face_w, self.face_h, self.K, T)
                if pose is not None and self.min_dist_m <= pose.dist <= self.max_dist_m:
                    tr.poses.append(pose)
            det = Detection2D()
            det.header = msg.header
            det.id = str(tr.id)
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id = B.CLASS_NAMES[dd.cls]
            h.hypothesis.score = float(dd.conf)
            det.results.append(h)
            det.bbox.center.position.x, det.bbox.center.position.y = (dd.x1 + dd.x2) / 2, (dd.y1 + dd.y2) / 2
            det.bbox.size_x, det.bbox.size_y = float(dd.w), float(dd.h)
            da.detections.append(det)
        self.pub_det.publish(da)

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
            bt.track_id, bt.class_name, bt.confidence, bt.stable_frames = tr.id, B.CLASS_NAMES[tr.cls], float(tr.conf), int(tr.hits)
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
            self.get_logger().info(f'box_detector {self.fps_n / (now - self.fps_t):.1f} fps, inferensi {self.infer_ms:.0f} ms')
            self.fps_n, self.fps_t = 0, now


def main(args=None):
    rclpy.init(args=args)
    n = BoxDetector()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
