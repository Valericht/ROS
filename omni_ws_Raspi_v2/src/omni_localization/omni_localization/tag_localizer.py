"""R-R7: node tag_localizer. Deteksi apriltag_ros -> pose robot di `map` (/tag_pose).

apriltag_ros menerbitkan /detections (apriltag_msgs) dan TF kerangka tag (nama dari parameter tag.frames,
mis. `tag_<id>`). Node ini: filter (ambigu, jauh, miring) -> hitung pose robot -> /tag_pose dengan kovarians ~ d^2."""
import math
import os

import numpy as np
import rclpy
import yaml
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from . import tag_math as M


def _T_from_tf(tf) -> np.ndarray:
    t, q = tf.transform.translation, tf.transform.rotation
    return M.make_T(M.quat_to_R(q.x, q.y, q.z, q.w), [t.x, t.y, t.z])


class TagLocalizer(Node):
    def __init__(self):
        super().__init__('tag_localizer')
        d = self.declare_parameter
        self.tag_map_file = d('tag_map_file', '').value
        self.map_frame = d('map_frame', 'map').value
        self.base_frame = d('base_frame', 'base_link').value
        self.cam_frame = d('camera_optical_frame', 'camera_optical_frame').value
        self.tag_frame_fmt = d('tag_frame_format', 'tag_{id}').value
        self.tf_timeout = float(d('tf_timeout_s', 0.1).value)
        self.max_age = float(d('max_detection_age_s', 0.3).value)
        init = list(d('initial_pose', [float('nan')] * 3).value)   # [x, y, yaw_rad]; NaN = dari tag pertama
        self.max_gap_m = float(d('max_gap_m', 1.5).value)           # dipakai skrip cek penempatan
        self.fp = M.TagFilterParams(
            max_tag_range=float(d('max_tag_range', 2.5).value), min_tag_range=float(d('min_tag_range', 0.15).value),
            max_view_angle_deg=float(d('max_view_angle_deg', 60.0).value),
            min_decision_margin=float(d('min_decision_margin', 30.0).value),
            max_hamming=int(d('max_hamming', 0).value),
            max_pose_z_err=float(d('max_pose_z_err', 0.15).value), max_tilt_deg=float(d('max_tilt_deg', 15.0).value),
            sigma_xy0=float(d('sigma_xy0', 0.01).value), sigma_xy_k=float(d('sigma_xy_k', 0.01).value),
            sigma_yaw0=math.radians(float(d('sigma_yaw0_deg', 1.0).value)),
            sigma_yaw_k=math.radians(float(d('sigma_yaw_k_deg', 1.0).value)),
            oblique_gain=float(d('oblique_gain', 1.0).value))
        with open(self.tag_map_file) as f:
            tags = yaml.safe_load(f).get('tags', {})
        self.tag_T = {int(k): M.tag_pose_in_map(v) for k, v in tags.items()}
        self.get_logger().info(f'tag_map: {len(self.tag_T)} tag dari {os.path.basename(self.tag_map_file)}')

        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/tag_pose', 10)
        self.pub_set = self.create_publisher(PoseWithCovarianceStamped, '/set_pose', 1)   # inisialisasi EKF map
        self.create_subscription(AprilTagDetectionArray, '/detections', self._on_det, 10)
        self.rejects = {}
        self._T_base_cam = None
        self._init_pending = all(math.isfinite(v) for v in init)
        self._init_pose = init
        if self._init_pending:
            self.create_timer(1.0, self._publish_initial)

    def _publish_initial(self):
        """Pose awal dari parameter (bila diberikan). Dipublikasikan sekali ke EKF map."""
        if not self._init_pending:
            return
        x, y, yaw = self._init_pose
        m = PoseWithCovarianceStamped()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), self.map_frame
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.0] * 36
        for i, v in enumerate([0.05 ** 2, 0.05 ** 2, 1e6, 1e6, 1e6, math.radians(5) ** 2]):
            cov[i * 7] = v
        m.pose.covariance = cov
        self.pub_set.publish(m)
        self._init_pending = False
        self.get_logger().info(f'pose awal dari parameter: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg)')

    def _extrinsic(self):
        if self._T_base_cam is None:
            try:
                tf = self.buf.lookup_transform(self.base_frame, self.cam_frame, Time(), Duration(seconds=self.tf_timeout))
                self._T_base_cam = _T_from_tf(tf)
            except TransformException:
                return None
        return self._T_base_cam

    def _reject(self, reason):
        key = reason.split(' ')[0]
        self.rejects[key] = self.rejects.get(key, 0) + 1
        self.get_logger().debug(f'tag ditolak: {reason}', throttle_duration_sec=1.0)

    def _on_det(self, msg):
        T_base_cam = self._extrinsic()
        if T_base_cam is None:
            self.get_logger().warn('TF base_link->camera_optical_frame belum ada', throttle_duration_sec=2.0)
            return
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        if age > self.max_age:
            self._reject('usang')
            return
        best = None
        for det in msg.detections:
            tid = int(det.id)
            if tid not in self.tag_T:
                self._reject(f'id_tak_dikenal {tid}')
                continue
            try:
                tf = self.buf.lookup_transform(self.cam_frame, self.tag_frame_fmt.format(id=tid),
                                               Time.from_msg(msg.header.stamp), Duration(seconds=self.tf_timeout))
            except TransformException:
                self._reject('tf_tag')
                continue
            res = M.robot_pose_from_tag(_T_from_tf(tf), T_base_cam, self.tag_T[tid], self.fp,
                                        decision_margin=float(det.decision_margin), hamming=int(det.hamming))
            if not res.ok:
                self._reject(res.reason)
                continue
            if best is None or res.dist < best[0].dist:      # tag terdekat = paling akurat
                best = (res, tid)
        if best is None:
            return
        res, tid = best
        out = PoseWithCovarianceStamped()
        out.header.stamp, out.header.frame_id = msg.header.stamp, self.map_frame
        out.pose.pose.position.x, out.pose.pose.position.y = res.x, res.y
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(res.yaw / 2), math.cos(res.yaw / 2)
        out.pose.covariance = res.cov
        self.pub.publish(out)
        if self._init_pending is False and not getattr(self, '_first_logged', False):
            self._first_logged = True
            self.get_logger().info(f'tag pertama id={tid}: ({res.x:.2f},{res.y:.2f},{math.degrees(res.yaw):.0f} deg)')


def main(args=None):
    rclpy.init(args=args)
    n = TagLocalizer()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
