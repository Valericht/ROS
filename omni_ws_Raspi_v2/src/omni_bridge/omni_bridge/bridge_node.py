"""R-R3: node jembatan serial <-> ROS 2 (DESIGN.md D5, §6). Satu tanggung jawab: protokol ESP32.

Konversi frame/satuan hanya lewat omni_bridge.protocol (AGENTS.md §7)."""
import json
import threading
import time

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Empty
from std_srvs.srv import SetBool, Trigger

from omni_interfaces.msg import Status, VisionObstacleArray
from omni_interfaces.srv import StartRoute

from . import protocol as P
from .serial_link import SerialLink

RANGE_NAMES = ('front', 'left', 'right')


def _stamp(ns: int) -> TimeMsg:
    t = TimeMsg()
    t.sec = int(ns // 1_000_000_000)
    t.nanosec = int(ns % 1_000_000_000)
    return t


class OmniBridge(Node):
    def __init__(self):
        super().__init__('omni_bridge')
        d = self.declare_parameter
        self.port = d('port', '/dev/omni_esp').value
        self.baud = int(d('baud', 460800).value)
        self.pv_expected = int(d('pv_expected', P.PROTOCOL_VERSION).value)
        self.yaw_sign = int(d('yaw_sign', 1).value)
        self.odom_frame = d('odom_frame', 'odom').value
        self.base_frame = d('base_frame', 'base_link').value
        self.us_frames = list(d('us_frames', ['us_front', 'us_left', 'us_right']).value)
        lim = P.VelLimits(float(d('max_vx', 0.4).value), float(d('max_vy', 0.4).value),
                          float(d('max_lin', 0.4).value), float(d('max_w', 1.5).value))
        self.gate = P.CmdVelGate(lim, float(d('cmd_timeout_s', 0.3).value), self.yaw_sign)
        self.vel_rate = max(20.0, float(d('vel_rate_hz', 25.0).value))   # minimal 20 Hz (R-R3)
        self.hb_rate = float(d('hb_rate_hz', 10.0).value)
        self.status_timeout_s = float(d('status_timeout_s', 0.5).value)
        self.obs_rate = max(1.0, float(d('obs_rate_hz', 10.0).value))
        self.obs_buf = P.ObsBuffer(float(d('obs_timeout_s', 0.5).value))
        self.range_min = float(d('range_min_m', 0.02).value)
        self.range_max = float(d('range_max_m', 4.0).value)
        self.range_fov = float(d('range_fov_rad', 0.26).value)
        self.cov = P.CovParams(
            pos_std_m=float(d('pos_std_m', 0.02).value), yaw_std_rad=float(d('yaw_std_rad', 0.02).value),
            vel_std_ms=float(d('vel_std_ms', 0.03).value), w_std_rads=float(d('w_std_rads', 0.03).value),
            slip_factor=float(d('slip_factor', 10.0).value), degraded_factor=float(d('degraded_factor', 25.0).value),
            stuck_factor=float(d('stuck_factor', 25.0).value), pose_jump_factor=float(d('pose_jump_factor', 100.0).value),
            et_low=float(d('et_low', 0.6).value), et_low_factor=float(d('et_low_factor', 20.0).value))
        self.imu_yaw_var = float(d('imu_yaw_var', 0.0004).value)
        self.imu_gyro_var = float(d('imu_gyro_var', 0.0004).value)
        fb = d('flag_bits_json', '').value
        sk = d('status_keys_json', '').value
        dt = d('deny_text_json', '').value
        self.flag_bits = json.loads(fb) if fb else None
        self.status_keys = json.loads(sk) if sk else None
        self.deny_text = {int(k): v for k, v in json.loads(dt).items()} if dt else {}

        # --- state (dikunci: reader thread vs executor) ---
        self._lk = threading.Lock()
        self.clock = P.ClockSync(window=500, base_latency_s=float(d('base_latency_s', 0.003).value))
        self.status = P.StatusFw()
        self.status_rx_t = 0.0
        self.pv_ok = False
        self.pv_msg = 'menunggu pesan s'
        self.approach = 0
        self.n_odom = 0
        self.n_nonjson = 0
        self.n_drop_pv = 0
        self._odom_hz_t, self._odom_hz_n, self.odom_hz = time.monotonic(), 0, 0.0
        self._last_pv_log = 0.0
        self.last_flags = {}

        # --- publishers ---
        self.pub_odom = self.create_publisher(Odometry, '/odom_raw', 50)
        self.pub_imu = self.create_publisher(Imu, '/imu/data', 50)
        self.pub_range = [self.create_publisher(Range, f'/range/{n}', 10) for n in RANGE_NAMES]
        self.pub_status = self.create_publisher(Status, '/robot/status', 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)

        # --- subscribers ---
        self.cb_fast = MutuallyExclusiveCallbackGroup()
        self.cb_srv = ReentrantCallbackGroup()
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10, callback_group=self.cb_fast)
        self.create_subscription(Empty, '/estop', self._on_estop, 10, callback_group=self.cb_fast)
        self.create_subscription(VisionObstacleArray, '/vision/obstacles', self._on_obstacles, 10, callback_group=self.cb_fast)

        # --- services (R-R3 / §6) ---
        self.create_service(SetBool, '~/ros_mode', self._srv_ros_mode, callback_group=self.cb_srv)
        self.create_service(SetBool, '~/gripper', self._srv_gripper, callback_group=self.cb_srv)
        self.create_service(SetBool, '~/set_approach', self._srv_approach, callback_group=self.cb_srv)
        self.create_service(Trigger, '~/resume', lambda q, r: self._srv_simple('resume', q, r), callback_group=self.cb_srv)
        self.create_service(Trigger, '~/odom_reset', lambda q, r: self._srv_simple('odom_reset', q, r), callback_group=self.cb_srv)
        self.create_service(Trigger, '~/stop', self._srv_stop, callback_group=self.cb_srv)
        self.create_service(StartRoute, '~/start_route', self._srv_start_route, callback_group=self.cb_srv)
        self.create_service(Trigger, '~/release_hold', self._srv_release_hold, callback_group=self.cb_srv)

        # --- timers ---
        self.create_timer(1.0 / self.vel_rate, self._tick_vel, callback_group=self.cb_fast)
        self.create_timer(1.0 / self.hb_rate, self._tick_hb, callback_group=self.cb_fast)
        self.create_timer(1.0 / self.obs_rate, self._tick_obs, callback_group=self.cb_fast)
        self.create_timer(1.0, self._tick_diag, callback_group=self.cb_fast)
        self.create_timer(0.5, self._tick_status_stale, callback_group=self.cb_fast)

        self.link = SerialLink(self.port, self.baud, self._on_line, self._on_state,
                               log=lambda m: self.get_logger().warn(m, throttle_duration_sec=2.0))
        self.link.start()
        self.get_logger().info(f'omni_bridge: {self.port}@{self.baud}, yaw_sign={self.yaw_sign}, pv={self.pv_expected}')

    # ------------------------------------------------------------------ util
    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _send(self, data: bytes) -> bool:
        return self.link.write(data)

    def _deny_text(self, code: int) -> str:
        return self.deny_text.get(code, f'kode deny {code}') if code else ''

    # ------------------------------------------------------------------ serial rx (reader thread)
    def _on_state(self, up: bool) -> None:
        with self._lk:
            if up:
                self.clock = P.ClockSync(window=500, base_latency_s=self.clock.base_latency_ns / 1e9)
            self.pv_ok = False                 # verifikasi ulang tiap sambung
            self.pv_msg = 'menunggu pesan s'
        self.gate.zero()
        self.get_logger().info('serial tersambung' if up else 'serial TERPUTUS, mencoba sambung ulang')
        if not up:
            self._publish_status(link_ok=False)

    def _on_line(self, raw: bytes) -> None:
        msg = P.parse_line(raw)
        if msg is None:
            self.n_nonjson += 1                # baris log firmware diabaikan
            return
        if 'o' in msg:
            self._handle_odom(msg)
        elif 's' in msg:
            self._handle_status(msg)

    def _handle_status(self, msg: dict) -> None:
        st = P.parse_status(msg, self.status_keys)
        if st is None:
            return
        ok, why = P.check_protocol_version(st.pv, self.pv_expected)
        with self._lk:
            self.status, self.status_rx_t = st, time.monotonic()
            self.pv_ok, self.pv_msg = ok, why
        if not ok and time.monotonic() - self._last_pv_log > 5.0:
            self._last_pv_log = time.monotonic()
            self.get_logger().error(why)
        if ok:
            self._publish_ranges(st)
        self._publish_status(link_ok=True)

    def _handle_odom(self, msg: dict) -> None:
        with self._lk:
            ok, st = self.pv_ok, self.status
        if not ok:
            self.n_drop_pv += 1                # tolak sebelum pv terverifikasi cocok
            return
        o = P.parse_odom(msg)
        if o is None:
            return
        recv_ns = self.get_clock().now().nanoseconds
        with self._lk:
            self.clock.track_seq(o.seq)
            stamp_ns = self.clock.stamp_ns(o.ms, recv_ns)
        flags = P.decode_flags(o.fl, self.flag_bits)
        self.last_flags = flags
        if flags.get('pose_jump') or flags.get('reset'):
            self.get_logger().warn(f"pose_jump={flags.get('pose_jump')} reset={flags.get('reset')}", throttle_duration_sec=1.0)
        x, y, yaw = P.fw_pose_to_ros(o.x_cm, o.y_cm, o.yaw_deg, self.yaw_sign)
        vx, vy, w = P.fw_vel_to_ros(o.vx_cms, o.vy_cms, o.w_dps, self.yaw_sign)
        pc, tc = P.build_odom_covariance(flags, st.encoder_trust, self.cov)
        stamp = _stamp(stamp_ns)

        od = Odometry()
        od.header.stamp, od.header.frame_id = stamp, self.odom_frame
        od.child_frame_id = self.base_frame
        od.pose.pose.position.x, od.pose.pose.position.y = x, y
        q = P.yaw_to_quaternion(yaw)
        od.pose.pose.orientation.x, od.pose.pose.orientation.y = q[0], q[1]
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = q[2], q[3]
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.angular.z = vx, vy, w
        od.pose.covariance, od.twist.covariance = pc, tc
        self.pub_odom.publish(od)

        im = Imu()
        im.header.stamp, im.header.frame_id = stamp, self.base_frame
        im.orientation.x, im.orientation.y, im.orientation.z, im.orientation.w = q
        yv = self.imu_yaw_var * (1.0 if flags.get('imu_ok', True) else 1.0e4)
        im.orientation_covariance = [1e3, 0.0, 0.0, 0.0, 1e3, 0.0, 0.0, 0.0, yv]
        im.angular_velocity.z = P.fw_vel_to_ros(0.0, 0.0, o.gz_dps, self.yaw_sign)[2]
        im.angular_velocity_covariance = [1e3, 0.0, 0.0, 0.0, 1e3, 0.0, 0.0, 0.0, self.imu_gyro_var]
        im.linear_acceleration_covariance[0] = -1.0     # tidak disediakan
        self.pub_imu.publish(im)
        self.n_odom += 1
        self._odom_hz_n += 1

    def _publish_ranges(self, st: P.StatusFw) -> None:
        now = self.get_clock().now().to_msg()
        for i in range(3):
            r = Range()
            r.header.stamp, r.header.frame_id = now, self.us_frames[i]
            r.radiation_type = Range.ULTRASOUND
            r.field_of_view, r.min_range, r.max_range = self.range_fov, self.range_min, self.range_max
            m = st.us_cm[i] / 100.0
            if st.us_valid[i] and self.range_min <= m <= self.range_max:
                r.range = float(m)
            else:
                r.range = float('inf')          # tidak ada pantulan valid
            self.pub_range[i].publish(r)

    def _publish_status(self, link_ok: bool) -> None:
        with self._lk:
            st, pv_ok = self.status, self.pv_ok
        m = Status()
        m.header.stamp = self.get_clock().now().to_msg()
        m.link_ok, m.pv_ok = bool(link_ok), bool(pv_ok)
        m.pv = int(st.pv or 0)
        m.ros_mode, m.safety_trip, m.safety_reason = st.ros_mode, st.safety_trip, st.safety_reason
        m.gripper = bool(st.gripper) if st.gripper is not None else False
        m.deny, m.deny_text = int(st.deny), self._deny_text(st.deny)
        m.encoder_trust = float(st.encoder_trust)
        m.pose_valid, m.overflow = st.pose_valid, int(st.overflow)
        m.nav_phase, m.wp_id, m.hold, m.arrival_seq = int(st.nav_phase), int(st.wp_id), bool(st.hold), int(st.arrival_seq)
        lf = self.last_flags
        m.slip, m.pose_degraded, m.pose_jump = bool(lf.get('slip')), bool(lf.get('degraded')), bool(lf.get('pose_jump'))
        self.pub_status.publish(m)

    # ------------------------------------------------------------------ timers (executor)
    def _tick_vel(self) -> None:
        """Kirim `vel` >= 20 Hz meski nilai tidak berubah; nol bila /cmd_vel berhenti > timeout."""
        with self._lk:
            ok = self.pv_ok
        if not (self.link.connected and ok):
            return
        vx, vy, w = self.gate.current(self._now_s())
        self._send(P.encode_vel(vx, vy, w, self.approach))

    def _tick_obs(self) -> None:
        """Kirim `obs` 10 Hz selama set /vision/obstacles segar; sekali set kosong saat basi (FR-06)."""
        with self._lk:
            ok = self.pv_ok
        if not (self.link.connected and ok):
            return
        data = self.obs_buf.payload(time.monotonic())
        if data is not None:
            self._send(data)

    def _on_obstacles(self, m: VisionObstacleArray) -> None:
        pts = [P.ros_obstacle_to_fw(o.x, o.y, o.radius, o.confidence) for o in m.obstacles]
        self.obs_buf.set(pts, time.monotonic())

    def _tick_hb(self) -> None:
        if self.link.connected:
            self._send(P.encode_cmd('hb'))

    def _tick_status_stale(self) -> None:
        with self._lk:
            stale = (time.monotonic() - self.status_rx_t) > self.status_timeout_s
        self._publish_status(link_ok=self.link.connected and not stale)

    def _tick_diag(self) -> None:
        now = time.monotonic()
        dt = now - self._odom_hz_t
        if dt > 0:
            self.odom_hz = self._odom_hz_n / dt
        self._odom_hz_t, self._odom_hz_n = now, 0
        with self._lk:
            st, pv_ok, pv_msg = self.status, self.pv_ok, self.pv_msg
            lost, lat = self.clock.lost, self.clock.last_latency_s
        ds = DiagnosticStatus()
        ds.name, ds.hardware_id = 'omni_bridge', self.port
        if not self.link.connected:
            ds.level, ds.message = DiagnosticStatus.ERROR, 'serial terputus'
        elif not pv_ok:
            ds.level, ds.message = DiagnosticStatus.ERROR, pv_msg
        elif st.overflow or self.odom_hz < 40.0:
            ds.level, ds.message = DiagnosticStatus.WARN, 'odom lambat atau ofl > 0'
        else:
            ds.level, ds.message = DiagnosticStatus.OK, 'ok'
        kv = {'odom_hz': f'{self.odom_hz:.1f}', 'lost_seq': lost, 'ofl': st.overflow,
              'reconnects': self.link.reconnects, 'latency_est_ms': f'{lat * 1e3:.1f}',
              'non_json_lines': self.n_nonjson, 'dropped_pv': self.n_drop_pv,
              'rx_overlong_lines': self.link.dropped_lines}
        ds.values = [KeyValue(key=k, value=str(v)) for k, v in kv.items()]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [ds]
        self.pub_diag.publish(arr)

    # ------------------------------------------------------------------ subscribers
    def _on_cmd_vel(self, m: Twist) -> None:
        self.gate.set_cmd(m.linear.x, m.linear.y, m.angular.z, self._now_s())

    def _on_estop(self, _m: Empty) -> None:
        self.gate.zero()
        self._send(P.encode_cmd('stop'))
        self.get_logger().warn('/estop -> stop')

    # ------------------------------------------------------------------ services
    def _wait(self, pred, timeout=1.0) -> bool:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self._lk:
                if pred(self.status):
                    return True
            time.sleep(0.02)
        return False

    def _link_ready(self, res):
        with self._lk:
            ok, why = self.pv_ok, self.pv_msg
        if not self.link.connected:
            res.success, res.message = False, 'serial tidak tersambung'
            return False
        if not ok:
            res.success, res.message = False, why
            return False
        return True

    def _srv_ros_mode(self, req, res):
        if not self._link_ready(res):
            return res
        if not req.data:
            self.gate.zero()
        self._send(P.encode_cmd('ros', on=bool(req.data)))
        if self._wait(lambda s: s.ros_mode == req.data):
            res.success, res.message = True, f'mode ROS = {req.data}'
        else:
            with self._lk:
                dn = self.status.deny
            res.success = False
            res.message = f'firmware tidak mengonfirmasi mode ROS={req.data}' + (f' ({self._deny_text(dn)})' if dn else '')
        return res

    def _srv_gripper(self, req, res):
        if not self._link_ready(res):
            return res
        self._send(P.encode_cmd('grip', on=bool(req.data)))
        with self._lk:
            known = self.status.gripper is not None
        if not known:
            res.success, res.message = True, 'perintah grip dikirim (status gripper belum dilaporkan firmware, tidak terverifikasi)'
        elif self._wait(lambda s: s.gripper == req.data, 1.5):
            res.success, res.message = True, f'gripper = {req.data}'
        else:
            res.success, res.message = False, 'status gripper tidak berubah'
        return res

    def _srv_approach(self, req, res):
        self.approach = 1 if req.data else 0
        res.success, res.message = True, f'ap={self.approach}'
        return res

    def _srv_simple(self, cmd, _req, res):
        if not self.link.connected:
            res.success, res.message = False, 'serial tidak tersambung'
            return res
        # resume hanya atas pemanggilan manusia; bridge tidak pernah memanggilnya sendiri (S4)
        res.success = self._send(P.encode_cmd(cmd))
        res.message = cmd if res.success else 'gagal menulis serial'
        return res

    def _srv_stop(self, _req, res):
        self.gate.zero()
        res.success = self._send(P.encode_cmd('stop'))
        res.message = 'stop' if res.success else 'gagal menulis serial'
        return res

    def _srv_start_route(self, req, res):
        if not self._link_ready(res):
            return res
        try:
            data = P.encode_route_go(int(req.route))
        except ValueError as e:
            res.success, res.message = False, str(e)
            return res
        self._send(data)
        if self._wait(lambda s: s.nav_phase != 0, 1.0):
            res.success, res.message = True, f'rute {int(req.route)} dimulai'
        else:
            with self._lk:
                dn = self.status.deny
            res.success = False
            res.message = 'firmware tidak memulai rute' + (f' ({self._deny_text(dn)})' if dn else '')
        return res

    def _srv_release_hold(self, _req, res):
        if not self._link_ready(res):
            return res
        with self._lk:
            holding = self.status.hold
        if not holding:                                # sudah lepas (mis. timeout hold ESP): bukan kegagalan, tidak ada yang dikirim
            res.success, res.message = True, 'tidak sedang hold'
            return res
        self._send(P.encode_release())
        if self._wait(lambda s: not s.hold, 1.0):
            res.success, res.message = True, 'hold dilepas'
        else:
            res.success, res.message = False, 'firmware tidak melepas hold'
        return res

    def destroy_node(self):
        try:
            self._send(P.encode_vel(0.0, 0.0, 0.0, 0))
        finally:
            self.link.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OmniBridge()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
