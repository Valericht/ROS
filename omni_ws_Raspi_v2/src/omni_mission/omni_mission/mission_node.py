"""R-R12/R-R13/R-R14 v2: node omni_mission. FSM hold-based, TANPA Nav2.

Rute & gerak dimiliki ESP. Pi hanya: (a) memberi `vel` saat hold (servo visual 20 Hz), (b) grip/release,
(c) memantau status. Service: ~/arm (SetBool), ~/start (StartRoute), ~/abort (Trigger).
Mission tidak pernah memanggil `resume`. Setelah trip/link/pv/estop atau abort, latch turun dan butuh ~/arm lagi."""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty
from std_srvs.srv import SetBool, Trigger

from omni_interfaces.msg import BoxTrackArray, Status
from omni_interfaces.srv import StartRoute

from . import align_core as A
from . import mission_core as M


def _quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class MissionNode(Node):
    def __init__(self):
        super().__init__('omni_mission')
        d = self.declare_parameter
        self.base_frame = d('base_frame', 'base_link').value
        self.classes = (d('class_earth', 'earth_box').value, d('class_sky', 'sky_box').value)
        self.track_age = float(d('track_max_age_s', 0.5).value)
        self.stable_min = int(d('stable_frames_min', 3).value)
        self.rate = max(5.0, float(d('control_rate_hz', 20.0).value))
        self.mp = M.MissionParams(
            find_box_timeout_s=float(d('find_box_timeout_s', 8.0).value),
            grip_settle_s=float(d('grip_settle_s', 0.5).value),
            grip_timeout_s=float(d('grip_timeout_s', 3.0).value),
            release_timeout_s=float(d('release_timeout_s', 12.0).value),
            done_stable_s=float(d('done_stable_s', 1.0).value),
            vision_wp_ids=tuple(int(v) for v in d('vision_wp_ids', []).value))
        self.ap = A.AlignParams(
            grip_distance_m=float(d('grip_distance_m', 0.10).value),
            lateral_offset_m=float(d('lateral_offset_m', 0.0).value),
            tol_lateral_m=float(d('tol_lateral_m', 0.02).value),
            tol_yaw_rad=math.radians(float(d('tol_yaw_deg', 3.0).value)),
            tol_dist_m=float(d('tol_dist_m', 0.01).value),
            converge_frames=int(d('converge_frames', 3).value),
            kp_x=float(d('kp_x', 1.2).value), ki_x=float(d('ki_x', 0.15).value),
            kp_y=float(d('kp_y', 1.5).value), ki_y=float(d('ki_y', 0.2).value),
            kp_w=float(d('kp_w', 1.6).value), ki_w=float(d('ki_w', 0.1).value),
            max_v=float(d('align_max_v', 0.08).value), max_w=float(d('align_max_w', 0.4).value),
            lost_timeout_s=float(d('lost_timeout_s', 0.6).value),
            lost_retry_s=float(d('lost_retry_s', 3.0).value),
            timeout_s=float(d('align_timeout_s', 25.0).value))

        self.lk = threading.Lock()
        self.latch = M.SafetyLatch()
        self.fsm = M.MissionFSM(self.mp)
        self.status = None
        self.status_t = 0.0
        self.tracks = None
        self.tracks_t = 0.0
        self._run = False
        self._thread = None
        self._start_req = None
        self._abort_req = False
        self._align_ctl = None
        self._align_status = 'idle'
        self._align_reason = ''
        self._prev_state = M.S.IDLE
        self._ap_state = None
        self._mask_state = None

        self.cbg = ReentrantCallbackGroup()
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Status, '/robot/status', self._on_status, 10, callback_group=self.cbg)
        self.create_subscription(BoxTrackArray, '/box/tracks', self._on_tracks, 10, callback_group=self.cbg)
        self.create_subscription(Empty, '/estop', self._on_estop, 10, callback_group=self.cbg)

        self.cli_grip = self.create_client(SetBool, '/omni_bridge/gripper', callback_group=self.cbg)
        self.cli_ap = self.create_client(SetBool, '/omni_bridge/set_approach', callback_group=self.cbg)
        self.cli_mask = self.create_client(SetBool, '/floor_seg/mask_boxes', callback_group=self.cbg)
        self.cli_release = self.create_client(Trigger, '/omni_bridge/release_hold', callback_group=self.cbg)
        self.cli_start = self.create_client(StartRoute, '/omni_bridge/start_route', callback_group=self.cbg)
        self.cli_stop = self.create_client(Trigger, '/omni_bridge/stop', callback_group=self.cbg)

        self.create_service(SetBool, '~/arm', self._srv_arm, callback_group=self.cbg)
        self.create_service(StartRoute, '~/start', self._srv_start, callback_group=self.cbg)
        self.create_service(Trigger, '~/abort', self._srv_abort, callback_group=self.cbg)
        self.get_logger().info('omni_mission v2 siap (DISARMED). Panggil ~/arm lalu ~/start "{route: N}".')

    # ------------------------------------------------------------------ util
    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _zero(self, n=3):
        for _ in range(n):
            self.pub_cmd.publish(Twist())
            time.sleep(0.02)

    def _call_bool(self, cli, val, timeout=2.0):
        if not cli.wait_for_service(timeout_sec=0.5):
            return False, f'layanan {cli.srv_name} tidak tersedia'
        req = SetBool.Request()
        req.data = bool(val)
        return self._await(cli.call_async(req), timeout)

    def _call_trigger(self, cli, timeout=2.0):
        if not cli.wait_for_service(timeout_sec=0.5):
            return False, f'layanan {cli.srv_name} tidak tersedia'
        return self._await(cli.call_async(Trigger.Request()), timeout)

    def _call_start(self, route, timeout=2.0):
        if not self.cli_start.wait_for_service(timeout_sec=0.5):
            return False, 'layanan start_route tidak tersedia'
        req = StartRoute.Request()
        req.route = int(route)
        return self._await(self.cli_start.call_async(req), timeout)

    def _await(self, fut, timeout):
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.02)
        if not fut.done():
            return False, 'timeout layanan'
        r = fut.result()
        return bool(getattr(r, 'success', True)), getattr(r, 'message', '')

    def _set_approach_mask(self, ap, mask):
        if ap != self._ap_state:
            self._call_bool(self.cli_ap, ap)
            self._ap_state = ap
        if mask != self._mask_state:
            self._call_bool(self.cli_mask, mask)
            self._mask_state = mask

    # ------------------------------------------------------------------ input & track
    def _on_status(self, m: Status):
        with self.lk:
            self.status, self.status_t = m, time.monotonic()
        if self.latch.on_status(m.link_ok, m.pv_ok, m.safety_trip):
            self.get_logger().error(f'MISI DIBATALKAN: {self.latch.reason}. Butuh ~/arm lagi.')
            self._zero()

    def _on_tracks(self, m):
        with self.lk:
            self.tracks, self.tracks_t = m, time.monotonic()

    def _on_estop(self, _m):
        self.latch.on_estop()
        self._zero()
        self.get_logger().warn('/estop: misi dibatalkan (butuh ~/arm lagi)')

    def _best_track(self):
        with self.lk:
            arr, t = self.tracks, self.tracks_t
        if arr is None or time.monotonic() - t > self.track_age:
            return None
        best = None
        for tr in arr.tracks:
            if tr.class_name not in self.classes or tr.stable_frames < self.stable_min:
                continue
            if best is None or (tr.stable_frames, -tr.pose_base.position.x) > (best.stable_frames, -best.pose_base.position.x):
                best = tr
        return best

    def _build_inputs(self, now):
        with self.lk:
            st, st_t = self.status, self.status_t
        fresh = st is not None and (time.monotonic() - st_t) < 1.0
        return M.Inputs(
            now=now, armed=self.latch.armed,
            status_ok=fresh and st.link_ok and st.pv_ok and not st.safety_trip,
            hold=fresh and st.hold,
            nav_phase=(st.nav_phase if fresh else 0), wp_id=(st.wp_id if fresh else 0),
            arrival_seq=(st.arrival_seq if fresh else 0),
            target_stable=self._best_track() is not None,
            align=self._align_status, align_reason=self._align_reason,
            gripper_on=(st.gripper if fresh else None))

    # ------------------------------------------------------------------ servo
    def _servo_tick(self, now):
        if self.fsm.state == M.S.ALIGN:
            if self._align_ctl is None:
                self._align_ctl = A.AlignController(self.ap)
            tr = self._best_track()
            pose = None
            if tr is not None:
                pose = (tr.pose_base.position.x, tr.pose_base.position.y, _quat_yaw(tr.pose_base.orientation))
            st, (vx, vy, w) = self._align_ctl.step(now, pose)
            self._align_status = ('converged' if st == 'converged' else
                                  'failed' if st in ('timeout', 'failed_lost') else st)
            self._align_reason = ('target hilang terlalu lama' if st == 'failed_lost' else
                                  'batas waktu align' if st == 'timeout' else '')
            tw = Twist()
            tw.linear.x, tw.linear.y, tw.angular.z = float(vx), float(vy), float(w)
            self.pub_cmd.publish(tw)                     # >= 20 Hz (R-R7)
        elif self._align_ctl is not None:
            self._align_ctl = None
            self._align_status = 'idle'
            self._zero()

    # ------------------------------------------------------------------ step exec
    def _exec_step(self, step):
        cmd = step.cmd
        if cmd == M.Cmd.START_ROUTE:
            ok, msg = self._call_start(int(step.data))
            if not ok:
                self.get_logger().error(f'start_route gagal: {msg}')
                self._abort_req = True
        elif cmd == M.Cmd.START_ALIGN:
            self._set_approach_mask(True, True)
            self._align_ctl = A.AlignController(self.ap)
            self._align_status = 'idle'
        elif cmd == M.Cmd.GRIP_ON:
            ok, msg = self._call_bool(self.cli_grip, True)
            if not ok:
                self.get_logger().error(f'gripper gagal: {msg}')
        elif cmd == M.Cmd.RELEASE_HOLD:
            self._set_approach_mask(False, False)
            ok, msg = self._call_trigger(self.cli_release)
            self.get_logger().info(f'release_hold: {msg or ("ok" if ok else "gagal")}')
        elif cmd == M.Cmd.STOP:
            self._stop_all(step.reason)

    def _stop_all(self, reason=''):
        self._zero()
        self._set_approach_mask(False, False)
        self._call_trigger(self.cli_stop)
        self.latch.disarm(f'abort: {reason}' if reason else 'abort')
        self.get_logger().error(f'ABORT: {reason or "operator"}')

    def _on_transition(self, prev, new):
        # matikan approach/mask saat kembali ke TRAVEL atau ALIGN->FIND_BOX
        if new == M.S.TRAVEL and prev in (M.S.FIND_BOX, M.S.ALIGN, M.S.GRIP, M.S.RELEASE):
            self._set_approach_mask(False, False)
        elif new == M.S.FIND_BOX and prev == M.S.ALIGN:
            self._set_approach_mask(False, False)

    # ------------------------------------------------------------------ kontrol thread
    def _control_loop(self):
        try:
            while rclpy.ok() and self._run:
                now = self._now()
                if self._abort_req:
                    self._abort_req = False
                    step = self.fsm.abort(now, 'dibatalkan operator')
                    self._exec_step(step)
                    break
                with self.lk:
                    req, self._start_req = self._start_req, None
                if req is not None:
                    step = self.fsm.start(now, req)
                    self._exec_step(step)
                    self._prev_state = step.state
                self._servo_tick(now)
                step = self.fsm.tick(self._build_inputs(now))
                self._exec_step(step)
                self._on_transition(self._prev_state, step.state)
                self._prev_state = step.state
                if step.state in (M.S.DONE, M.S.ABORT):
                    self._set_approach_mask(False, False)
                    self._zero()
                    self.get_logger().info(f'misi berakhir: {step.state.value} {step.reason}')
                    break
                time.sleep(1.0 / self.rate)
        finally:
            self._run = False
            self._align_ctl = None

    # ------------------------------------------------------------------ service
    def _srv_arm(self, req, res):
        if req.data:
            with self.lk:
                st, age = self.status, time.monotonic() - self.status_t
            if st is None or age > 1.0 or not st.link_ok or not st.pv_ok:
                res.success, res.message = False, 'status robot tidak valid (link/pv)'
                return res
            if st.safety_trip:
                res.success, res.message = False, 'pengaman trip: tekan resume (manusia) dulu'
                return res
            self.latch.arm()
            res.success, res.message = True, 'ARMED'
        else:
            self.latch.disarm('di-disarm operator')
            self._zero()
            res.success, res.message = True, 'DISARMED'
        return res

    def _srv_start(self, req, res):
        if not self.latch.armed:
            res.success, res.message = False, f'belum di-arm ({self.latch.reason})'
            return res
        if int(req.route) not in (0, 1, 2, 3):
            res.success, res.message = False, 'route harus 0..3'
            return res
        if self._run:
            res.success, res.message = False, 'misi sudah berjalan'
            return res
        self._start_req = int(req.route)
        self._run = True
        if self._thread is None or not self._thread.is_alive():
            self._thread = threading.Thread(target=self._control_loop, daemon=True)
            self._thread.start()
        res.success, res.message = True, f'rute {int(req.route)} dimulai'
        return res

    def _srv_abort(self, req, res):
        if self._run:
            self._abort_req = True
        else:
            self.latch.disarm('abort operator')
            self._zero()
        res.success, res.message = True, 'ABORT diminta'
        return res


def main(args=None):
    rclpy.init(args=args)
    n = MissionNode()
    ex = MultiThreadedExecutor(num_threads=8)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        n._run = False
        n._zero()
        n.destroy_node()
        rclpy.try_shutdown()
