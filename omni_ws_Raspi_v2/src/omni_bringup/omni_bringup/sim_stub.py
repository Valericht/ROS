"""R-R16: pengganti bridge di simulasi. omni_sim menyediakan /odom_raw, /imu/data, /range/*, kamera, tag, kotak
dan menerima /cmd_vel; node ini menyediakan sisi 'status & layanan' bridge supaya omni_mission dan Nav2 berjalan
dengan parameter yang SAMA seperti di robot nyata (nama layanan: /omni_bridge/*)."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty
from std_srvs.srv import SetBool, Trigger

from omni_interfaces.msg import Status


class SimStub(Node):
    def __init__(self):
        super().__init__('omni_bridge')          # nama sama agar layanan = /omni_bridge/*
        self.ros_mode = False
        self.grip = False
        self.ap = 0
        self.trip = False
        self.pub = self.create_publisher(Status, '/robot/status', 10)
        self.create_service(SetBool, '~/ros_mode', self._ros)
        self.create_service(SetBool, '~/gripper', self._grip)
        self.create_service(SetBool, '~/set_approach', self._ap)
        self.create_service(Trigger, '~/stop', self._stop)
        self.create_service(Trigger, '~/resume', self._resume)
        self.create_service(Trigger, '~/odom_reset', lambda q, r: self._ok(r, 'odom_reset (sim)'))
        self.create_subscription(Empty, '/estop', lambda m: self._stop(None, Trigger.Response()), 10)
        self.create_service(Trigger, '~/sim_trip', self._trip)      # uji R-R14 di simulasi: memicu trip pengaman
        self.create_timer(0.1, self._tick)

    @staticmethod
    def _ok(r, msg):
        r.success, r.message = True, msg
        return r

    def _ros(self, q, r):
        if q.data and self.trip:
            r.success, r.message = False, 'trip pengaman (sim)'
            return r
        self.ros_mode = bool(q.data)
        return self._ok(r, f'ros_mode={self.ros_mode}')

    def _grip(self, q, r):
        self.grip = bool(q.data)
        return self._ok(r, f'gripper={self.grip}')

    def _ap(self, q, r):
        self.ap = int(q.data)
        return self._ok(r, f'ap={self.ap}')

    def _stop(self, _q, r):
        self.ros_mode = False
        return self._ok(r, 'stop (sim)')

    def _resume(self, _q, r):
        self.trip = False
        return self._ok(r, 'resume (sim, manual)')

    def _trip(self, _q, r):
        self.trip, self.ros_mode = True, False
        return self._ok(r, 'trip (sim)')

    def _tick(self):
        m = Status()
        m.header.stamp = self.get_clock().now().to_msg()
        m.link_ok = m.pv_ok = m.pose_valid = True
        m.pv = 1
        m.ros_mode, m.safety_trip, m.gripper, m.encoder_trust = self.ros_mode, self.trip, self.grip, 1.0
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    n = SimStub()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
