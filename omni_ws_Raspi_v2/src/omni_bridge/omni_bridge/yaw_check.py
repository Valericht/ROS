"""R-R3 / DESIGN §3: uji putar 360 derajat untuk membuktikan `yaw_sign`.

Jalankan: ros2 run omni_bridge yaw_check --ros-args -p omega:=0.6
Syarat: robot di mode ROS, ruang bebas, operator mengamati bahwa robot berputar CCW (dilihat dari atas)."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .protocol import analyze_spin


class YawCheck(Node):
    def __init__(self):
        super().__init__('yaw_check')
        self.omega = float(self.declare_parameter('omega', 0.6).value)
        self.timeout = float(self.declare_parameter('timeout_s', 30.0).value)
        self.yaws = []
        self.create_subscription(Odometry, '/odom_raw', self._cb, 50)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def _cb(self, m):
        q = m.pose.pose.orientation
        self.yaws.append(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def run(self):
        t0 = time.monotonic()
        tw = Twist()
        tw.angular.z = self.omega                # CCW
        while rclpy.ok() and time.monotonic() - t0 < self.timeout:
            self.pub.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.05)
            if len(self.yaws) > 2:
                tot = sum((b - a + math.pi) % (2 * math.pi) - math.pi for a, b in zip(self.yaws[:-1], self.yaws[1:]))
                if abs(tot) >= 2 * math.pi:
                    break
        self.pub.publish(Twist())
        ok, msg = analyze_spin(self.yaws, +1)
        (self.get_logger().info if ok else self.get_logger().error)(msg)
        return ok


def main(args=None):
    rclpy.init(args=args)
    n = YawCheck()
    try:
        ok = n.run()
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)
