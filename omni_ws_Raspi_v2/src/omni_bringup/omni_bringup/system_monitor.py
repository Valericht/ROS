"""R-R15: node pemantau CPU dan suhu -> /diagnostics."""
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node

from .sysmon_core import CpuMeter, classify, read_cpu_times, read_temp_c


class SystemMonitor(Node):
    def __init__(self):
        super().__init__('system_monitor')
        self.cpu_max = float(self.declare_parameter('cpu_max_pct', 70.0).value)
        self.temp_warn = float(self.declare_parameter('temp_warn_c', 75.0).value)
        period = float(self.declare_parameter('period_s', 2.0).value)
        self.meter = CpuMeter(avg_window=int(60.0 / period))
        self.pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_timer(period, self._tick)

    def _tick(self):
        try:
            cur = self.meter.update(*read_cpu_times())
        except OSError:
            cur = None
        temp = read_temp_c()
        level, msg = classify(self.meter.average, temp, self.cpu_max, self.temp_warn)
        ds = DiagnosticStatus()
        ds.name, ds.hardware_id, ds.level, ds.message = 'pi_system', 'raspberry_pi', bytes([level]), msg
        ds.values = [KeyValue(key='cpu_pct', value=f'{cur if cur is not None else -1:.1f}'),
                     KeyValue(key='cpu_avg_1min_pct', value=f'{self.meter.average:.1f}'),
                     KeyValue(key='temp_c', value=f'{temp if temp is not None else -1:.1f}')]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [ds]
        self.pub.publish(arr)
        if level:
            self.get_logger().warn(msg, throttle_duration_sec=10.0)


def main(args=None):
    rclpy.init(args=args)
    n = SystemMonitor()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
