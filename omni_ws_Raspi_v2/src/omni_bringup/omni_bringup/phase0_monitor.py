"""R-R1 (Fase 0): uji kestabilan kamera dan serial selama N menit. Penerimaan PRD: stabil 30 menit.

Pakai (setelah kamera dan bridge jalan): ros2 run omni_bringup phase0_monitor --minutes 30
Lulus bila: /camera/image_raw dan /odom_raw tidak pernah diam > max_gap_s dan laju rata-rata >= minimum."""
import argparse
import time
from typing import Dict, List


class GapTracker:
    """Melacak laju dan celah waktu antar pesan satu topik."""

    def __init__(self, name: str, min_rate_hz: float, max_gap_s: float):
        self.name, self.min_rate, self.max_gap = name, min_rate_hz, max_gap_s
        self.n = 0
        self.t_first = None
        self.t_last = None
        self.worst_gap = 0.0
        self.gaps_over = 0

    def tick(self, t: float) -> None:
        if self.t_last is not None:
            g = t - self.t_last
            self.worst_gap = max(self.worst_gap, g)
            if g > self.max_gap:
                self.gaps_over += 1
        else:
            self.t_first = t
        self.t_last = t
        self.n += 1

    def finish(self, t_end: float) -> bool:
        if self.t_last is not None and t_end - self.t_last > self.max_gap:
            self.gaps_over += 1
            self.worst_gap = max(self.worst_gap, t_end - self.t_last)
        if self.t_last is None:
            self.worst_gap = float('inf')

    @property
    def rate(self) -> float:
        if self.n < 2 or self.t_last == self.t_first:
            return 0.0
        return (self.n - 1) / (self.t_last - self.t_first)

    @property
    def ok(self) -> bool:
        return self.n > 1 and self.gaps_over == 0 and self.rate >= self.min_rate

    def report(self) -> str:
        return (f'{self.name}: {self.n} pesan, laju {self.rate:.1f} Hz (min {self.min_rate}), celah terburuk '
                f'{self.worst_gap:.2f} s, celah > {self.max_gap}s: {self.gaps_over} -> {"LULUS" if self.ok else "GAGAL"}')


def main(argv=None):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    ap = argparse.ArgumentParser()
    ap.add_argument('--minutes', type=float, default=30.0)
    ap.add_argument('--cam-min-hz', type=float, default=10.0)
    ap.add_argument('--odom-min-hz', type=float, default=40.0)
    ap.add_argument('--max-gap-s', type=float, default=1.0)
    a = ap.parse_args(argv)
    rclpy.init()
    node = Node('phase0_monitor')
    tr: Dict[str, GapTracker] = {'camera': GapTracker('/camera/image_raw', a.cam_min_hz, a.max_gap_s),
                                 'odom': GapTracker('/odom_raw', a.odom_min_hz, a.max_gap_s)}
    node.create_subscription(Image, '/camera/image_raw', lambda m: tr['camera'].tick(time.monotonic()), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom_raw', lambda m: tr['odom'].tick(time.monotonic()), 50)
    t_end = time.monotonic() + a.minutes * 60
    while time.monotonic() < t_end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
    for t in tr.values():
        t.finish(time.monotonic())
        print(t.report())
    ok = all(t.ok for t in tr.values())
    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
