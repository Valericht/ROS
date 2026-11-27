#!/usr/bin/env python3
"""R-R15: ukur waktu sampai siap otonom (target < 60 detik sejak boot/launch). Siap = node lifecycle Nav2 aktif
dan /robot/status, /odom_raw, /vision/scan sudah ada. Pakai: python3 ready_check.py [--timeout 90]"""
import argparse
import subprocess
import time

NODES = ['/map_server', '/controller_server', '/planner_server', '/behavior_server', '/bt_navigator',
         '/velocity_smoother', '/collision_monitor']
TOPICS = ['/robot/status', '/odom_raw', '/vision/scan', '/odometry/global']


def sh(*cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=5).stdout
    except Exception:
        return ''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--timeout', type=float, default=90.0)
    a = ap.parse_args()
    t0 = time.monotonic()
    while time.monotonic() - t0 < a.timeout:
        active = [n for n in NODES if 'active' in sh('ros2', 'lifecycle', 'get', n)]
        topics = sh('ros2', 'topic', 'list').split()
        miss_t = [t for t in TOPICS if t not in topics]
        if len(active) == len(NODES) and not miss_t:
            dt = time.monotonic() - t0
            print(f'SIAP dalam {dt:.1f} s sejak ready_check dimulai (jalankan segera setelah boot; target < 60 s)')
            return 0
        time.sleep(1.0)
    print(f'BELUM siap: node aktif {len(active)}/{len(NODES)}, topik hilang {miss_t}')
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
