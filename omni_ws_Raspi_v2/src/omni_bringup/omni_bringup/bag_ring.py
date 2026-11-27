"""R-R15: rosbag2 dengan ring buffer. Merekam potongan berdurasi tetap, menyimpan N terbaru.

Pakai: ros2 run omni_bringup bag_ring --dir ~/omni_bags --chunk-s 60 --keep 10"""
import argparse
import os
import shutil
import signal
import subprocess
import time
from typing import List

DEFAULT_TOPICS = ['/cmd_vel', '/odom_raw', '/odometry/filtered', '/odometry/global', '/imu/data', '/range/front',
                  '/range/left', '/range/right', '/robot/status', '/vision/scan', '/box/detections', '/box/tracks',
                  '/tag_pose', '/detections', '/diagnostics', '/tf', '/tf_static', '/estop']   # tanpa citra mentah (besar)


def prune(directory: str, keep: int, prefix: str = 'bag_') -> List[str]:
    """Hapus bag tertua sehingga tersisa `keep`. Mengembalikan daftar yang dihapus."""
    bags = sorted(d for d in os.listdir(directory) if d.startswith(prefix) and os.path.isdir(os.path.join(directory, d)))
    victims = bags[:-keep] if keep > 0 and len(bags) > keep else []
    for d in victims:
        shutil.rmtree(os.path.join(directory, d), ignore_errors=True)
    return victims


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default=os.path.expanduser('~/omni_bags'))
    ap.add_argument('--chunk-s', type=float, default=60.0)
    ap.add_argument('--keep', type=int, default=10)
    ap.add_argument('--topics', nargs='*', default=DEFAULT_TOPICS)
    a = ap.parse_args(argv)
    os.makedirs(a.dir, exist_ok=True)
    stop = {'v': False}
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__('v', True))
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__('v', True))
    while not stop['v']:
        out = os.path.join(a.dir, time.strftime('bag_%Y%m%d_%H%M%S'))
        p = subprocess.Popen(['ros2', 'bag', 'record', '-o', out, *a.topics])
        t0 = time.monotonic()
        while not stop['v'] and time.monotonic() - t0 < a.chunk_s and p.poll() is None:
            time.sleep(0.5)
        if p.poll() is None:
            p.send_signal(signal.SIGINT)                  # tutup bag dengan rapi
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                p.kill()
        prune(a.dir, a.keep)


if __name__ == '__main__':
    main()
