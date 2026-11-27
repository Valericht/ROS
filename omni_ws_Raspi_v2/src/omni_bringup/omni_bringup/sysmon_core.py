"""R-R15: pemantau CPU dan suhu (anggaran PRD §9: CPU rata-rata < 70%, suhu < 75 C). Tanpa ROS."""
from collections import deque
from typing import Deque, Optional, Tuple

PROC_STAT = '/proc/stat'
THERMAL = '/sys/class/thermal/thermal_zone0/temp'


def read_cpu_times(path: str = PROC_STAT) -> Tuple[int, int]:
    """(total, idle) jiffies dari baris 'cpu' agregat."""
    with open(path) as f:
        parts = f.readline().split()
    vals = [int(v) for v in parts[1:9]]
    idle = vals[3] + vals[4]          # idle + iowait
    return sum(vals), idle


def read_temp_c(path: str = THERMAL) -> Optional[float]:
    try:
        return int(open(path).read().strip()) / 1000.0
    except (OSError, ValueError):
        return None


class CpuMeter:
    def __init__(self, avg_window: int = 60):
        self._prev: Optional[Tuple[int, int]] = None
        self.hist: Deque[float] = deque(maxlen=avg_window)

    def update(self, total: int, idle: int) -> Optional[float]:
        """Persen CPU sejak pembacaan sebelumnya."""
        cur, prev = (total, idle), self._prev
        self._prev = cur
        if prev is None or cur[0] <= prev[0]:
            return None
        pct = 100.0 * (1.0 - (cur[1] - prev[1]) / (cur[0] - prev[0]))
        pct = max(0.0, min(100.0, pct))
        self.hist.append(pct)
        return pct

    @property
    def average(self) -> float:
        return sum(self.hist) / len(self.hist) if self.hist else 0.0


def classify(cpu_avg: float, temp_c: Optional[float], cpu_max: float = 70.0, temp_warn: float = 75.0,
             temp_err: float = 82.0) -> Tuple[int, str]:
    """(level 0=OK 1=WARN 2=ERROR, pesan)."""
    msgs, level = [], 0
    if temp_c is not None:
        if temp_c >= temp_err:
            level, msgs = 2, msgs + [f'suhu {temp_c:.0f} C kritis (throttling Pi)']
        elif temp_c >= temp_warn:
            level, msgs = max(level, 1), msgs + [f'suhu {temp_c:.0f} C >= {temp_warn:.0f} C']
    if cpu_avg >= cpu_max:
        level, msgs = max(level, 1), msgs + [f'CPU rata-rata {cpu_avg:.0f}% >= {cpu_max:.0f}%']
    return level, '; '.join(msgs) or 'ok'
