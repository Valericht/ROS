"""R-R12: kontrol servo visual PI untuk AlignToBox. Tanpa ROS.

Masukan: pose muka kotak di base_link (x depan, y kiri, yaw = arah normal muka KELUAR).
Robot ideal: kotak lurus di depan (y = offset), jarak muka = grip_distance, dan normal menunjuk ke robot (yaw = pi).
Keluaran: (vx, vy, w) di base_link (m/s, m/s, rad/s), dibatasi."""
import math
from dataclasses import dataclass
from typing import Optional, Tuple


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class AlignParams:
    grip_distance_m: float = 0.10       # TODO(lapangan): jarak muka kotak ke pusat robot saat siap jepit (kalibrasi dgn gripper)
    lateral_offset_m: float = 0.0       # TODO(lapangan): offset lateral gripper terhadap sumbu kamera
    tol_lateral_m: float = 0.02         # PRD: lateral 2 cm
    tol_yaw_rad: float = math.radians(3.0)   # PRD: yaw 3 deg
    tol_dist_m: float = 0.01            # PRD: jarak jepit +-1 cm
    converge_frames: int = 3            # PRD: 3 frame berturut-turut
    kp_x: float = 1.2
    ki_x: float = 0.15
    kp_y: float = 1.5
    ki_y: float = 0.2
    kp_w: float = 1.6
    ki_w: float = 0.1
    i_max: float = 0.05                 # batas integral (satuan keluaran)
    max_v: float = 0.08                 # m/s selama pendekatan (dibatasi)
    max_w: float = 0.4                  # rad/s
    min_v: float = 0.012                # kecepatan minimum agar roda bergerak (hindari stiction); 0 = nonaktif
    min_w: float = 0.05
    approach_slow_dist: float = 0.15    # melambat saat dekat
    lost_timeout_s: float = 0.6         # target hilang > ini -> berhenti
    lost_retry_s: float = 3.0           # tunggu target muncul lagi sebelum gagal
    timeout_s: float = 25.0             # batas waktu total


@dataclass
class Errors:
    lateral: float
    dist: float
    yaw: float


class AlignController:
    """PI per sumbu. update() dipanggil per frame deteksi atau per tick kontrol."""

    def __init__(self, p: AlignParams):
        self.p = p
        self.reset()

    def reset(self) -> None:
        self.ix = self.iy = self.iw = 0.0
        self.ok_frames = 0
        self.lost_since: Optional[float] = None
        self.t_start: Optional[float] = None
        self.last_t: Optional[float] = None
        self.last_err: Optional[Errors] = None

    @staticmethod
    def errors(x: float, y: float, yaw: float, p: AlignParams) -> Errors:
        return Errors(lateral=y - p.lateral_offset_m, dist=x - p.grip_distance_m, yaw=wrap(yaw - math.pi))

    def in_tolerance(self, e: Errors) -> bool:
        p = self.p
        return abs(e.lateral) <= p.tol_lateral_m and abs(e.yaw) <= p.tol_yaw_rad and abs(e.dist) <= p.tol_dist_m

    def _sat(self, v: float, vmax: float) -> float:
        return max(-vmax, min(vmax, v))

    def step(self, now: float, pose: Optional[Tuple[float, float, float]]) -> Tuple[str, Tuple[float, float, float]]:
        """Kembalikan (status, (vx, vy, w)). status: 'running' | 'converged' | 'lost' | 'failed_lost' | 'timeout'.
        pose = (x, y, yaw) di base_link atau None bila target tidak terlihat."""
        p = self.p
        if self.t_start is None:
            self.t_start, self.last_t = now, now
        dt = max(1e-3, min(0.2, now - (self.last_t or now)))
        self.last_t = now
        if now - self.t_start > p.timeout_s:
            return 'timeout', (0.0, 0.0, 0.0)
        if pose is None:
            if self.lost_since is None:
                self.lost_since = now
            self.ok_frames = 0
            lost = now - self.lost_since
            if lost > p.lost_retry_s:
                return 'failed_lost', (0.0, 0.0, 0.0)
            # target hilang: berhenti (integral dibuang agar tidak 'windup' saat tak ada pengukuran)
            self.ix = self.iy = self.iw = 0.0
            return 'lost', (0.0, 0.0, 0.0)
        self.lost_since = None
        e = self.errors(*pose, p)
        self.last_err = e
        if self.in_tolerance(e):
            self.ok_frames += 1
            if self.ok_frames >= p.converge_frames:
                return 'converged', (0.0, 0.0, 0.0)
            return 'running', (0.0, 0.0, 0.0)          # diam sambil menghitung frame berturut-turut
        self.ok_frames = 0
        self.ix = self._sat(self.ix + e.dist * dt * p.ki_x, p.i_max)
        self.iy = self._sat(self.iy + e.lateral * dt * p.ki_y, p.i_max)
        self.iw = self._sat(self.iw + e.yaw * dt * p.ki_w, p.i_max)
        vmax = p.max_v
        if abs(e.dist) < p.approach_slow_dist:
            vmax = min(p.max_v, max(p.min_v, p.max_v * abs(e.dist) / p.approach_slow_dist + p.min_v))
        vx = self._sat(p.kp_x * e.dist + self.ix, vmax)
        vy = self._sat(p.kp_y * e.lateral + self.iy, p.max_v)
        w = self._sat(p.kp_w * e.yaw + self.iw, p.max_w)
        # gerak maju dibatasi sampai posisi lateral/yaw cukup sejajar agar tidak menyamping ke kotak
        if abs(e.lateral) > 3 * p.tol_lateral_m or abs(e.yaw) > 3 * p.tol_yaw_rad:
            vx *= 0.4
        vx = self._deadband(vx, p.min_v, abs(e.dist) > p.tol_dist_m)
        vy = self._deadband(vy, p.min_v, abs(e.lateral) > p.tol_lateral_m)
        w = self._deadband(w, p.min_w, abs(e.yaw) > p.tol_yaw_rad)
        return 'running', (vx, vy, w)

    @staticmethod
    def _deadband(v: float, vmin: float, active: bool) -> float:
        if not active:
            return 0.0
        if vmin > 0 and 0 < abs(v) < vmin:
            return math.copysign(vmin, v)
        return v
