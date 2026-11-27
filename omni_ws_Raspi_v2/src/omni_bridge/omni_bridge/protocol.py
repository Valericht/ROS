"""R-R3: protokol ESP32 <-> Pi, konversi frame/satuan, kovarians, sinkron waktu, gerbang cmd_vel.

Modul ini TIDAK mengimpor rclpy supaya bisa diuji tanpa ROS.
Konversi frame/satuan firmware -> ROS hanya ada di berkas ini (DESIGN.md §3, AGENTS.md §7):
    x_ros = y_fw/100,  y_ros = -x_fw/100,  yaw_ros = yaw_sign * yaw_fw
"""
import json
import math
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

PROTOCOL_VERSION = 2          # `pv` yang diharapkan (parameter pv_expected bisa menimpa)
MAX_LINE_BYTES = 512          # baris lebih panjang dibuang (firmware membuang >256 B untuk arah masuk)

# Bit pada `fl` (flag odometri). DIVERIFIKASI terhadap firmware (src/rosmode.h, ROSFL_*):
# bit0 slip, bit1 stuck, bit2 pose_degraded, bit3 pose_jump, bit4 odom_reset,
# bit5 terrain bukan FLAT (1 bit), bit6 imu_ok. Bisa ditimpa lewat parameter `flag_bits_json`.
DEFAULT_FLAG_BITS: Dict[str, int] = {
    'slip': 0, 'stuck': 1, 'degraded': 2, 'pose_jump': 3, 'reset': 4, 'imu_ok': 6,
}
DEFAULT_TERRAIN_SHIFT = 5     # 1 bit: 0 FLAT, 1 bukan FLAT (SLOPE/TILT)
DEFAULT_TERRAIN_MASK = 0x1

# Nama kunci pesan `s`. DIVERIFIKASI terhadap firmware (rosFormatStatus): pv,q,ms,mode,ros,arm,sf,pl,us,uv,ir,
# av,et,bat,gp,pad,ofl,deny:[kode,seq]. Satu tempat untuk diperbaiki.
DEFAULT_STATUS_KEYS: Dict[str, List[str]] = {
    'ros': ['ros', 'rm'],          # bool: mode ROS aktif
    'trip': ['sf', 'trip'],        # int/bool: pengaman trip (0 = aman)
    'trip_reason': ['sfr', 'why'],
    'gripper': ['gp', 'gr', 'grip'],
    'deny': ['deny', 'dn'],       # firmware: [kode, seq]; bentuk skalar juga diterima
    'pose_lost': ['pl'],          # firmware: 1 = pose hilang
    'us': ['us'],                  # [depan, kiri, kanan] cm
    'uv': ['uv'],                  # [valid...] 0/1
    'pv': ['pv'],
    'ofl': ['ofl'],
    'et': ['et'],                  # encoder trust (0..1 atau 0..100)
    'pose_valid': ['pvld', 'pose_ok'],
    'wp': ['wp'],                  # v2: id waypoint aktif (0 = tidak ada)
    'ph': ['ph'],                  # v2: fase navigasi 0..5 (5 = HOLD_VISION)
    'hold': ['h'],                 # v2: 1 = ESP menerima vel (hold)
    'ar': ['ar'],                  # v2: naik tiap tiba waypoint vision
}

MAX_OBS_POINTS = 8             # batas titik pada satu pesan `obs` (firmware VISION_OBS_MAX)


# ---------------------------------------------------------------------------------------------
# Parsing baris
# ---------------------------------------------------------------------------------------------
def parse_line(raw) -> Optional[dict]:
    """Baris serial -> dict, atau None bila bukan JSON objek (log '[NAV] ...' diabaikan)."""
    if isinstance(raw, (bytes, bytearray)):
        try:
            raw = bytes(raw).decode('utf-8', errors='ignore')
        except Exception:
            return None
    s = raw.strip()
    if not s or s[0] != '{':
        return None
    try:
        obj = json.loads(s)
    except ValueError:
        return None
    return obj if isinstance(obj, dict) else None


class LineSplitter:
    """Pemotong aliran byte menjadi baris. Baris lebih panjang dari max_len dibuang seluruhnya."""

    def __init__(self, max_len: int = MAX_LINE_BYTES):
        self.max_len = max_len
        self._buf = bytearray()
        self._overflow = False
        self.dropped = 0

    def feed(self, data: bytes) -> List[bytes]:
        out = []
        for b in data:
            if b == 0x0A:  # \n
                if self._overflow:
                    self.dropped += 1
                elif self._buf:
                    out.append(bytes(self._buf))
                self._buf.clear()
                self._overflow = False
            elif b == 0x0D:
                continue
            elif self._overflow:
                continue
            else:
                self._buf.append(b)
                if len(self._buf) > self.max_len:
                    self._buf.clear()
                    self._overflow = True
        return out


# ---------------------------------------------------------------------------------------------
# Pesan `o` (odometri 50 Hz)
# ---------------------------------------------------------------------------------------------
@dataclass
class OdomFw:
    seq: int
    ms: int
    x_cm: float
    y_cm: float
    yaw_deg: float
    vx_cms: float
    vy_cms: float
    w_dps: float
    gz_dps: float
    fl: int


def parse_odom(msg: dict) -> Optional[OdomFw]:
    """{"o":[seq,ms,x,y,yaw,vx,vy,w,gz,fl]} -> OdomFw atau None bila rusak."""
    o = msg.get('o')
    if not isinstance(o, list) or len(o) < 10:
        return None
    try:
        v = [float(t) for t in o[:10]]
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(t) for t in v):
        return None
    return OdomFw(int(v[0]), int(v[1]), v[2], v[3], v[4], v[5], v[6], v[7], v[8], int(v[9]))


def decode_flags(fl: int, bits: Optional[Dict[str, int]] = None,
                 terrain_shift: int = DEFAULT_TERRAIN_SHIFT,
                 terrain_mask: int = DEFAULT_TERRAIN_MASK) -> Dict[str, object]:
    bits = bits or DEFAULT_FLAG_BITS
    d = {name: bool((fl >> b) & 1) for name, b in bits.items()}
    d['terrain'] = (fl >> terrain_shift) & terrain_mask
    return d


# ---------------------------------------------------------------------------------------------
# Konversi frame/satuan (SATU-SATUNYA tempat)
# ---------------------------------------------------------------------------------------------
def fw_pose_to_ros(x_cm: float, y_cm: float, yaw_deg: float, yaw_sign: int = 1) -> Tuple[float, float, float]:
    """Pose dunia firmware (+x kanan, +y depan, cm, deg) -> ROS (+x depan, +y kiri, m, rad)."""
    return y_cm / 100.0, -x_cm / 100.0, yaw_sign * math.radians(yaw_deg)


def fw_vel_to_ros(vx_cms: float, vy_cms: float, w_dps: float, yaw_sign: int = 1) -> Tuple[float, float, float]:
    """Kecepatan badan firmware -> ROS (m/s, m/s, rad/s)."""
    return vy_cms / 100.0, -vx_cms / 100.0, yaw_sign * math.radians(w_dps)


def ros_vel_to_fw(vx: float, vy: float, w: float, yaw_sign: int = 1) -> Tuple[float, float, float]:
    """Twist ROS (m/s, m/s, rad/s) -> `vel` firmware (vx kanan+ cm/s, vy depan+ cm/s, w kiri+ deg/s)."""
    return -vy * 100.0, vx * 100.0, yaw_sign * math.degrees(w)


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Quaternion (x, y, z, w) dari yaw murni."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


# ---------------------------------------------------------------------------------------------
# Kovarians (R-R4: membesar saat slip / degraded / et rendah)
# ---------------------------------------------------------------------------------------------
@dataclass
class CovParams:
    pos_std_m: float = 0.02
    yaw_std_rad: float = 0.02
    vel_std_ms: float = 0.03
    w_std_rads: float = 0.03
    slip_factor: float = 10.0       # pengali std... diterapkan pada varians
    degraded_factor: float = 25.0
    stuck_factor: float = 25.0
    pose_jump_factor: float = 100.0
    et_low: float = 0.6             # di bawah ini, varians dinaikkan
    et_low_factor: float = 20.0
    unused_var: float = 1.0e6


def normalize_et(et) -> float:
    """et bisa 0..1 atau 0..100 -> 0..1. Tidak ada/invalid -> 1.0."""
    try:
        v = float(et)
    except (TypeError, ValueError):
        return 1.0
    if not math.isfinite(v):
        return 1.0
    if v > 1.5:
        v /= 100.0
    return min(1.0, max(0.0, v))


def cov_inflation(flags: Dict[str, object], et: float, p: CovParams) -> float:
    """Pengali varians gabungan. Selalu >= 1."""
    f = 1.0
    if flags.get('slip'):
        f *= p.slip_factor
    if flags.get('degraded'):
        f *= p.degraded_factor
    if flags.get('stuck'):
        f *= p.stuck_factor
    if flags.get('pose_jump'):
        f *= p.pose_jump_factor
    if et < p.et_low:
        # linear: et=et_low -> 1x, et=0 -> et_low_factor
        t = 1.0 - et / max(p.et_low, 1e-6)
        f *= 1.0 + (p.et_low_factor - 1.0) * t
    return f


def build_odom_covariance(flags: Dict[str, object], et: float, p: CovParams) -> Tuple[List[float], List[float]]:
    """Kembalikan (pose_cov36, twist_cov36) untuk nav_msgs/Odometry."""
    k = cov_inflation(flags, et, p)
    pose = [0.0] * 36
    twist = [0.0] * 36
    pv, yv = (p.pos_std_m ** 2) * k, (p.yaw_std_rad ** 2) * k
    tv, wv = (p.vel_std_ms ** 2) * k, (p.w_std_rads ** 2) * k
    for i, val in enumerate([pv, pv, p.unused_var, p.unused_var, p.unused_var, yv]):
        pose[i * 7] = val
    for i, val in enumerate([tv, tv, p.unused_var, p.unused_var, p.unused_var, wv]):
        twist[i * 7] = val
    return pose, twist


# ---------------------------------------------------------------------------------------------
# Sinkron waktu: stempel = waktu terima - estimasi latensi (dari `ms` dan `seq`)
# ---------------------------------------------------------------------------------------------
class ClockSync:
    """Memetakan `ms` ESP (uint32, milidetik) ke jam Pi.

    offset = min(recv - ms) pada jendela terakhir (sampel dengan tunda terkecil). Jitter tunda serial/USB
    lalu dibuang: stempel = ms + offset  = recv - (tunda_sampel - tunda_minimum).
    Menangani: wrap uint32 (49 hari) dan reboot ESP (ms mundur jauh) -> jendela direset.
    Juga menghitung pesan hilang dari celah `seq`.
    """

    def __init__(self, window: int = 500, base_latency_s: float = 0.0):
        self._win: deque = deque(maxlen=window)
        self._last_ms: Optional[int] = None
        self._wraps = 0
        self.base_latency_ns = int(base_latency_s * 1e9)
        self._last_seq: Optional[int] = None
        self.lost = 0
        self.resets = 0
        self.last_latency_s = 0.0

    def _unwrap(self, ms: int) -> int:
        if self._last_ms is not None:
            d = ms - self._last_ms
            if d < -(1 << 31):             # wrap uint32
                self._wraps += 1
            elif d < -2000:                # ESP reboot
                self._win.clear()
                self._wraps = 0
                self._last_seq = None
                self.resets += 1
        self._last_ms = ms
        return ms + (self._wraps << 32)

    def track_seq(self, seq: int) -> int:
        """Hitung pesan hilang. Mengembalikan jumlah hilang pada pesan ini."""
        gap = 0
        if self._last_seq is not None:
            d = (seq - self._last_seq) & 0xFFFFFFFF
            if 1 < d < (1 << 30):
                gap = d - 1
                self.lost += gap
        self._last_seq = seq
        return gap

    def stamp_ns(self, ms: int, recv_ns: int) -> int:
        u = self._unwrap(ms) * 1_000_000
        cand = recv_ns - u
        self._win.append(cand)
        off = min(self._win)
        stamp = u + off - self.base_latency_ns
        self.last_latency_s = max(0.0, (recv_ns - stamp) / 1e9)
        return stamp


# ---------------------------------------------------------------------------------------------
# Pesan `s` (status 10 Hz)
# ---------------------------------------------------------------------------------------------
@dataclass
class StatusFw:
    pv: Optional[int] = None
    ros_mode: bool = False
    safety_trip: bool = False
    safety_reason: str = ''
    gripper: Optional[bool] = None
    deny: int = 0
    us_cm: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    us_valid: List[bool] = field(default_factory=lambda: [False, False, False])
    overflow: int = 0
    encoder_trust: float = 1.0
    pose_valid: bool = True
    nav_phase: int = 0          # v2: 0..5
    wp_id: int = 0              # v2: 0 = tidak ada
    hold: bool = False          # v2: True = menerima vel
    arrival_seq: int = 0        # v2: naik tiap tiba waypoint vision


def _first(d: dict, names: List[str], default=None):
    for n in names:
        if n in d:
            return d[n]
    return default


def _int_in(v, lo: int, hi: int) -> int:
    """Bilangan bulat terbatas lo..hi; bukan angka / tidak terbatas -> lo."""
    if isinstance(v, bool):
        v = int(v)
    if not isinstance(v, (int, float)) or not math.isfinite(v):
        return lo
    return max(lo, min(hi, int(v)))


def parse_status(msg: dict, keys: Optional[Dict[str, List[str]]] = None) -> Optional[StatusFw]:
    """{"s":{...}} -> StatusFw. None bila bukan objek."""
    s = msg.get('s')
    if not isinstance(s, dict):
        return None
    k = dict(DEFAULT_STATUS_KEYS)
    if keys:
        k.update(keys)
    st = StatusFw()
    pv = _first(s, k['pv'])
    st.pv = int(pv) if isinstance(pv, (int, float)) else None
    rm = _first(s, k['ros'], False)
    st.ros_mode = bool(rm) if not isinstance(rm, str) else rm.lower() in ('ros', '1', 'true', 'on')
    trip = _first(s, k['trip'], 0)
    st.safety_trip = bool(trip)
    st.safety_reason = str(_first(s, k['trip_reason'], '') or '')
    g = _first(s, k['gripper'], None)
    st.gripper = None if g is None else bool(g)
    dn = _first(s, k['deny'], 0)
    if isinstance(dn, list) and dn:                    # firmware: "deny":[kode,seq]
        dn = dn[0]
    st.deny = int(dn) if isinstance(dn, (int, float)) else 0
    us = _first(s, k['us'], None)
    uv = _first(s, k['uv'], None)
    if isinstance(us, list) and len(us) >= 3:
        try:
            st.us_cm = [float(t) for t in us[:3]]
        except (TypeError, ValueError):
            pass
    if isinstance(uv, list) and len(uv) >= 3:
        st.us_valid = [bool(t) for t in uv[:3]]
    ofl = _first(s, k['ofl'], 0)
    st.overflow = int(ofl) if isinstance(ofl, (int, float)) else 0
    st.encoder_trust = normalize_et(_first(s, k['et'], 1.0))
    pl = _first(s, k['pose_lost'], None)
    if pl is not None:                                 # firmware melaporkan pose HILANG (pl=1)
        st.pose_valid = not bool(pl)
    else:
        st.pose_valid = bool(_first(s, k['pose_valid'], True))
    st.nav_phase = _int_in(_first(s, k['ph'], 0), 0, 5)
    st.wp_id = _int_in(_first(s, k['wp'], 0), 0, 255)
    st.hold = bool(_first(s, k['hold'], 0))
    st.arrival_seq = _int_in(_first(s, k['ar'], 0), 0, 0xFFFFFFFF)
    return st


def check_protocol_version(pv: Optional[int], expected: int = PROTOCOL_VERSION) -> Tuple[bool, str]:
    """(cocok, pesan jelas). pv None = belum diketahui (belum ada pesan `s`)."""
    if pv is None:
        return False, 'versi protokol (pv) belum diterima dari ESP32'
    if pv != expected:
        return False, (f'versi protokol tidak cocok: firmware pv={pv}, bridge mengharapkan pv={expected}. '
                       'Perbarui firmware atau parameter pv_expected; pesan ditolak.')
    return True, 'ok'


# ---------------------------------------------------------------------------------------------
# Perintah keluar
# ---------------------------------------------------------------------------------------------
@dataclass
class VelLimits:
    max_vx: float = 0.4        # m/s (sumbu x ROS)
    max_vy: float = 0.4
    max_lin: float = 0.4       # norma (vx, vy)
    max_w: float = 1.5         # rad/s


def clamp_twist(vx: float, vy: float, w: float, lim: VelLimits) -> Tuple[float, float, float]:
    """Clamp ke batas; NaN/inf -> 0. Firmware tetap meng-clamp ulang (S8)."""
    def fin(v):
        return v if math.isfinite(v) else 0.0
    vx, vy, w = fin(vx), fin(vy), fin(w)
    vx = max(-lim.max_vx, min(lim.max_vx, vx))
    vy = max(-lim.max_vy, min(lim.max_vy, vy))
    n = math.hypot(vx, vy)
    if n > lim.max_lin > 0:
        vx, vy = vx * lim.max_lin / n, vy * lim.max_lin / n
    w = max(-lim.max_w, min(lim.max_w, w))
    return vx, vy, w


def encode_cmd(cmd: str, **kw) -> bytes:
    d = {'cmd': cmd}
    d.update(kw)
    return (json.dumps(d, separators=(',', ':')) + '\n').encode()


def encode_vel(vx_cms: float, vy_cms: float, w_dps: float, ap: int = 0) -> bytes:
    return encode_cmd('vel', vx=round(vx_cms, 2), vy=round(vy_cms, 2), w=round(w_dps, 2), ap=int(ap))


def ros_obstacle_to_fw(x_fwd_m: float, y_left_m: float, radius_m: float, conf: float = 1.0) -> Optional[List[float]]:
    """VisionObstacle (base_link, m: x depan+, y kiri+) -> titik `obs` firmware [x_fw, y_fw, r, conf] (cm: x kanan+, y depan+).
    None bila ada nilai tak terbatas."""
    vals = (x_fwd_m, y_left_m, radius_m, conf)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in vals):
        return None
    return [round(-100.0 * y_left_m, 1), round(100.0 * x_fwd_m, 1), round(max(0.0, 100.0 * radius_m), 1),
            round(min(1.0, max(0.0, conf)), 2)]


def encode_obs(points_fw: List[List[float]]) -> bytes:
    """Set obstacle (MENGGANTI set lama). Maks MAX_OBS_POINTS (terdekat dulu); [] mengosongkan."""
    pts = [p for p in points_fw if len(p) >= 3 and all(math.isfinite(v) for v in p)]
    pts.sort(key=lambda p: math.hypot(p[0], p[1]))
    return encode_cmd('obs', pts=[list(p) for p in pts[:MAX_OBS_POINTS]])


def encode_route_go(route: int) -> bytes:
    """Mulai rute 0..3 (A-D). Di luar rentang -> ValueError."""
    if isinstance(route, bool) or not isinstance(route, int) or not 0 <= route <= 3:
        raise ValueError(f'route harus 0..3, dapat {route!r}')
    return encode_cmd('route_go', r=route)


def encode_release() -> bytes:
    return encode_cmd('release')


class ObsBuffer:
    """Set obstacle terbaru dari /vision/obstacles untuk dikirim sebagai `obs` 10 Hz.

    payload(now): bytes bila ada set segar (<= timeout_s); sekali `obs` kosong setelah set menjadi basi
    (membersihkan firmware lebih cepat dari timeout 500 ms-nya); None bila tidak ada yang perlu dikirim."""

    def __init__(self, timeout_s: float = 0.5):
        self.timeout_s = timeout_s
        self._pts: List[List[float]] = []
        self._t: Optional[float] = None
        self._cleared = True

    def set(self, points_fw: List[List[float]], now_s: float) -> None:
        self._pts = [p for p in points_fw if p is not None]
        self._t = now_s
        self._cleared = False

    def payload(self, now_s: float) -> Optional[bytes]:
        if self._t is not None and (now_s - self._t) <= self.timeout_s:
            return encode_obs(self._pts)
        if not self._cleared:
            self._cleared = True
            self._pts = []
            return encode_obs([])
        return None


class CmdVelGate:
    """Menyimpan /cmd_vel terakhir. current() dipanggil timer >= 20 Hz; hasilnya nol bila /cmd_vel
    berhenti lebih dari timeout_s (R-R3/R-R14)."""

    def __init__(self, limits: VelLimits, timeout_s: float = 0.3, yaw_sign: int = 1):
        self.limits = limits
        self.timeout_s = timeout_s
        self.yaw_sign = yaw_sign
        self._cmd = (0.0, 0.0, 0.0)
        self._t: Optional[float] = None

    def set_cmd(self, vx: float, vy: float, w: float, now_s: float) -> None:
        self._cmd = clamp_twist(vx, vy, w, self.limits)
        self._t = now_s

    def zero(self) -> None:
        self._cmd = (0.0, 0.0, 0.0)
        self._t = None

    def is_fresh(self, now_s: float) -> bool:
        return self._t is not None and (now_s - self._t) <= self.timeout_s

    def current(self, now_s: float) -> Tuple[float, float, float]:
        """Kembalikan (vx_cms, vy_cms, w_dps) frame firmware."""
        if not self.is_fresh(now_s):
            return 0.0, 0.0, 0.0
        return ros_vel_to_fw(*self._cmd, yaw_sign=self.yaw_sign)


# ---------------------------------------------------------------------------------------------
# Uji putar 360 derajat untuk yaw_sign
# ---------------------------------------------------------------------------------------------
def unwrap_total(yaws: List[float]) -> float:
    """Total perubahan yaw (rad) dengan unwrap."""
    tot = 0.0
    for a, b in zip(yaws[:-1], yaws[1:]):
        d = (b - a + math.pi) % (2 * math.pi) - math.pi
        tot += d
    return tot


def analyze_spin(yaws: List[float], commanded_sign: int, tol_rad: float = math.radians(25)) -> Tuple[bool, str]:
    """Setelah robot DIPERINTAH berputar CCW (commanded_sign=+1) dan operator memastikan fisiknya CCW,
    total yaw odom harus ~ +2*pi. Bila ~ -2*pi -> yaw_sign salah."""
    if len(yaws) < 2:
        return False, 'sampel yaw kurang'
    tot = unwrap_total(yaws) * commanded_sign
    if abs(tot - 2 * math.pi) <= tol_rad:
        return True, f'yaw_sign benar (total {math.degrees(tot):.0f} deg)'
    if abs(tot + 2 * math.pi) <= tol_rad:
        return False, f'yaw_sign TERBALIK: set yaw_sign = -(nilai sekarang) (total {math.degrees(tot):.0f} deg)'
    return False, f'total putaran {math.degrees(tot):.0f} deg, bukan 360: putaran belum lengkap atau skala yaw salah'
