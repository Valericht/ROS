"""R-R7: matematika lokalisasi AprilTag. Tanpa rclpy/tf2 (numpy saja) supaya bisa diuji.

Konvensi kerangka tag (apriltag_ros): z keluar dari muka tag, x ke kanan, y ke bawah (tag dilihat
dari depan). Pose tag di `map` dari tag_map.yaml: posisi + `facing_yaw_deg` (arah normal muka tag,
untuk tag tegak di dinding) atau `rpy_deg` lengkap.
"""
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np


def rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rot_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def make_T(R: np.ndarray, t) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t, dtype=float)
    return T


def inv_T(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def quat_to_R(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_of(R: np.ndarray) -> float:
    return math.atan2(R[1, 0], R[0, 0])


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def tag_pose_in_map(entry: dict) -> np.ndarray:
    """Entri tag_map.yaml -> T_map_tag (4x4).

    Tag tegak di dinding: {x,y,z,facing_yaw_deg}; tag rebah/miring: {x,y,z,rpy_deg:[r,p,y]} (kerangka tag
    terhadap map)."""
    t = [float(entry['x']), float(entry['y']), float(entry.get('z', 0.0))]
    if 'rpy_deg' in entry:
        r, p, y = (math.radians(float(v)) for v in entry['rpy_deg'])
        return make_T(rot_rpy(r, p, y), t)
    f = math.radians(float(entry['facing_yaw_deg']))
    z_axis = np.array([math.cos(f), math.sin(f), 0.0])      # normal keluar muka
    y_axis = np.array([0.0, 0.0, -1.0])                    # y tag ke bawah
    x_axis = np.cross(y_axis, z_axis)
    return make_T(np.column_stack([x_axis, y_axis, z_axis]), t)


@dataclass
class TagFilterParams:
    max_tag_range: float = 2.5          # m
    min_tag_range: float = 0.15
    max_view_angle_deg: float = 60.0    # sudut antara sinar pandang dan normal tag (terlalu miring -> tolak)
    min_decision_margin: float = 30.0
    max_hamming: int = 0
    max_pose_z_err: float = 0.15        # |z robot hasil hitung| (robot di lantai) harus kecil
    max_tilt_deg: float = 15.0          # roll/pitch robot hasil hitung
    sigma_xy0: float = 0.01             # m
    sigma_xy_k: float = 0.01            # m per m^2  -> sigma = s0 + k*d^2
    sigma_yaw0: float = math.radians(1.0)
    sigma_yaw_k: float = math.radians(1.0)   # rad per m^2
    oblique_gain: float = 1.0           # penambah sigma bila miring (1 + gain * (sudut/max)^2)


@dataclass
class TagResult:
    ok: bool
    reason: str = ''
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    cov: Optional[List[float]] = None   # 6x6 baris-utama (x,y,z,roll,pitch,yaw)
    dist: float = 0.0
    view_angle_deg: float = 0.0


def robot_pose_from_tag(T_cam_tag: np.ndarray, T_base_cam: np.ndarray, T_map_tag: np.ndarray,
                        p: TagFilterParams, decision_margin: Optional[float] = None,
                        hamming: Optional[int] = None) -> TagResult:
    """T_map_base = T_map_tag * inv(T_cam_tag) * inv(T_base_cam)  (T_base_cam = ekstrinsik kamera di base_link).

    T_cam_tag: pose tag di kerangka optik kamera (dari apriltag_ros)."""
    if hamming is not None and hamming > p.max_hamming:
        return TagResult(False, f'hamming {hamming} > {p.max_hamming} (deteksi ambigu)')
    if decision_margin is not None and decision_margin < p.min_decision_margin:
        return TagResult(False, f'decision_margin {decision_margin:.1f} < {p.min_decision_margin} (ambigu)')
    t = T_cam_tag[:3, 3]
    dist = float(np.linalg.norm(t))
    if dist > p.max_tag_range:
        return TagResult(False, f'terlalu jauh {dist:.2f} m > {p.max_tag_range} m', dist=dist)
    if dist < p.min_tag_range:
        return TagResult(False, f'terlalu dekat {dist:.2f} m', dist=dist)
    # sudut pandang: sinar kamera->tag vs normal tag (sumbu z tag di kerangka kamera)
    ray = t / dist
    normal = T_cam_tag[:3, 2]
    cosang = float(np.clip(-np.dot(ray, normal), -1.0, 1.0))   # normal menghadap kamera => -ray.normal > 0
    view = math.degrees(math.acos(cosang))
    if view > p.max_view_angle_deg:
        return TagResult(False, f'terlalu miring {view:.0f} deg > {p.max_view_angle_deg}', dist=dist, view_angle_deg=view)
    T_map_base = T_map_tag @ inv_T(T_cam_tag) @ inv_T(T_base_cam)
    R = T_map_base[:3, :3]
    pos = T_map_base[:3, 3]
    # kewarasan: robot di lantai & tidak miring
    tilt = math.degrees(math.acos(float(np.clip(R[2, 2], -1.0, 1.0))))
    if abs(pos[2]) > p.max_pose_z_err or tilt > p.max_tilt_deg:
        return TagResult(False, f'pose tak masuk akal (z={pos[2]:.2f} m, miring {tilt:.0f} deg): ekstrinsik/tag_map salah?',
                         dist=dist, view_angle_deg=view)
    obl = 1.0 + p.oblique_gain * (view / max(p.max_view_angle_deg, 1e-6)) ** 2
    sxy = (p.sigma_xy0 + p.sigma_xy_k * dist ** 2) * obl
    syaw = (p.sigma_yaw0 + p.sigma_yaw_k * dist ** 2) * obl
    cov = [0.0] * 36
    for i, v in enumerate([sxy ** 2, sxy ** 2, 1e6, 1e6, 1e6, syaw ** 2]):
        cov[i * 7] = v
    return TagResult(True, 'ok', float(pos[0]), float(pos[1]), yaw_of(R), cov, dist, view)


def compose_cam_tag(T_map_base: np.ndarray, T_base_cam: np.ndarray, T_map_tag: np.ndarray) -> np.ndarray:
    """Sintesis (untuk uji/sim): pose tag di kerangka kamera bila robot di T_map_base."""
    return inv_T(T_map_base @ T_base_cam) @ T_map_tag


def optical_from_link() -> np.ndarray:
    """Rotasi kerangka optik kamera (z maju, x kanan, y bawah) relatif camera_link (x maju, y kiri, z atas)."""
    return rot_rpy(-math.pi / 2, 0.0, -math.pi / 2)


def coverage_gaps(route: List[Tuple[float, float]], tags: Dict[int, dict], max_range: float,
                  max_view_deg: float, step: float = 0.05) -> List[Tuple[float, float, float]]:
    """Aturan penempatan tag (R-R7): sepanjang rute minimal satu tag harus 'terlihat' (dalam jarak, dan
    titik rute berada di sisi muka tag dalam kerucut max_view_deg). Mengembalikan daftar celah
    (mulai_s, akhir_s, panjang_m) sepanjang rute. Pemeriksaan geometri 2D saja (tanpa oklusi/FOV kamera)."""
    pts: List[Tuple[float, float, float]] = []
    s = 0.0
    for (x0, y0), (x1, y1) in zip(route[:-1], route[1:]):
        L = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(L / step))
        for i in range(n):
            f = i / n
            pts.append((x0 + f * (x1 - x0), y0 + f * (y1 - y0), s + f * L))
        s += L
    pts.append((route[-1][0], route[-1][1], s))
    tag_xyf = []
    for e in tags.values():
        f = math.radians(float(e.get('facing_yaw_deg', 0.0)))
        tag_xyf.append((float(e['x']), float(e['y']), f))
    gaps: List[Tuple[float, float, float]] = []
    start = None
    for (x, y, sv) in pts:
        seen = False
        for (tx, ty, f) in tag_xyf:
            dx, dy = x - tx, y - ty
            d = math.hypot(dx, dy)
            if d > max_range:
                continue
            if d < 1e-6:
                seen = True
                break
            ang = math.degrees(math.acos(max(-1.0, min(1.0, (dx * math.cos(f) + dy * math.sin(f)) / d))))
            if ang <= max_view_deg:
                seen = True
                break
        if not seen and start is None:
            start = sv
        if seen and start is not None:
            gaps.append((start, sv, sv - start))
            start = None
    if start is not None:
        gaps.append((start, pts[-1][2], pts[-1][2] - start))
    return gaps
