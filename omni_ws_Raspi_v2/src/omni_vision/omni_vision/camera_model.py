"""R-R6: model kamera, ekstrinsik, proyeksi piksel <-> tanah. Tanpa ROS (numpy + cv2 + yaml)."""
import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np
import yaml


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
    out = np.eye(4)
    out[:3, :3] = T[:3, :3].T
    out[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return out


# rotasi kerangka optik (z maju, x kanan, y bawah) terhadap camera_link (x maju, y kiri, z atas); sama dengan URDF
R_LINK_OPTICAL = rot_rpy(-math.pi / 2, 0.0, -math.pi / 2)


@dataclass
class Extrinsics:
    """Pose camera_link di base_link. pitch positif = menunduk (sama dengan URDF omni_description)."""
    x: float = 0.10
    y: float = 0.0
    z: float = 0.15
    roll_deg: float = 0.0
    pitch_deg: float = 15.0
    yaw_deg: float = 0.0

    def T_base_link(self) -> np.ndarray:
        R = rot_rpy(math.radians(self.roll_deg), math.radians(self.pitch_deg), math.radians(self.yaw_deg))
        return make_T(R, [self.x, self.y, self.z])

    def T_base_optical(self) -> np.ndarray:
        return self.T_base_link() @ make_T(R_LINK_OPTICAL, [0, 0, 0])


@dataclass
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @property
    def K(self) -> np.ndarray:
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.0]])

    def scaled(self, sx: float, sy: Optional[float] = None) -> 'Intrinsics':
        sy = sx if sy is None else sy
        return Intrinsics(self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy,
                          int(round(self.width * sx)), int(round(self.height * sy)))

    @staticmethod
    def from_K(K, width: int, height: int) -> 'Intrinsics':
        K = np.asarray(K, dtype=float).reshape(3, 3)
        return Intrinsics(K[0, 0], K[1, 1], K[0, 2], K[1, 2], int(width), int(height))


def pixels_to_ground(us, vs, intr: Intrinsics, T_base_optical: np.ndarray):
    """Piksel (citra terektifikasi) -> titik tanah (x, y) di base_link. Mengembalikan (x, y, valid) array.
    valid=False bila sinar tidak memotong tanah (di atas cakrawala)."""
    us, vs = np.asarray(us, dtype=float), np.asarray(vs, dtype=float)
    d = np.stack([(us - intr.cx) / intr.fx, (vs - intr.cy) / intr.fy, np.ones_like(us)], axis=-1)   # (...,3)
    R, p = T_base_optical[:3, :3], T_base_optical[:3, 3]
    r = d @ R.T
    with np.errstate(divide='ignore', invalid='ignore'):
        t = -p[2] / r[..., 2]
    valid = (r[..., 2] < -1e-6) & np.isfinite(t) & (t > 0)
    x = np.where(valid, p[0] + t * r[..., 0], np.nan)
    y = np.where(valid, p[1] + t * r[..., 1], np.nan)
    return x, y, valid


def ground_to_pixel(x: float, y: float, intr: Intrinsics, T_base_optical: np.ndarray, z: float = 0.0):
    """Titik (x, y, z) di base_link -> piksel (u, v) atau None bila di belakang kamera."""
    Pc = inv_T(T_base_optical) @ np.array([x, y, z, 1.0])
    if Pc[2] <= 1e-6:
        return None
    return intr.fx * Pc[0] / Pc[2] + intr.cx, intr.fy * Pc[1] / Pc[2] + intr.cy


def horizon_row(intr: Intrinsics, T_base_optical: np.ndarray) -> float:
    """Baris citra tempat cakrawala (elevasi 0) berada. (Dapat di luar citra.)"""
    R = T_base_optical[:3, :3]
    # sinar horizontal maju di base_link = (1,0,0) -> ke kerangka optik
    ray = R.T @ np.array([1.0, 0.0, 0.0])
    if ray[2] <= 1e-9:
        return -math.inf
    return intr.fy * ray[1] / ray[2] + intr.cy


def load_camera_info_yaml(path: str):
    """Format camera_info (ost.yaml/camera_calibration_parsers). Mengembalikan (Intrinsics, D ndarray)."""
    d = yaml.safe_load(open(path))
    K = np.array(d['camera_matrix']['data'], dtype=float).reshape(3, 3)
    D = np.array(d['distortion_coefficients']['data'], dtype=float)
    return Intrinsics.from_K(K, d['image_width'], d['image_height']), D


def save_camera_info_yaml(path: str, intr: Intrinsics, D, name: str = 'camera', rms: Optional[float] = None) -> None:
    D = list(map(float, np.asarray(D).ravel()))
    K = intr.K
    P = [intr.fx, 0.0, intr.cx, 0.0, 0.0, intr.fy, intr.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    doc = {'image_width': intr.width, 'image_height': intr.height, 'camera_name': name,
           'camera_matrix': {'rows': 3, 'cols': 3, 'data': [float(v) for v in K.ravel()]},
           'distortion_model': 'plumb_bob',
           'distortion_coefficients': {'rows': 1, 'cols': len(D), 'data': D},
           'rectification_matrix': {'rows': 3, 'cols': 3, 'data': [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]},
           'projection_matrix': {'rows': 3, 'cols': 4, 'data': P}}
    if rms is not None:
        doc['reprojection_rms_px'] = float(rms)
    with open(path, 'w') as f:
        yaml.safe_dump(doc, f, sort_keys=False)


def T_from_tf_parts(t, q) -> np.ndarray:
    """Terjemahan (x,y,z) + quaternion (x,y,z,w) -> matriks 4x4."""
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    R = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return make_T(R, t)
