"""R-R6: kalibrasi kamera (papan catur) dan verifikasi ekstrinsik dengan tag. Tanpa ROS.

Pakai: ros2 run omni_vision calibrate_camera <folder_gambar> --cols 9 --rows 6 --square 0.025 --out camera_info.yaml
Penerimaan PRD: galat reproyeksi < 0.5 piksel."""
import argparse
import glob
import math
import os
from typing import List, Tuple

import cv2
import numpy as np

from .camera_model import Extrinsics, Intrinsics, inv_T, rot_rpy, save_camera_info_yaml


def calibrate(image_paths: List[str], cols: int = 9, rows: int = 6, square_m: float = 0.025):
    """cols x rows = jumlah SUDUT DALAM papan. Mengembalikan (Intrinsics, D, rms_px, jumlah_gambar_dipakai)."""
    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_m
    objpoints, imgpoints, size = [], [], None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4)
    for p in image_paths:
        img = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        if img is None:
            continue
        size = (img.shape[1], img.shape[0])
        ok, corners = cv2.findChessboardCorners(img, (cols, rows), cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not ok:
            continue
        corners = cv2.cornerSubPix(img, corners, (11, 11), (-1, -1), crit)
        objpoints.append(objp)
        imgpoints.append(corners)
    if len(objpoints) < 8:
        raise RuntimeError(f'papan hanya terdeteksi di {len(objpoints)} gambar (butuh >= 8, ideal 15-25 dengan sudut beragam)')
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, size, None, None)
    # galat reproyeksi RMS dihitung ulang sendiri (piksel)
    tot, n = 0.0, 0
    for op, ip, rv, tv in zip(objpoints, imgpoints, rvecs, tvecs):
        proj, _ = cv2.projectPoints(op, rv, tv, K, D)
        tot += float(np.sum((proj.reshape(-1, 2) - ip.reshape(-1, 2)) ** 2))
        n += len(op)
    rms_px = math.sqrt(tot / n)
    return Intrinsics.from_K(K, size[0], size[1]), D, rms_px, len(objpoints)


def extrinsics_from_tag(T_cam_tag: np.ndarray, T_base_tag: np.ndarray) -> np.ndarray:
    """Tag diletakkan pada pose KNOWN di base_link (T_base_tag, diukur dengan penggaris). Dengan T_cam_tag dari
    deteksi, ekstrinsik T_base_cam = T_base_tag * inv(T_cam_tag). Kembalikan 4x4 (kerangka optik)."""
    return T_base_tag @ inv_T(T_cam_tag)


def T_to_extrinsics(T_base_optical: np.ndarray) -> Extrinsics:
    """Ubah T_base_optical menjadi parameter camera_link (x,y,z,roll,pitch,yaw) untuk robot.yaml."""
    from .camera_model import R_LINK_OPTICAL
    Rl = T_base_optical[:3, :3] @ R_LINK_OPTICAL.T
    pitch = -math.asin(max(-1.0, min(1.0, Rl[2, 0])))
    roll = math.atan2(Rl[2, 1], Rl[2, 2])
    yaw = math.atan2(Rl[1, 0], Rl[0, 0])
    t = T_base_optical[:3, 3]
    return Extrinsics(float(t[0]), float(t[1]), float(t[2]), math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


def verify_extrinsics(T_cam_tag: np.ndarray, T_base_optical: np.ndarray, expected_dist_m: float) -> Tuple[float, float]:
    """Jarak tanah tag dari base_link menurut ekstrinsik vs jarak terukur. Mengembalikan (jarak_hitung, galat)."""
    p = (T_base_optical @ T_cam_tag)[:3, 3]
    d = math.hypot(p[0], p[1])
    return d, d - expected_dist_m


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('folder')
    ap.add_argument('--cols', type=int, default=9)
    ap.add_argument('--rows', type=int, default=6)
    ap.add_argument('--square', type=float, default=0.025)
    ap.add_argument('--out', default='camera_info.yaml')
    ap.add_argument('--max-rms', type=float, default=0.5)
    a = ap.parse_args(argv)
    paths = sorted(sum((glob.glob(os.path.join(a.folder, e)) for e in ('*.jpg', '*.png', '*.jpeg')), []))
    intr, D, rms, n = calibrate(paths, a.cols, a.rows, a.square)
    save_camera_info_yaml(a.out, intr, D, rms=rms)
    ok = rms < a.max_rms
    print(f'{n} gambar dipakai; galat reproyeksi RMS = {rms:.3f} px -> {"LULUS" if ok else "GAGAL (> %.2f px)" % a.max_rms}')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
