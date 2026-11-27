"""R-R9: segmentasi lantai -> pseudo-LaserScan (kamera mono, D3). Tanpa ROS.

Ide: warna lantai diadaptasi dari area tepat di depan robot (ROI bawah-tengah). Piksel yang tidak mirip
lantai = halangan. Kontak halangan dengan lantai diproyeksikan ke tanah memakai ekstrinsik (asumsi lantai
datar dan kamera tetap). Perbandingan memakai kromatisitas (Lab a,b) dengan toleransi terang-gelap lebar
supaya bayangan (hanya lebih gelap) tidak dianggap halangan. Area yang tidak terlihat dianggap halangan.
"""
import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import cv2
import numpy as np

from .camera_model import Intrinsics, horizon_row, pixels_to_ground


@dataclass
class FloorSegParams:
    roi_rows: Tuple[float, float] = (0.80, 0.97)      # pecahan tinggi citra
    roi_cols: Tuple[float, float] = (0.30, 0.70)      # pecahan lebar citra
    alpha: float = 0.05                               # laju adaptasi (EMA)
    max_roi_std: float = 14.0                         # ROI terlalu beragam (ada benda) -> jangan adaptasi
    max_roi_shift: float = 4.0                        # ROI menyimpang jauh dari model -> kemungkinan halangan
    reseed_after: int = 90                            # bingkai berturut-turut ditolak -> pasang ulang model
    chroma_k: float = 3.2                             # ambang jarak Mahalanobis (a,b)
    min_chroma_std: float = 3.0                       # lantai terlalu seragam -> kunci std minimum
    dark_tol: float = 90.0                            # toleransi lebih gelap (bayangan), satuan L Lab uint8
    bright_tol: float = 55.0                          # toleransi lebih terang (sorotan)
    morph_kernel: int = 5
    col_step: int = 4
    min_obstacle_run: int = 6                         # tinggi minimal non-lantai (piksel, di skala proses)
    range_min: float = 0.3
    range_max: float = 2.0
    angle_min: float = -0.8
    angle_max: float = 0.8
    angle_inc: float = math.radians(1.0)
    unseen_is_obstacle: bool = True                   # R-R9: area tidak terlihat = halangan
    horizon_margin_px: int = 3


class FloorModel:
    """Model warna lantai adaptif (Lab)."""

    def __init__(self, p: FloorSegParams):
        self.p = p
        self.mean: Optional[np.ndarray] = None        # (3,) L,a,b
        self.cov_ab: Optional[np.ndarray] = None      # (2,2)
        self.std_L: float = 10.0
        self.rejected = 0
        self.seeded = False

    def _roi(self, lab: np.ndarray) -> np.ndarray:
        h, w = lab.shape[:2]
        r0, r1 = int(h * self.p.roi_rows[0]), int(h * self.p.roi_rows[1])
        c0, c1 = int(w * self.p.roi_cols[0]), int(w * self.p.roi_cols[1])
        return lab[r0:r1, c0:c1].reshape(-1, 3).astype(np.float32)

    def _maha_ab(self, ab: np.ndarray) -> np.ndarray:
        cov = self.cov_ab + np.eye(2) * (self.p.min_chroma_std ** 2)
        inv = np.linalg.inv(cov)
        d = ab - self.mean[1:3]
        return np.sqrt(np.einsum('...i,ij,...j->...', d, inv, d))

    def update(self, lab: np.ndarray) -> bool:
        """Adaptasi dari ROI. Mengembalikan True bila model diperbarui."""
        px = self._roi(lab)
        if px.size == 0:
            return False
        m = px.mean(axis=0)
        cov = np.cov(px[:, 1:3].T) if px.shape[0] > 3 else np.eye(2) * 4.0
        std = math.sqrt(max(np.trace(cov) / 2.0, 0.0))
        if not self.seeded:
            self.mean, self.cov_ab, self.std_L = m.copy(), cov, float(px[:, 0].std())
            self.seeded = True
            return True
        shift = float(self._maha_ab(m[1:3][None, :])[0])
        ok = std <= self.p.max_roi_std and shift <= self.p.max_roi_shift
        if not ok:
            self.rejected += 1
            if self.rejected >= self.p.reseed_after and std <= self.p.max_roi_std:
                self.mean, self.cov_ab, self.std_L = m.copy(), cov, float(px[:, 0].std())
                self.rejected = 0
                return True
            return False
        a = self.p.alpha
        self.mean = (1 - a) * self.mean + a * m
        self.cov_ab = (1 - a) * self.cov_ab + a * cov
        self.std_L = (1 - a) * self.std_L + a * float(px[:, 0].std())
        self.rejected = 0
        return True

    def mask(self, lab: np.ndarray) -> np.ndarray:
        """True = lantai."""
        lab = lab.astype(np.float32)
        dab = self._maha_ab(lab[..., 1:3])
        dL = lab[..., 0] - self.mean[0]
        l_ok = np.where(dL < 0, -dL <= self.p.dark_tol, dL <= self.p.bright_tol)
        return (dab <= self.p.chroma_k) & l_ok


def floor_mask(bgr: np.ndarray, model: FloorModel, p: FloorSegParams, adapt: bool = True) -> np.ndarray:
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
    if adapt or not model.seeded:
        model.update(lab)
    m = model.mask(lab).astype(np.uint8)
    k = cv2.getStructuringElement(cv2.MORPH_RECT, (p.morph_kernel, p.morph_kernel))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)      # buang bintik non-lantai/lantai kecil
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    return m.astype(bool)


def build_scan(mask: np.ndarray, intr: Intrinsics, T_base_optical: np.ndarray, p: FloorSegParams,
               ignore_cols: Optional[List[Tuple[int, int]]] = None) -> np.ndarray:
    """mask (True = lantai, ukuran = intr.height x intr.width) -> ranges (N,) dengan inf = tidak ada halangan.

    ignore_cols: daftar (u0, u1) kolom yang dikecualikan (mis. kotak target saat pendekatan akhir)."""
    h, w = mask.shape
    nbins = int(round((p.angle_max - p.angle_min) / p.angle_inc)) + 1
    ranges = np.full(nbins, np.inf, dtype=np.float32)
    nf = (~mask).astype(np.uint8)
    run = max(1, p.min_obstacle_run)
    # ob[v] = nf[v] & ... & nf[v-run+1]  (jangkar di bawah kernel)
    ob = cv2.erode(nf, np.ones((run, 1), np.uint8), anchor=(0, run - 1), borderType=cv2.BORDER_CONSTANT, borderValue=0)
    hz = horizon_row(intr, T_base_optical)
    top_row = int(max(0, math.ceil(hz) + p.horizon_margin_px)) if math.isfinite(hz) else 0
    top_row = min(top_row, h - 1)

    cols = np.arange(0, w, p.col_step)
    if ignore_cols:
        keep = np.ones(len(cols), dtype=bool)
        for (u0, u1) in ignore_cols:
            keep &= ~((cols >= u0) & (cols <= u1))
        cols = cols[keep]
    if cols.size == 0:
        return ranges

    colob = ob[:, cols].astype(bool)                       # (h, ncols)
    has = colob.any(axis=0)
    # baris kontak = indeks terbesar (paling bawah) yang True
    v_contact = h - 1 - np.argmax(colob[::-1, :], axis=0)

    # kolom tanpa halangan: titik terjauh yang terlihat = baris puncak (di bawah cakrawala)
    v_far = np.full(cols.shape, top_row, dtype=float)
    v_used = np.where(has, v_contact, v_far)

    gx, gy, valid = pixels_to_ground(cols.astype(float) + 0.0, v_used + 0.5, intr, T_base_optical)
    rng = np.hypot(gx, gy)
    ang = np.arctan2(gy, gx)

    for i in range(cols.size):
        if has[i]:
            if not valid[i]:
                continue                                    # kontak di atas cakrawala: bukan benda di lantai
            r = float(rng[i])
        else:
            if not p.unseen_is_obstacle or not valid[i]:
                continue
            # lantai terlihat sampai baris puncak; bila baris itu masih di bawah cakrawala, jarak tampaknya
            # terbatas dan sisanya tidak terlihat -> dianggap halangan di batas visibilitas (R-R9).
            r = float(rng[i])
        if not np.isfinite(r) or r > p.range_max:
            continue
        r = max(r, p.range_min)
        b = int(round((ang[i] - p.angle_min) / p.angle_inc))
        if 0 <= b < nbins and r < ranges[b]:
            ranges[b] = r
    return ranges


@dataclass
class ObstacleParams:
    """Parameter pengelompokan scan -> titik obstacle untuk `/vision/obstacles` (dikirim ESP sebagai `obs`)."""
    max_range_m: float = 0.8          # hanya obstacle dekat yang berguna bagi hindar ESP (cm); jauh dibuang
    gap_m: float = 0.12               # selisih jarak antar bin bertetangga yang memutus kelompok
    min_bins: int = 2                 # kelompok lebih kecil dianggap derau
    min_radius_m: float = 0.04
    max_points: int = 8               # firmware VISION_OBS_MAX
    conf_bins: int = 8                # jumlah bin yang memberi confidence 1.0


def scan_to_obstacles(ranges: np.ndarray, p: FloorSegParams, op: ObstacleParams) -> List[Tuple[float, float, float, float]]:
    """ranges (inf = tidak ada) -> [(x_depan_m, y_kiri_m, radius_m, confidence)], terdekat dulu, maks op.max_points.

    Bin bertetangga dengan selisih jarak <= gap_m satu kelompok. Titik = pusat kelompok, radius = sebaran terjauh dari pusat
    (minimal min_radius_m). Tanpa ROS."""
    n = len(ranges)
    clusters: List[List[int]] = []
    cur: List[int] = []
    for i in range(n):
        r = float(ranges[i])
        if not math.isfinite(r) or r > op.max_range_m:
            if cur:
                clusters.append(cur)
                cur = []
            continue
        if cur and abs(r - float(ranges[cur[-1]])) > op.gap_m:
            clusters.append(cur)
            cur = []
        cur.append(i)
    if cur:
        clusters.append(cur)
    out: List[Tuple[float, float, float, float]] = []
    for c in clusters:
        if len(c) < op.min_bins:
            continue
        pts = np.array([(float(ranges[i]) * math.cos(p.angle_min + i * p.angle_inc),
                         float(ranges[i]) * math.sin(p.angle_min + i * p.angle_inc)) for i in c])
        cx, cy = pts.mean(axis=0)
        rad = max(op.min_radius_m, float(np.max(np.hypot(pts[:, 0] - cx, pts[:, 1] - cy))))
        conf = min(1.0, len(c) / max(1, op.conf_bins))
        out.append((float(cx), float(cy), rad, conf))
    out.sort(key=lambda o: math.hypot(o[0], o[1]))
    return out[:op.max_points]
