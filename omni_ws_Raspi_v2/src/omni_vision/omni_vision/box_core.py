"""R-R10/R-R11: detektor kotak Earth/Sky, estimasi pose (solvePnP), pelacak kestabilan. Tanpa ROS."""
import math
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional, Tuple

import cv2
import numpy as np

CLASS_NAMES = ['earth_box', 'sky_box']      # ID kelas gabungan (R-R10): earth_box=0, sky_box=1


@dataclass
class Det:
    x1: float
    y1: float
    x2: float
    y2: float
    conf: float
    cls: int

    @property
    def w(self): return self.x2 - self.x1
    @property
    def h(self): return self.y2 - self.y1
    @property
    def box(self): return (self.x1, self.y1, self.x2, self.y2)


def iou(a, b) -> float:
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


# ------------------------------------------------------------------ detektor
def letterbox(bgr: np.ndarray, size: int = 320):
    """Ubah ukuran dengan menjaga rasio + padding abu-abu. Mengembalikan (blob NCHW float32 RGB 0..1, scale, padx, pady)."""
    h, w = bgr.shape[:2]
    s = size / max(h, w)
    nw, nh = int(round(w * s)), int(round(h * s))
    resized = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((size, size, 3), 114, np.uint8)
    px, py = (size - nw) // 2, (size - nh) // 2
    canvas[py:py + nh, px:px + nw] = resized
    blob = canvas[:, :, ::-1].astype(np.float32).transpose(2, 0, 1)[None] / 255.0
    return np.ascontiguousarray(blob), s, px, py


def decode_yolo(out: np.ndarray, conf_thr: float, iou_thr: float, scale: float, padx: int, pady: int,
                orig_wh: Tuple[int, int], nc: int = 2) -> List[Det]:
    """Keluaran YOLOv8 (1, 4+nc, N) atau (1, N, 4+nc) -> deteksi di koordinat citra asli (NMS per kelas)."""
    o = np.asarray(out)
    o = o.reshape(o.shape[-2], o.shape[-1]) if o.ndim == 3 else o
    if o.shape[0] < o.shape[1]:          # (4+nc, N) -> (N, 4+nc)
        o = o.T
    boxes, scores, clss = o[:, :4], o[:, 4:4 + nc], None
    clss = scores.argmax(axis=1)
    conf = scores.max(axis=1)
    keep = conf >= conf_thr
    boxes, conf, clss = boxes[keep], conf[keep], clss[keep]
    if boxes.shape[0] == 0:
        return []
    cx, cy, w, h = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    x1 = (cx - w / 2 - padx) / scale
    y1 = (cy - h / 2 - pady) / scale
    x2 = (cx + w / 2 - padx) / scale
    y2 = (cy + h / 2 - pady) / scale
    W, H = orig_wh
    x1, x2 = np.clip(x1, 0, W), np.clip(x2, 0, W)
    y1, y2 = np.clip(y1, 0, H), np.clip(y2, 0, H)
    dets: List[Det] = []
    for c in np.unique(clss):
        idx = np.where(clss == c)[0]
        rects = [[float(x1[i]), float(y1[i]), float(x2[i] - x1[i]), float(y2[i] - y1[i])] for i in idx]
        sel = cv2.dnn.NMSBoxes(rects, [float(conf[i]) for i in idx], conf_thr, iou_thr)
        for k in np.array(sel).reshape(-1):
            i = idx[int(k)]
            dets.append(Det(float(x1[i]), float(y1[i]), float(x2[i]), float(y2[i]), float(conf[i]), int(c)))
    dets.sort(key=lambda d: -d.conf)
    return dets


class OnnxDetector:
    """Backend cv2.dnn (ONNX). Ekspor: yolo export format=onnx imgsz=320."""

    def __init__(self, path: str, size: int = 320, conf: float = 0.4, iou_thr: float = 0.5, nc: int = 2):
        self.net = cv2.dnn.readNetFromONNX(path)
        self.size, self.conf, self.iou, self.nc = size, conf, iou_thr, nc

    def detect(self, bgr: np.ndarray) -> List[Det]:
        blob, s, px, py = letterbox(bgr, self.size)
        self.net.setInput(blob)
        out = self.net.forward()
        return decode_yolo(out, self.conf, self.iou, s, px, py, (bgr.shape[1], bgr.shape[0]), self.nc)


class NcnnDetector:
    """Backend NCNN (pustaka python `ncnn`). Nama blob default ekspor Ultralytics: in0 / out0. BELUM diuji di Pi."""

    def __init__(self, param: str, model: str, size: int = 320, conf: float = 0.4, iou_thr: float = 0.5,
                 nc: int = 2, threads: int = 4, in_name: str = 'in0', out_name: str = 'out0'):
        import ncnn  # noqa: lazy
        self.ncnn = ncnn
        self.net = ncnn.Net()
        self.net.opt.num_threads = threads
        self.net.load_param(param)
        self.net.load_model(model)
        self.size, self.conf, self.iou, self.nc = size, conf, iou_thr, nc
        self.in_name, self.out_name = in_name, out_name

    def detect(self, bgr: np.ndarray) -> List[Det]:
        blob, s, px, py = letterbox(bgr, self.size)
        with self.net.create_extractor() as ex:
            ex.input(self.in_name, self.ncnn.Mat(blob[0]).clone())
            _, mat = ex.extract(self.out_name)
            out = np.array(mat)
        return decode_yolo(out[None], self.conf, self.iou, s, px, py, (bgr.shape[1], bgr.shape[0]), self.nc)


# ------------------------------------------------------------------ pose
def order_quad(pts: np.ndarray) -> np.ndarray:
    """4 titik -> urutan TL, TR, BR, BL."""
    pts = np.asarray(pts, dtype=np.float32).reshape(4, 2)
    s, d = pts.sum(axis=1), np.diff(pts, axis=1).ravel()
    return np.array([pts[np.argmin(s)], pts[np.argmin(d)], pts[np.argmax(s)], pts[np.argmax(d)]], dtype=np.float32)


def bbox_corners(d: Det) -> np.ndarray:
    return np.array([[d.x1, d.y1], [d.x2, d.y1], [d.x2, d.y2], [d.x1, d.y2]], dtype=np.float32)


def refine_quad(bgr: np.ndarray, d: Det, min_area_frac: float = 0.35, eps_frac: float = 0.04) -> Tuple[np.ndarray, bool]:
    """Cari kuadrilateral muka kotak di dalam bbox (kontur terbesar -> approxPolyDP 4 titik).
    Mengembalikan (sudut TL,TR,BR,BL di koordinat citra, refined). Gagal -> sudut bbox (yaw tak terukur)."""
    H, W = bgr.shape[:2]
    pad = 0.05
    x1, y1 = max(0, int(d.x1 - pad * d.w)), max(0, int(d.y1 - pad * d.h))
    x2, y2 = min(W, int(d.x2 + pad * d.w)), min(H, int(d.y2 + pad * d.h))
    roi = bgr[y1:y2, x1:x2]
    if roi.size == 0:
        return bbox_corners(d), False
    g = cv2.GaussianBlur(cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY), (3, 3), 0)
    e = cv2.dilate(cv2.Canny(g, 40, 120), np.ones((3, 3), np.uint8))
    cnts, _ = cv2.findContours(e, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in cnts:
        a = cv2.contourArea(c)
        if a >= min_area_frac * d.w * d.h and (best is None or a > best[0]):
            best = (a, c)
    if best is None:
        return bbox_corners(d), False
    # kontur dari tepi yang didilatasi 1 px membesar ~1 px keluar -> isi lalu erosi 1 px untuk meniadakan bias
    filled = np.zeros(e.shape, np.uint8)
    cv2.drawContours(filled, [best[1]], -1, 255, cv2.FILLED)
    filled = cv2.erode(filled, np.ones((3, 3), np.uint8))
    c2, _ = cv2.findContours(filled, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not c2:
        return bbox_corners(d), False
    hull = cv2.convexHull(max(c2, key=cv2.contourArea))
    approx = cv2.approxPolyDP(hull, eps_frac * cv2.arcLength(hull, True), True)
    if len(approx) != 4:
        return bbox_corners(d), False
    q = order_quad(approx.reshape(4, 2)) + np.array([x1, y1], dtype=np.float32)
    return q, True


@dataclass
class BoxPose:
    x: float          # base_link, m (depan)
    y: float          # kiri
    z: float
    yaw: float        # arah normal muka KELUAR (ke robot) di base_link
    dist: float
    reproj_px: float


def estimate_pose(corners_px: np.ndarray, face_w_m: float, face_h_m: float, K: np.ndarray,
                  T_base_optical: np.ndarray, dist_coeffs=None) -> Optional[BoxPose]:
    """solvePnP (IPPE, planar) dari 4 sudut muka kotak. Kerangka objek: x kanan, y bawah, z masuk."""
    hw, hh = face_w_m / 2.0, face_h_m / 2.0
    obj = np.array([[-hw, -hh, 0], [hw, -hh, 0], [hw, hh, 0], [-hw, hh, 0]], dtype=np.float32)
    img = np.asarray(corners_px, dtype=np.float32).reshape(4, 1, 2)
    dc = np.zeros((4, 1)) if dist_coeffs is None else dist_coeffs
    try:
        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, img, K.astype(np.float64), dc, flags=cv2.SOLVEPNP_IPPE)
    except cv2.error:
        return None
    if n == 0:
        return None
    Rb = T_base_optical[:3, :3]
    pb = T_base_optical[:3, 3]
    cands = []
    for rv, tv, er in zip(rvecs, tvecs, np.array(errs).ravel()):
        R, _ = cv2.Rodrigues(rv)
        t = tv.ravel()
        if t[2] <= 0:
            continue
        n_cam = -R[:, 2]                                   # normal keluar (menghadap kamera)
        facing = float(np.dot(n_cam, -t / np.linalg.norm(t)))
        n_base = Rb @ n_cam
        center = Rb @ t + pb
        cands.append((facing > 0, abs(n_base[2]), float(er), center, n_base))
    if not cands:
        return None
    # utamakan yang menghadap kamera dan hampir tegak (normal horizontal), lalu galat reproyeksi terkecil
    cands.sort(key=lambda c: (not c[0], c[1] > 0.5, c[2]))
    _, _, er, c, nb = cands[0]
    yaw = math.atan2(nb[1], nb[0])
    return BoxPose(float(c[0]), float(c[1]), float(c[2]), yaw, float(math.hypot(c[0], c[1])), float(er))


# ------------------------------------------------------------------ pelacak
@dataclass
class Track:
    id: int
    cls: int
    box: Tuple[float, float, float, float]
    conf: float
    hits: int = 1              # bingkai TERDETEKSI berturut-turut
    missed: int = 0
    poses: Deque[BoxPose] = field(default_factory=lambda: deque(maxlen=5))

    def smoothed_pose(self) -> Optional[BoxPose]:
        if not self.poses:
            return None
        ps = list(self.poses)
        med = lambda v: float(np.median(v))  # noqa: E731
        ys = [p.yaw for p in ps]
        yaw = math.atan2(med([math.sin(a) for a in ys]), med([math.cos(a) for a in ys]))
        return BoxPose(med([p.x for p in ps]), med([p.y for p in ps]), med([p.z for p in ps]), yaw,
                       med([p.dist for p in ps]), med([p.reproj_px for p in ps]))


class Tracker:
    """Pelacak IoU sederhana + filter kestabilan N bingkai berturut-turut + ambang kepercayaan."""

    def __init__(self, min_stable: int = 3, max_missed: int = 5, iou_thr: float = 0.3, conf_thr: float = 0.5):
        self.min_stable, self.max_missed, self.iou_thr, self.conf_thr = min_stable, max_missed, iou_thr, conf_thr
        self.tracks: Dict[int, Track] = {}
        self._next = 1

    def update(self, dets: List[Det]) -> List[Tuple[Track, Det]]:
        """Kembalikan pasangan (track, deteksi) bingkai ini. Deteksi di bawah conf_thr diabaikan."""
        dets = [d for d in dets if d.conf >= self.conf_thr]
        pairs, used = [], set()
        for tr in sorted(self.tracks.values(), key=lambda t: -t.conf):
            best, bi = None, 0.0
            for j, d in enumerate(dets):
                if j in used or d.cls != tr.cls:
                    continue
                v = iou(tr.box, d.box)
                if v > bi:
                    best, bi = j, v
            if best is not None and bi >= self.iou_thr:
                d = dets[best]
                used.add(best)
                tr.box, tr.conf, tr.hits, tr.missed = d.box, d.conf, tr.hits + 1, 0
                pairs.append((tr, d))
            else:
                tr.missed += 1
                tr.hits = 0                        # berturut-turut terputus
        for j, d in enumerate(dets):
            if j in used:
                continue
            tr = Track(self._next, d.cls, d.box, d.conf)
            self.tracks[self._next] = tr
            self._next += 1
            pairs.append((tr, d))
        for tid in [i for i, t in self.tracks.items() if t.missed > self.max_missed]:
            del self.tracks[tid]
        return pairs

    def stable(self) -> List[Track]:
        return [t for t in self.tracks.values() if t.hits >= self.min_stable and t.missed == 0]
