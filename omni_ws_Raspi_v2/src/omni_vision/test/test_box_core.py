import math
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from omni_vision import box_core as B  # noqa: E402
from omni_vision import camera_model as C  # noqa: E402

INTR = C.Intrinsics(500.0, 500.0, 320.0, 240.0, 640, 480)
EXT = C.Extrinsics(x=0.10, z=0.15, pitch_deg=15.0)
T = EXT.T_base_optical()
FACE = (0.10, 0.10)   # CONTOH: ukuran muka kotak (TODO(lapangan))


def render_face(cx, cy, yaw_n, zc=0.05, size=FACE):
    """Muka kotak persegi dengan pusat (cx,cy,zc) di base_link, normal keluar mengarah yaw_n. Kembalikan citra + sudut."""
    hw, hh = size[0] / 2, size[1] / 2
    n = np.array([math.cos(yaw_n), math.sin(yaw_n), 0.0])
    right = np.array([-math.sin(yaw_n), math.cos(yaw_n), 0.0])   # 'kanan' pengamat yang menghadap muka
    # pengamat melihat dari sisi n: kanan citra = n x up ... pilih sehingga urutan TL,TR,BR,BL tepat
    up = np.array([0, 0, 1.0])
    c = np.array([cx, cy, zc])
    pts3 = [c - right * hw + up * hh, c + right * hw + up * hh, c + right * hw - up * hh, c - right * hw - up * hh]
    px = [C.ground_to_pixel(p[0], p[1], INTR, T, z=p[2]) for p in pts3]
    img = np.full((480, 640, 3), 90, np.uint8)
    cv2.fillConvexPoly(img, np.array(px, np.float32).round().astype(np.int32), (20, 200, 250))
    cv2.polylines(img, [np.array(px, np.float32).round().astype(np.int32)], True, (10, 10, 10), 2)
    return img, np.array(px, np.float32)


@pytest.mark.parametrize('dist', [0.30, 0.45, 0.6])   # muka 0.10 m pada jarak < 0.3 m keluar dari bidang pandang
@pytest.mark.parametrize('yaw_off_deg', [0.0, 10.0, -15.0])
def test_pose_accuracy_in_working_range(dist, yaw_off_deg):
    # muka menghadap robot (normal ke arah -x base), diputar yaw_off
    yaw_n = math.pi + math.radians(yaw_off_deg)
    img, corners = render_face(dist, 0.03, yaw_n)
    xs, ys = corners[:, 0], corners[:, 1]
    d = B.Det(xs.min(), ys.min(), xs.max(), ys.max(), 0.9, 0)
    q, refined = B.refine_quad(img, d)
    assert refined
    pose = B.estimate_pose(q, FACE[0], FACE[1], INTR.K, T)
    assert pose is not None
    assert abs(pose.x - dist) <= 0.02 and abs(pose.y - 0.03) <= 0.02
    assert abs(math.degrees(math.atan2(math.sin(pose.yaw - yaw_n), math.cos(pose.yaw - yaw_n)))) <= 3.0


def test_bbox_fallback_gives_distance_but_flag():
    img, corners = render_face(0.4, 0.0, math.pi)
    img[:] = 90                                               # tak ada kontur -> fallback
    xs, ys = corners[:, 0], corners[:, 1]
    d = B.Det(xs.min(), ys.min(), xs.max(), ys.max(), 0.9, 0)
    q, refined = B.refine_quad(img, d)
    assert not refined
    pose = B.estimate_pose(q, FACE[0], FACE[1], INTR.K, T)
    assert abs(pose.x - 0.4) <= 0.03


def test_decode_yolo_and_nms():
    size, nc = 320, 2
    N = 8
    out = np.zeros((1, 4 + nc, N), np.float32)
    # dua kotak sama persis kelas 0 (NMS ambil satu), satu kelas 1, satu di bawah ambang
    out[0, :, 0] = [160, 160, 80, 80, 0.9, 0.05]
    out[0, :, 1] = [162, 161, 80, 80, 0.8, 0.05]
    out[0, :, 2] = [60, 100, 40, 40, 0.1, 0.7]
    out[0, :, 3] = [250, 250, 20, 20, 0.2, 0.1]
    blob, s, px, py = B.letterbox(np.zeros((480, 640, 3), np.uint8), size)
    dets = B.decode_yolo(out, 0.4, 0.5, s, px, py, (640, 480), nc=2)
    assert [d.cls for d in dets] == [0, 1] and len(dets) == 2
    d0 = dets[0]
    # kotak pusat (160,160) dengan s=0.5, pad y=(320-240)/2=40 -> asli cx=320, cy=240
    assert (d0.x1 + d0.x2) / 2 == pytest.approx(320, abs=1) and (d0.y1 + d0.y2) / 2 == pytest.approx(240, abs=1)
    out_t = np.transpose(out, (0, 2, 1))                      # bentuk (1,N,4+nc) juga diterima
    assert len(B.decode_yolo(out_t, 0.4, 0.5, s, px, py, (640, 480), nc=2)) == 2


def test_tracker_stability_and_ids():
    t = B.Tracker(min_stable=3, max_missed=2, iou_thr=0.3, conf_thr=0.5)
    det = lambda x, c=0.9, k=0: B.Det(x, 100, x + 50, 150, c, k)  # noqa: E731
    for i in range(2):
        t.update([det(100 + i)])
        assert t.stable() == []                                 # belum 3 bingkai
    t.update([det(102)])
    st = t.stable()
    assert len(st) == 1 and st[0].id == 1
    t.update([det(103, c=0.3)])                                 # di bawah ambang -> dianggap hilang
    assert t.stable() == []
    t.update([det(104)])                                        # hits dihitung ulang dari 0 -> perlu 3 lagi
    assert t.stable() == []
    for _ in range(4):
        t.update([])
    assert t.tracks == {}                                       # track dihapus setelah max_missed
    # dua kelas dipisah
    t2 = B.Tracker(min_stable=1)
    t2.update([det(10, k=0), det(300, k=1)])
    assert {tr.cls for tr in t2.stable()} == {0, 1}


def test_pose_median_smoothing_rejects_outlier():
    tr = B.Track(1, 0, (0, 0, 1, 1), 0.9)
    for x in (0.40, 0.41, 0.90, 0.40, 0.39):
        tr.poses.append(B.BoxPose(x, 0, 0, math.pi, x, 0.1))
    assert tr.smoothed_pose().x == pytest.approx(0.40, abs=0.011)
