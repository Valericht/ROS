import math
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from omni_vision import camera_model as C  # noqa: E402
from omni_vision import floor_seg_core as F  # noqa: E402

INTR = C.Intrinsics(250.0, 250.0, 160.0, 120.0, 320, 240)
EXT = C.Extrinsics(x=0.10, z=0.15, pitch_deg=15.0)
T = EXT.T_base_optical()


def make_floor(seed=0):
    rng = np.random.default_rng(seed)
    img = np.zeros((240, 320, 3), np.uint8)
    img[:] = (110, 130, 150)                      # BGR lantai
    img = np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
    return img


def ground_patch(img, x0, x1, y0, y1, color=None, scale=None, height_m=0.0):
    """Gambar poligon tanah [x0,x1]x[y0,y1] (base_link), opsional dinding tegak setinggi height_m."""
    pts = [C.ground_to_pixel(x, y, INTR, T) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
    poly = np.array(pts, np.int32)
    if color is not None:
        cv2.fillConvexPoly(img, poly, color)
    if scale is not None:
        reg = np.zeros(img.shape[:2], np.uint8)
        cv2.fillConvexPoly(reg, poly, 1)
        img[reg == 1] = (img[reg == 1] * scale).astype(np.uint8)
    if height_m > 0:                               # muka depan kotak (tegak) dari tepi dekat
        near = [C.ground_to_pixel(x0, y, INTR, T) for y in (y0, y1)]
        top = [C.ground_to_pixel(x0, y, INTR, T, z=height_m) for y in (y0, y1)]
        cv2.fillConvexPoly(img, np.array([near[0], near[1], top[1], top[0]], np.int32), color)
    return img


def scan(img, params=None, **kw):
    p = params or F.FloorSegParams()
    model = F.FloorModel(p)
    m = F.floor_mask(img, model, p)
    return F.build_scan(m, INTR, T, p, **kw), p


def test_ground_projection_roundtrip():
    for x, y in ((0.5, 0.0), (1.0, 0.3), (0.8, -0.2)):
        u, v = C.ground_to_pixel(x, y, INTR, T)
        gx, gy, ok = C.pixels_to_ground(np.array([u]), np.array([v]), INTR, T)
        assert ok[0] and gx[0] == pytest.approx(x, abs=1e-6) and gy[0] == pytest.approx(y, abs=1e-6)
    # kiri ROS (+y) -> piksel di kiri (u lebih kecil)
    assert C.ground_to_pixel(1.0, 0.3, INTR, T)[0] < INTR.cx


def test_clear_floor_has_no_obstacle():
    ranges, _ = scan(make_floor())
    assert np.isinf(ranges).all()


def test_box_detected_at_right_range():
    img = make_floor()
    ground_patch(img, 1.0, 1.15, -0.12, 0.12, color=(30, 30, 200), height_m=0.15)   # kotak merah di 1,0 m
    ranges, p = scan(img)
    mid = int(round((0.0 - p.angle_min) / p.angle_inc))
    assert abs(ranges[mid] - 1.0) < 0.12, ranges[mid - 3: mid + 4]
    # bin jauh dari kotak (misal +/-0.6 rad) bebas
    assert np.isinf(ranges[int(round((0.6 - p.angle_min) / p.angle_inc))])


def test_shadow_is_not_obstacle():
    img = make_floor()
    ground_patch(img, 0.8, 1.4, -0.3, 0.3, scale=0.6)         # bayangan: lebih gelap, kromatis sama
    ranges, _ = scan(img)
    assert np.isinf(ranges).all()


def test_floor_color_adapts():
    img = make_floor()
    img[:] = (img * np.array([0.9, 1.0, 1.1])).astype(np.uint8)   # lantai agak berbeda
    p = F.FloorSegParams()
    model = F.FloorModel(p)
    for _ in range(3):
        m = F.floor_mask(img, model, p)
    assert m[150:230, 80:240].mean() > 0.97


def test_object_in_roi_does_not_poison_model():
    p = F.FloorSegParams()
    model = F.FloorModel(p)
    F.floor_mask(make_floor(), model, p)
    mean0 = model.mean.copy()
    img = make_floor()
    img[190:235, 100:220] = (30, 30, 200)                         # benda menutupi ROI
    F.floor_mask(img, model, p)
    assert np.allclose(model.mean, mean0, atol=1.0)               # model tidak teradaptasi ke benda


def test_unseen_area_is_obstacle_when_camera_steep():
    ext = C.Extrinsics(x=0.10, z=0.15, pitch_deg=45.0)            # kamera menunduk tajam: jarak terlihat terbatas
    T2 = ext.T_base_optical()
    p = F.FloorSegParams()
    model = F.FloorModel(p)
    img = make_floor()
    m = F.floor_mask(img, model, p)
    r = F.build_scan(m, INTR, T2, p)
    assert np.isfinite(r).any() and np.nanmin(r[np.isfinite(r)]) < p.range_max
    p2 = F.FloorSegParams(unseen_is_obstacle=False)
    assert np.isinf(F.build_scan(m, INTR, T2, p2)).all()


def test_ignore_columns_masks_target_box():
    img = make_floor()
    ground_patch(img, 0.7, 0.85, -0.1, 0.1, color=(30, 30, 200), height_m=0.15)
    p = F.FloorSegParams()
    r, _ = scan(img)
    assert np.isfinite(r).any()
    u0 = C.ground_to_pixel(0.7, 0.1, INTR, T)[0] - 4
    u1 = C.ground_to_pixel(0.7, -0.1, INTR, T)[0] + 4
    r2, _ = scan(img, ignore_cols=[(int(u0), int(u1))])
    assert np.isinf(r2).all()


def test_camera_info_yaml_roundtrip(tmp_path):
    f = tmp_path / 'c.yaml'
    C.save_camera_info_yaml(str(f), INTR, [0.1, -0.05, 0, 0, 0], rms=0.3)
    i2, d2 = C.load_camera_info_yaml(str(f))
    assert i2.fx == INTR.fx and i2.width == 320 and list(d2)[:2] == [0.1, -0.05]


# ---- v2: scan -> obstacle untuk /vision/obstacles ----
def _ranges(entries, p=None):
    p = p or F.FloorSegParams()
    n = int(round((p.angle_max - p.angle_min) / p.angle_inc)) + 1
    r = np.full(n, np.inf, dtype=np.float32)
    for i, v in entries.items():
        r[i] = v
    return r, p


def test_scan_to_obstacles_empty_and_far_dropped():
    r, p = _ranges({})
    assert F.scan_to_obstacles(r, p, F.ObstacleParams()) == []
    r, p = _ranges({40: 1.5, 41: 1.5, 42: 1.5})                         # di atas max_range_m
    assert F.scan_to_obstacles(r, p, F.ObstacleParams()) == []


def test_scan_to_obstacles_cluster_position_and_frame():
    p = F.FloorSegParams()
    mid = int(round(-p.angle_min / p.angle_inc))                        # bin sudut 0 = tepat depan
    r, _ = _ranges({mid - 1: 0.40, mid: 0.40, mid + 1: 0.40}, p)
    obs = F.scan_to_obstacles(r, p, F.ObstacleParams())
    assert len(obs) == 1
    x, y, rad, conf = obs[0]
    assert x == pytest.approx(0.40, abs=0.01) and abs(y) < 0.01          # base_link: x depan+, y kiri+
    assert rad >= 0.04 and 0 < conf <= 1.0
    # sudut positif (kiri, CCW) -> y positif
    left = mid + 15
    r, _ = _ranges({left: 0.5, left + 1: 0.5}, p)
    (x, y, rad, conf), = F.scan_to_obstacles(r, p, F.ObstacleParams())
    assert y > 0.05 and x > 0.3


def test_scan_to_obstacles_splits_on_range_gap_filters_noise_and_caps():
    p = F.FloorSegParams()
    r, _ = _ranges({10: 0.30, 11: 0.31, 12: 0.60, 13: 0.61}, p)         # loncat 0.29 m -> dua kelompok
    obs = F.scan_to_obstacles(r, p, F.ObstacleParams())
    assert len(obs) == 2 and np.hypot(obs[0][0], obs[0][1]) < np.hypot(obs[1][0], obs[1][1])
    r, _ = _ranges({20: 0.4}, p)                                        # satu bin = derau
    assert F.scan_to_obstacles(r, p, F.ObstacleParams()) == []
    many = {i: 0.5 for i in range(0, 90, 3) for _ in (0,)}              # 30 bin terpisah satu-satu -> derau semua
    assert F.scan_to_obstacles(_ranges(many, p)[0], p, F.ObstacleParams()) == []
    pairs = {}
    for k in range(12):
        pairs[k * 6] = 0.5
        pairs[k * 6 + 1] = 0.5
    assert len(F.scan_to_obstacles(_ranges(pairs, p)[0], p, F.ObstacleParams(max_points=8))) == 8
