import math
import os
import sys

import cv2
import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)
from omni_vision import calibration as CAL  # noqa: E402
from omni_vision import camera_model as C  # noqa: E402


def _board_image(cols=9, rows=6, sq=60):
    w, h = (cols + 1) * sq, (rows + 1) * sq
    img = np.full((h, w), 255, np.uint8)
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                img[r * sq:(r + 1) * sq, c * sq:(c + 1) * sq] = 0
    return img, sq


def test_calibration_recovers_intrinsics_with_low_rms(tmp_path):
    cols, rows, square = 9, 6, 0.025
    board, sq = _board_image(cols, rows)
    K = np.array([[520.0, 0, 320.0], [0, 520.0, 240.0], [0, 0, 1.0]])
    rng = np.random.default_rng(1)
    paths = []
    # papan bidang (m): sudut luar di (-square, -square)..; piksel papan = (x/square+1)*sq
    for i in range(14):
        rv = np.array([rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5), rng.uniform(-0.3, 0.3)])
        tv = np.array([rng.uniform(-0.05, 0.05), rng.uniform(-0.03, 0.03), rng.uniform(0.35, 0.6)])
        R, _ = cv2.Rodrigues(rv)
        # homografi dari piksel papan ke citra
        S = np.array([[square / sq, 0, -square], [0, square / sq, -square], [0, 0, 1.0]])   # px papan -> (x,y,1) m
        Hm = K @ np.column_stack([R[:, 0], R[:, 1], tv])
        H = Hm @ S
        img = cv2.warpPerspective(board, H, (640, 480), borderValue=200)
        p = tmp_path / f'b{i}.png'
        cv2.imwrite(str(p), img)
        paths.append(str(p))
    intr, D, rms, n = CAL.calibrate(paths, cols, rows, square)
    assert n >= 8
    assert rms < 0.5                                            # kriteria PRD R-R6
    assert intr.fx == pytest.approx(520.0, rel=0.05)


def test_extrinsics_roundtrip_and_verification():
    ext = C.Extrinsics(x=0.12, y=0.01, z=0.17, roll_deg=1.0, pitch_deg=18.0, yaw_deg=2.0)
    T_bo = ext.T_base_optical()
    back = CAL.T_to_extrinsics(T_bo)
    for a, b in zip((ext.x, ext.y, ext.z, ext.roll_deg, ext.pitch_deg, ext.yaw_deg),
                    (back.x, back.y, back.z, back.roll_deg, back.pitch_deg, back.yaw_deg)):
        assert a == pytest.approx(b, abs=1e-6)
    # tag di 0.50 m depan, tinggi 0.05 m, menghadap robot -> T_base_tag
    T_base_tag = C.make_T(C.rot_rpy(0, 0, math.pi) @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]]).T, [0.5, 0, 0.05])
    T_cam_tag = C.inv_T(T_bo) @ T_base_tag
    est = CAL.extrinsics_from_tag(T_cam_tag, T_base_tag)
    assert np.allclose(est, T_bo, atol=1e-9)
    d, err = CAL.verify_extrinsics(T_cam_tag, T_bo, 0.5)
    assert abs(err) < 1e-9


def test_apriltag_frames_match_tag_map_and_localizer():
    at = yaml.safe_load(open(os.path.join(PKG, 'config', 'apriltag.yaml')))['apriltag']['ros__parameters']
    tm = yaml.safe_load(open(os.path.join(os.path.dirname(PKG), 'omni_localization', 'config', 'tag_map.yaml')))
    loc = yaml.safe_load(open(os.path.join(os.path.dirname(PKG), 'omni_localization', 'config', 'localization.yaml')))
    fmt = loc['tag_localizer']['ros__parameters']['tag_frame_format']
    assert sorted(at['tag']['ids']) == sorted(tm['tags'].keys())
    assert at['tag']['frames'] == [fmt.format(id=i) for i in at['tag']['ids']]
    assert at['family'].replace('36h11', 'tag36h11') == tm['tag_family']


def test_vision_prd_budgets():
    v = yaml.safe_load(open(os.path.join(PKG, 'config', 'vision.yaml')))
    fs, bd = v['floor_seg']['ros__parameters'], v['box_detector']['ros__parameters']
    assert fs['max_rate_hz'] >= 10 and fs['range_min'] == 0.3 and fs['range_max'] == 2.0 and fs['unseen_is_obstacle']
    assert bd['input_size'] == 320 and bd['max_fps'] >= 8 and bd['stable_frames'] >= 2
