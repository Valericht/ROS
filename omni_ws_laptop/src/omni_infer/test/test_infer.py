"""Tes tanpa ROS untuk inti omni_infer: detektor/pose/pelacak (box_core) dan konfigurasi."""
import math
import os

import numpy as np
import yaml

from omni_infer import box_core as B
from omni_infer import camera_model as C


def test_class_names():
    assert B.CLASS_NAMES == ['earth_box', 'sky_box']


def test_letterbox_shape():
    img = np.zeros((480, 640, 3), np.uint8)
    blob, s, px, py = B.letterbox(img, 320)
    assert blob.shape == (1, 3, 320, 320)
    assert blob.dtype == np.float32
    assert 0.0 <= blob.min() and blob.max() <= 1.0
    assert s > 0


def test_decode_yolo_empty():
    out = np.zeros((1, 6, 10), np.float32)     # 4 box + 2 kelas, semua conf 0
    dets = B.decode_yolo(out, 0.5, 0.5, 1.0, 0, 0, (640, 480), nc=2)
    assert dets == []


def test_tracker_stability():
    tr = B.Tracker(min_stable=3, max_missed=5, iou_thr=0.3, conf_thr=0.5)
    d = B.Det(10, 10, 60, 60, 0.9, 0)
    for _ in range(3):
        tr.update([d])
    assert len(tr.stable()) == 1


def test_estimate_pose_identity():
    K = np.array([[500.0, 0, 320.0], [0, 500.0, 240.0], [0, 0, 1.0]])
    T = np.eye(4)
    T[:3, 3] = [0.0, 0.0, 0.0]
    # kotak 0.2 m di depan kamera (z=1 m optik), muka 10x10 cm menghadap kamera
    fx, fy, cx, cy, Z, hw, hh = 500.0, 500.0, 320.0, 240.0, 1.0, 0.05, 0.05
    corners = np.array([
        [cx - fx * hw / Z, cy - fy * hh / Z],
        [cx + fx * hw / Z, cy - fy * hh / Z],
        [cx + fx * hw / Z, cy + fy * hh / Z],
        [cx - fx * hw / Z, cy + fy * hh / Z],
    ], np.float32)
    pose = C and B.estimate_pose(corners, 0.10, 0.10, K, T)
    assert pose is not None
    assert abs(pose.z - 1.0) < 0.05


def test_config_loads():
    here = os.path.dirname(__file__)
    cfg = os.path.join(here, '..', 'config', 'infer.yaml')
    doc = yaml.safe_load(open(cfg))['omni_infer']['ros__parameters']
    for key in ('base_frame', 'model_path', 'input_size', 'conf_threshold', 'box_size_cm', 'stable_frames'):
        assert key in doc
    assert doc['base_frame'] == 'base_link'
