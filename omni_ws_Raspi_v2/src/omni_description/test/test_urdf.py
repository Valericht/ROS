"""R-R2: TF lengkap dan sudut/posisi sesuai konversi frame."""
import math
import os
import sys
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
xacro = pytest.importorskip('xacro')


def _urdf(extra=None):
    mappings = {k: str(v) for k, v in (extra or {}).items()}
    return ET.fromstring(xacro.process_file(os.path.join(PKG, 'urdf', 'omni3x.urdf.xacro'), mappings=mappings).toxml())


def _joints(root):
    out = {}
    for j in root.findall('joint'):
        o = j.find('origin')
        xyz = [float(v) for v in o.get('xyz', '0 0 0').split()]
        rpy = [float(v) for v in o.get('rpy', '0 0 0').split()]
        out[j.get('name')] = (j.find('parent').get('link'), j.find('child').get('link'), xyz, rpy)
    return out


def test_frames_complete():
    root = _urdf()
    links = {l.get('name') for l in root.findall('link')}
    assert {'base_link', 'camera_link', 'camera_optical_frame', 'us_front', 'us_left', 'us_right'} <= links
    # setiap link selain base_link punya tepat satu parent -> pohon TF utuh
    children = [c for (_, c, _, _) in _joints(root).values()]
    assert len(children) == len(set(children))
    assert set(children) == links - {'base_link'}


def test_ultrasonic_yaw_conversion():
    j = _joints(_urdf())
    assert j['us_front_joint'][3][2] == pytest.approx(0.0)
    assert j['us_left_joint'][3][2] == pytest.approx(math.pi / 2)
    assert j['us_right_joint'][3][2] == pytest.approx(-math.pi / 2)
    assert j['us_front_joint'][2][0] == pytest.approx(0.12)  # di depan (+x ROS)
    assert j['us_left_joint'][2][1] == pytest.approx(0.12)   # kiri (+y ROS)


def test_wheel_angles_fw_to_ros():
    # fw 90/210/330 -> ROS 0/120/240 deg pada radius 0.12
    j = _joints(_urdf())
    for name, deg in (('wheel_0_joint', 0), ('wheel_1_joint', 120), ('wheel_2_joint', 240)):
        x, y, _ = j[name][2]
        assert math.hypot(x, y) == pytest.approx(0.12, abs=1e-6)
        assert math.degrees(math.atan2(y, x)) % 360 == pytest.approx(deg, abs=1e-4)


def test_camera_params_override():
    j = _joints(_urdf({'cam_x': 0.2, 'cam_pitch_deg': 30}))
    assert j['camera_joint'][2][0] == pytest.approx(0.2)
    assert j['camera_joint'][3][1] == pytest.approx(math.radians(30))
