import math
import os
import sys

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)
from omni_localization import tag_math as M  # noqa: E402


def T_base_cam(x=0.10, z=0.15, pitch_deg=15.0):
    link = M.make_T(M.rot_rpy(0, math.radians(pitch_deg), 0), [x, 0, z])
    opt = M.make_T(M.optical_from_link(), [0, 0, 0])
    return link @ opt


def robot_T(x, y, yaw):
    return M.make_T(M.rot_z(yaw), [x, y, 0.0])


TAG = {'x': 0.0, 'y': 1.2, 'z': 0.20, 'facing_yaw_deg': 0.0}


def test_wall_tag_axes_right_handed():
    T = M.tag_pose_in_map(TAG)
    R = T[:3, :3]
    assert np.allclose(R.T @ R, np.eye(3)) and np.linalg.det(R) == pytest.approx(1.0)
    assert np.allclose(R[:, 2], [1, 0, 0])      # normal keluar = +x map
    assert np.allclose(R[:, 1], [0, 0, -1])     # y tag ke bawah


@pytest.mark.parametrize('pose', [(0.9, 1.2, math.pi), (1.0, 1.0, math.pi - 0.2), (0.8, 1.5, -math.pi + 0.15)])
def test_recovers_robot_pose(pose):
    # robot menghadap dinding barat (yaw ~ 180 deg), tag menghadap +x
    Tb = T_base_cam()
    Tm = M.tag_pose_in_map(TAG)
    Tcam_tag = M.compose_cam_tag(robot_T(*pose), Tb, Tm)
    res = M.robot_pose_from_tag(Tcam_tag, Tb, Tm, M.TagFilterParams())
    assert res.ok, res.reason
    assert res.x == pytest.approx(pose[0], abs=1e-6) and res.y == pytest.approx(pose[1], abs=1e-6)
    assert abs(M.wrap(res.yaw - pose[2])) < 1e-6


def test_rejects_far_oblique_ambiguous():
    Tb, Tm, p = T_base_cam(), M.tag_pose_in_map(TAG), M.TagFilterParams(max_tag_range=2.0)
    far = M.compose_cam_tag(robot_T(2.6, 1.2, math.pi), Tb, Tm)
    r = M.robot_pose_from_tag(far, Tb, Tm, p)
    assert not r.ok and 'jauh' in r.reason
    # sangat miring: robot hampir sejajar dinding
    obl = M.compose_cam_tag(robot_T(0.3, 2.4, -math.pi / 2 + 0.05), Tb, Tm)
    r2 = M.robot_pose_from_tag(obl, Tb, Tm, M.TagFilterParams(max_view_angle_deg=45))
    assert not r2.ok
    ok = M.compose_cam_tag(robot_T(1.0, 1.2, math.pi), Tb, Tm)
    assert not M.robot_pose_from_tag(ok, Tb, Tm, p, decision_margin=5.0).ok
    assert not M.robot_pose_from_tag(ok, Tb, Tm, p, hamming=1).ok
    assert M.robot_pose_from_tag(ok, Tb, Tm, p, decision_margin=80.0, hamming=0).ok


def test_covariance_grows_with_distance_squared():
    Tb, Tm = T_base_cam(), M.tag_pose_in_map(TAG)
    p = M.TagFilterParams(oblique_gain=0.0, sigma_xy0=0.0, sigma_yaw0=0.0)
    sig = []
    for d in (0.5, 1.0, 2.0):
        r = M.robot_pose_from_tag(M.compose_cam_tag(robot_T(d, 1.2, math.pi), Tb, Tm), Tb, Tm, p)
        assert r.ok
        sig.append(math.sqrt(r.cov[0]))
    # sigma = k d^2 (dihitung dari jarak kamera-tag, sedikit beda dari jarak robot) -> rasio ~4 saat jarak 2x
    assert sig[2] / sig[1] == pytest.approx(4.0, rel=0.25)
    assert sig[1] / sig[0] == pytest.approx(4.0, rel=0.25)


def test_implausible_pose_rejected():
    # tag_map salah tinggi -> robot 'melayang'
    Tb = T_base_cam()
    Tm_true = M.tag_pose_in_map(TAG)
    Tcam = M.compose_cam_tag(robot_T(1.0, 1.2, math.pi), Tb, Tm_true)
    bad = dict(TAG, z=1.5)
    r = M.robot_pose_from_tag(Tcam, Tb, M.tag_pose_in_map(bad), M.TagFilterParams())
    assert not r.ok and 'tak masuk akal' in r.reason


def test_coverage_gaps():
    tags = {0: {'x': 0.0, 'y': 1.0, 'facing_yaw_deg': 0.0}}
    # rute 0.5..2.0 m dari tag: seluruhnya terlihat (rentang 2.5)
    assert M.coverage_gaps([(0.5, 1.0), (2.0, 1.0)], tags, 2.5, 60) == []
    gaps = M.coverage_gaps([(0.5, 1.0), (5.0, 1.0)], tags, 2.5, 60)
    assert len(gaps) == 1 and gaps[0][2] == pytest.approx(5.0 - 2.5 - 0.0, abs=0.1) or gaps[0][2] > 1.5
    # di belakang tag (sisi sebaliknya) tidak terlihat
    assert M.coverage_gaps([(-1.0, 1.0), (-0.2, 1.0)], tags, 2.5, 60) != []


def test_shipped_configs_sane():
    ekf_o = yaml.safe_load(open(os.path.join(PKG, 'config', 'ekf_odom.yaml')))['ekf_filter_node_odom']['ros__parameters']
    ekf_m = yaml.safe_load(open(os.path.join(PKG, 'config', 'ekf_map.yaml')))['ekf_filter_node_map']['ros__parameters']
    assert ekf_o['frequency'] == 50.0 and ekf_o['two_d_mode'] and ekf_o['world_frame'] == 'odom'
    assert ekf_o['odom0'] == '/odom_raw' and ekf_o['imu0'] == '/imu/data'
    assert ekf_o['odom0_config'][6:8] == [True, True] and ekf_o['odom0_config'][11] is True    # vx, vy, vyaw
    assert ekf_o['imu0_config'][5] is True and ekf_o['imu0_config'][11] is True               # yaw, gyro z
    assert ekf_m['world_frame'] == 'map' and ekf_m['pose0'] == '/tag_pose'
    assert len(ekf_o['process_noise_covariance']) == 225 and len(ekf_m['process_noise_covariance']) == 225
    tm = yaml.safe_load(open(os.path.join(PKG, 'config', 'tag_map.yaml')))
    for e in tm['tags'].values():
        assert np.allclose(np.linalg.det(M.tag_pose_in_map(e)[:3, :3]), 1.0)
