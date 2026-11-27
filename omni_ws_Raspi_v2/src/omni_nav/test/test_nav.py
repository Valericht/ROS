import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)
from omni_nav import make_field_map as F  # noqa: E402


def _y(name):
    return yaml.safe_load(open(os.path.join(PKG, 'config', name)))


# ---------------- R-R5: peta ----------------
def test_map_matches_field_within_2cm(tmp_path):
    spec = _y('field_spec.yaml')
    out = F.generate(spec, str(tmp_path), 'field')
    img = F.read_pgm(out['pgm'])
    meta = yaml.safe_load(open(out['yaml']))
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    assert res == pytest.approx(0.025)
    W, L = spec['field']['width_m'], spec['field']['length_m']
    rows = img.shape[0]
    # tepi dalam sisi kiri/kanan di baris tengah (di luar rintangan)
    r = 2  # dekat tepi y=0 ... pilih baris dengan y ~ 0.9 (bebas rintangan dan zona)
    row = rows - 1 - int((0.9 - oy) / res)
    free_cols = np.where(img[row] == F.FREE)[0]
    x_left = ox + free_cols.min() * res
    x_right = ox + (free_cols.max() + 1) * res
    assert abs(x_left - 0.0) <= 0.02 and abs(x_right - W) <= 0.02
    col = int((0.5 - ox) / res)
    free_rows = np.where(img[:, col] == F.FREE)[0]
    y_top = oy + (rows - free_rows.min()) * res
    y_bot = oy + (rows - 1 - free_rows.max()) * res
    assert abs(y_top - L) <= 0.02 and abs(y_bot - 0.0) <= 0.02


def test_obstacles_and_forbidden_are_occupied(tmp_path):
    img, meta = F.render(_y('field_spec.yaml'))
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]

    def at(x, y):
        return img[img.shape[0] - 1 - int((y - oy) / res), int((x - ox) / res)]
    assert at(1.5, 1.15) == F.OCC          # rintangan tetap
    assert at(2.7, 0.2) == F.OCC           # zona terlarang
    assert at(0.5, 0.5) == F.FREE
    assert at(-0.05, 1.0) == F.OCC         # dinding/margin


def test_shipped_map_is_fresh(tmp_path):
    img, _ = F.render(_y('field_spec.yaml'))
    shipped = F.read_pgm(os.path.join(PKG, 'config', 'maps', 'field.pgm'))
    assert shipped.shape == img.shape and (shipped == img).all(), 'regenerasi: ros2 run omni_nav make_field_map'


def test_shapes_circle_polygon():
    spec = {'field': {'width_m': 1.0, 'length_m': 1.0}, 'resolution': 0.025,
            'obstacles': [{'circle': {'x': 0.5, 'y': 0.5, 'r': 0.1}}, {'polygon': [[0.1, 0.1], [0.3, 0.1], [0.2, 0.3]]}]}
    img, meta = F.render(spec)
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]

    def at(x, y):
        return img[img.shape[0] - 1 - int((y - oy) / res), int((x - ox) / res)]
    assert at(0.5, 0.5) == F.OCC and at(0.2, 0.15) == F.OCC and at(0.8, 0.8) == F.FREE


# ---------------- R-R8 / R-R9: parameter Nav2 sesuai PRD ----------------
def test_nav2_params_follow_prd():
    p = _y('nav2_params.yaml')
    c = p['controller_server']['ros__parameters']
    assert c['controller_frequency'] == 20.0
    assert c['FollowPath']['plugin'] == 'nav2_mppi_controller::MPPIController'
    assert c['FollowPath']['motion_model'] == 'Omni'
    assert c['FollowPath']['vy_max'] > 0                       # holonomik
    g = c['general_goal_checker']
    assert g['xy_goal_tolerance'] == 0.05 and g['yaw_goal_tolerance'] == 0.1
    lc = p['local_costmap']['local_costmap']['ros__parameters']
    assert lc['rolling_window'] is True and lc['width'] == 3 and lc['height'] == 3
    assert 'range_layer' in lc['plugins'] and lc['range_layer']['plugin'] == 'nav2_costmap_2d::RangeSensorLayer'
    assert lc['obstacle_layer']['vision_scan']['topic'] == '/vision/scan'
    gc = p['global_costmap']['global_costmap']['ros__parameters']
    assert 'static_layer' in gc['plugins'] and 'inflation_layer' in gc['plugins']
    cm = p['collision_monitor']['ros__parameters']
    srcs = {cm[s]['topic'] for s in cm['observation_sources']}
    assert srcs == {'/vision/scan', '/range/front', '/range/left', '/range/right'}
    assert cm['cmd_vel_in_topic'] == 'cmd_vel_smoothed' and cm['cmd_vel_out_topic'] == 'cmd_vel'
    assert p['velocity_smoother']['ros__parameters']['smoothing_frequency'] >= 20.0
    assert p['behavior_server']['ros__parameters']['behavior_plugins'] == ['wait']   # pemulihan dibatasi
    assert 'collision_monitor' in p['lifecycle_manager_navigation']['ros__parameters']['node_names']


def test_nav_speed_within_bridge_limits():
    nav = _y('nav2_params.yaml')['controller_server']['ros__parameters']['FollowPath']
    br = yaml.safe_load(open(os.path.join(os.path.dirname(PKG), 'omni_bridge', 'config', 'bridge.yaml')))['omni_bridge']['ros__parameters']
    assert nav['vx_max'] <= br['max_vx'] and nav['vy_max'] <= br['max_vy'] and nav['wz_max'] <= br['max_w']


def test_behavior_tree_limited_recovery():
    root = ET.parse(os.path.join(PKG, 'behavior_trees', 'navigate_limited_recovery.xml')).getroot()
    tags = {e.tag for e in root.iter()}
    assert {'ComputePathToPose', 'FollowPath', 'ClearEntireCostmap', 'Wait'} <= tags
    assert not ({'Spin', 'BackUp', 'DriveOnHeading'} & tags)
    assert int(root.find('.//RecoveryNode').get('number_of_retries')) <= 2


def test_search_points_inside_field():
    sp = _y('search_points.yaml')['search_points']
    spec = _y('field_spec.yaml')
    for p in sp:
        assert 0 < p['x'] < spec['field']['width_m'] and 0 < p['y'] < spec['field']['length_m']
