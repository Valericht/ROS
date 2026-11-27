import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
SRC = os.path.dirname(PKG)
sys.path.insert(0, PKG)
from omni_bringup import bag_ring, sysmon_core as S  # noqa: E402
from omni_bringup.phase0_monitor import GapTracker  # noqa: E402


def test_cpu_meter_and_temp(tmp_path):
    f = tmp_path / 'stat'
    f.write_text('cpu  100 0 100 700 100 0 0 0 0 0\n')
    t1 = S.read_cpu_times(str(f))
    f.write_text('cpu  200 0 200 800 100 0 0 0 0 0\n')       # +200 busy, +100 idle -> 66.7%
    t2 = S.read_cpu_times(str(f))
    m = S.CpuMeter()
    assert m.update(*t1) is None
    assert m.update(*t2) == pytest.approx(66.67, abs=0.1)
    tf = tmp_path / 'temp'
    tf.write_text('61500\n')
    assert S.read_temp_c(str(tf)) == pytest.approx(61.5)
    assert S.read_temp_c(str(tmp_path / 'tidak_ada')) is None


def test_classify_thresholds():
    assert S.classify(30, 55)[0] == 0
    assert S.classify(75, 55)[0] == 1 and 'CPU' in S.classify(75, 55)[1]
    assert S.classify(30, 77)[0] == 1
    assert S.classify(30, 85)[0] == 2
    assert S.classify(10, None)[0] == 0


def test_bag_ring_prunes_oldest(tmp_path):
    for i in range(1, 8):
        (tmp_path / f'bag_2026010{i}_000000').mkdir()
    (tmp_path / 'lain').mkdir()
    gone = bag_ring.prune(str(tmp_path), keep=3)
    left = sorted(d for d in os.listdir(tmp_path) if d.startswith('bag_'))
    assert len(gone) == 4 and left == ['bag_20260105_000000', 'bag_20260106_000000', 'bag_20260107_000000']
    assert (tmp_path / 'lain').exists()


def test_gap_tracker():
    g = GapTracker('x', min_rate_hz=10, max_gap_s=1.0)
    for i in range(100):
        g.tick(i * 0.05)
    g.finish(5.0)
    assert g.ok and g.rate == pytest.approx(20, rel=0.02)
    h = GapTracker('y', 10, 1.0)
    for t in (0.0, 0.1, 0.2, 2.0, 2.1):
        h.tick(t)
    h.finish(2.2)
    assert not h.ok and h.gaps_over == 1 and h.worst_gap == pytest.approx(1.8)
    dead = GapTracker('z', 10, 1.0)
    dead.finish(5.0)
    assert not dead.ok


def test_field_profile_keys_exist_in_node_configs():
    prof = yaml.safe_load(open(os.path.join(PKG, 'config', 'field.yaml')))
    sources = {
        'omni_bridge': ('omni_bridge', 'bridge.yaml'), 'box_detector': ('omni_vision', 'vision.yaml'),
        'apriltag': ('omni_vision', 'apriltag.yaml'), 'tag_localizer': ('omni_localization', 'localization.yaml'),
        'omni_mission': ('omni_mission', 'mission.yaml')}
    for node, (pkg, fn) in sources.items():
        base = yaml.safe_load(open(os.path.join(SRC, pkg, 'config', fn)))[node]['ros__parameters']
        for k in prof[node]['ros__parameters']:
            assert k in base, f'{node}.{k} tidak ada di default (salah ketik di profil?)'


def test_service_and_udev_files():
    svc = open(os.path.join(PKG, 'systemd', 'omni-robot.service')).read()
    assert 'Restart=on-failure' in svc and 'real.launch.py' in svc and 'WantedBy=multi-user.target' in svc
    assert 'SYMLINK+="omni_esp"' in open(os.path.join(PKG, 'udev', '99-omni-esp.rules')).read()


def test_all_launch_files_compile_and_reference_existing_executables():
    import ast
    entry = {}
    for pkg in os.listdir(SRC):
        sp = os.path.join(SRC, pkg, 'setup.py')
        if os.path.exists(sp):
            import re
            txt = open(sp).read()
            for m in re.finditer(r"'([A-Za-z0-9_]+) = [A-Za-z0-9_.]+:[A-Za-z0-9_]+'", txt):
                entry.setdefault(pkg, set()).add(m.group(1))
    exe = set().union(*entry.values())
    for pkg in os.listdir(SRC):
        ld = os.path.join(SRC, pkg, 'launch')
        if not os.path.isdir(ld):
            continue
        for fn in os.listdir(ld):
            if not fn.endswith('.py'):
                continue
            src = open(os.path.join(ld, fn)).read()
            ast.parse(src)
            for tok in src.split("executable='")[1:]:
                name = tok.split("'")[0]
                if name in ('ekf_node', 'robot_state_publisher', 'map_server', 'controller_server', 'planner_server',
                            'behavior_server', 'bt_navigator', 'velocity_smoother', 'collision_monitor',
                            'lifecycle_manager', 'v4l2_camera_node', 'camera_node', 'apriltag_node'):
                    continue                                             # milik paket ROS lain
                assert name in exe, f'{fn}: executable {name} tidak terdaftar di setup.py paket kita'
