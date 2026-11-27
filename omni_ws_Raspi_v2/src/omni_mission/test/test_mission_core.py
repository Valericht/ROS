import math
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from omni_mission import align_core as A  # noqa: E402
from omni_mission import mission_core as M  # noqa: E402


# ------------------------------------------------------------------ AlignToBox (R-R12, tidak berubah)
def simulate(start, noise=0.0, hide=None, p=None, dt=0.1, T=40.0, seed=0):
    p = p or A.AlignParams()
    ctl = A.AlignController(p)
    rng = random.Random(seed)
    rx, ry, ryaw = start
    t, status, hist = 0.0, 'running', []
    while t < T and status not in ('converged', 'timeout', 'failed_lost'):
        dx, dy = 0.0 - rx, 0.0 - ry
        c, s = math.cos(ryaw), math.sin(ryaw)
        bx, by = c * dx + s * dy, -s * dx + c * dy
        byaw = A.wrap(0.0 - ryaw)
        pose = (bx + rng.gauss(0, noise), by + rng.gauss(0, noise), byaw + rng.gauss(0, noise * 3))
        if hide and hide[0] <= t < hide[1]:
            pose = None
        status, (vx, vy, w) = ctl.step(t, pose)
        rx += (c * vx - s * vy) * dt
        ry += (s * vx + c * vy) * dt
        ryaw += w * dt
        hist.append((t, status, vx, vy, w))
        t += dt
    return status, (rx, ry, ryaw), ctl, hist


@pytest.mark.parametrize('start', [(0.35, 0.0, math.pi), (0.40, 0.08, math.pi + 0.2), (0.30, -0.06, math.pi - 0.25)])
def test_align_converges_within_prd_tolerance(start):
    p = A.AlignParams()
    status, (rx, ry, ryaw), ctl, _ = simulate(start, noise=0.001, p=p)
    assert status == 'converged'
    assert abs(ry) <= p.tol_lateral_m + 0.005
    assert abs(A.wrap(ryaw - math.pi)) <= p.tol_yaw_rad + math.radians(1)
    assert abs(rx - p.grip_distance_m) <= p.tol_dist_m + 0.005


def test_align_requires_three_consecutive_frames():
    p = A.AlignParams()
    ctl = A.AlignController(p)
    good = (p.grip_distance_m, 0.0, math.pi)
    assert ctl.step(0.0, good)[0] == 'running'
    assert ctl.step(0.1, good)[0] == 'running'
    assert ctl.step(0.2, (p.grip_distance_m, 0.05, math.pi))[0] == 'running'
    assert ctl.step(0.3, good)[0] == 'running'
    assert ctl.step(0.4, good)[0] == 'running'
    assert ctl.step(0.5, good)[0] == 'converged'


def test_align_sign_conventions():
    p = A.AlignParams()
    ctl = A.AlignController(p)
    _, (vx, vy, w) = ctl.step(0.0, (0.4, 0.10, math.pi))
    assert vx > 0 and vy > 0 and w == 0
    ctl.reset()
    _, (vx, vy, w) = ctl.step(0.0, (p.grip_distance_m, 0.0, math.pi + 0.3))
    assert w > 0


# ------------------------------------------------------------------ misi v2 (hold-based)
def _reach(fsm, state, t0=0.0, dt=0.1):
    """Dorong FSM dengan input yang masuk akal sampai mencapai `state`. Kembalikan Step terakhir."""
    t = t0
    for _ in range(2000):
        t += dt
        i = M.Inputs(now=t, armed=True, status_ok=True)
        if state in (M.S.FIND_BOX, M.S.ALIGN, M.S.GRIP, M.S.RELEASE):
            i.hold, i.wp_id, i.nav_phase = True, 3, 5
        if state in (M.S.ALIGN, M.S.GRIP, M.S.RELEASE):
            i.target_stable = True
        if state in (M.S.GRIP, M.S.RELEASE):
            i.align = 'converged'
            i.gripper_on = True
        st = fsm.tick(i)
        if st.state == state:
            return st
    raise AssertionError(f'tidak mencapai {state}')


def test_travel_enters_find_on_hold():
    fsm = M.MissionFSM(M.MissionParams())
    st = fsm.start(0.0, 0)
    assert st.state == M.S.TRAVEL and st.cmd == M.Cmd.START_ROUTE and st.data == 0
    st = fsm.tick(M.Inputs(now=0.1, armed=True, nav_phase=1, wp_id=1))
    assert st.state == M.S.TRAVEL
    st = fsm.tick(M.Inputs(now=0.2, armed=True, hold=True, wp_id=3, nav_phase=5))
    assert st.state == M.S.FIND_BOX


def test_travel_done_after_activity_then_zero():
    fsm = M.MissionFSM(M.MissionParams(done_stable_s=1.0))
    fsm.start(0.0, 0)
    assert fsm.tick(M.Inputs(now=0.1, armed=True, nav_phase=1, wp_id=1)).state == M.S.TRAVEL
    assert fsm.tick(M.Inputs(now=0.2, armed=True, nav_phase=0, wp_id=0)).state == M.S.TRAVEL
    st = fsm.tick(M.Inputs(now=1.2, armed=True, nav_phase=0, wp_id=0))
    assert st.state == M.S.DONE


def test_find_box_to_align_emits_start_align():
    fsm = M.MissionFSM(M.MissionParams())
    fsm.start(0.0, 0)
    fsm.tick(M.Inputs(now=0.1, armed=True, hold=True, wp_id=3))
    st = fsm.tick(M.Inputs(now=0.2, armed=True, hold=True, target_stable=True))
    assert st.state == M.S.ALIGN and st.cmd == M.Cmd.START_ALIGN


def test_find_box_timeout_releases_skip():
    fsm = M.MissionFSM(M.MissionParams(find_box_timeout_s=0.5))
    fsm.start(0.0, 0)
    fsm.tick(M.Inputs(now=0.1, armed=True, hold=True, wp_id=3))
    st = fsm.tick(M.Inputs(now=1.0, armed=True, hold=True))
    assert st.state == M.S.RELEASE and st.cmd == M.Cmd.RELEASE_HOLD and 'timeout' in st.reason


@pytest.mark.parametrize('state', [M.S.FIND_BOX, M.S.ALIGN, M.S.GRIP])
def test_hold_drop_returns_to_travel(state):
    fsm = M.MissionFSM(M.MissionParams(grip_settle_s=10.0))
    fsm.start(0.0, 0)
    _reach(fsm, state)
    st = fsm.tick(M.Inputs(now=50.0, armed=True, hold=False, status_ok=True))
    assert st.state == M.S.TRAVEL


def test_align_failed_returns_to_find_box():
    fsm = M.MissionFSM(M.MissionParams())
    fsm.start(0.0, 0)
    fsm.tick(M.Inputs(now=0.1, armed=True, hold=True, wp_id=3))
    st = fsm.tick(M.Inputs(now=0.2, armed=True, hold=True, target_stable=True))
    assert st.state == M.S.ALIGN
    st = fsm.tick(M.Inputs(now=0.3, armed=True, hold=True, align='failed', align_reason='x'))
    assert st.state == M.S.FIND_BOX


def test_grip_success_releases_then_travel():
    fsm = M.MissionFSM(M.MissionParams(grip_settle_s=0.5, grip_timeout_s=3.0))
    fsm.start(0.0, 0)
    fsm.tick(M.Inputs(now=0.1, armed=True, hold=True, wp_id=3))
    fsm.tick(M.Inputs(now=0.2, armed=True, hold=True, target_stable=True))
    st = fsm.tick(M.Inputs(now=0.3, armed=True, hold=True, align='converged'))
    assert st.state == M.S.GRIP and st.cmd == M.Cmd.GRIP_ON
    assert fsm.tick(M.Inputs(now=0.4, armed=True, hold=True, gripper_on=True)).state == M.S.GRIP
    st = fsm.tick(M.Inputs(now=0.9, armed=True, hold=True, gripper_on=True))
    assert st.state == M.S.RELEASE and st.cmd == M.Cmd.RELEASE_HOLD
    assert fsm.tick(M.Inputs(now=1.0, armed=True, hold=False)).state == M.S.TRAVEL


def test_grip_not_verified_aborts():
    fsm = M.MissionFSM(M.MissionParams(grip_settle_s=0.5, grip_timeout_s=1.0))
    fsm.start(0.0, 0)
    fsm.tick(M.Inputs(now=0.1, armed=True, hold=True, wp_id=3))
    fsm.tick(M.Inputs(now=0.2, armed=True, hold=True, target_stable=True))
    fsm.tick(M.Inputs(now=0.3, armed=True, hold=True, align='converged'))
    st = fsm.tick(M.Inputs(now=1.5, armed=True, hold=True, gripper_on=False))
    assert st.state == M.S.ABORT and st.cmd == M.Cmd.STOP


def test_release_timeout_aborts():
    fsm = M.MissionFSM(M.MissionParams(grip_settle_s=0.5, release_timeout_s=0.5))
    fsm.start(0.0, 0)
    fsm.tick(M.Inputs(now=0.1, armed=True, hold=True, wp_id=3))
    fsm.tick(M.Inputs(now=0.2, armed=True, hold=True, target_stable=True))
    fsm.tick(M.Inputs(now=0.3, armed=True, hold=True, align='converged'))
    st = fsm.tick(M.Inputs(now=0.9, armed=True, hold=True, gripper_on=True))
    assert st.state == M.S.RELEASE
    st = fsm.tick(M.Inputs(now=1.6, armed=True, hold=True))
    assert st.state == M.S.ABORT and st.cmd == M.Cmd.STOP


def test_status_not_ok_aborts():
    fsm = M.MissionFSM(M.MissionParams())
    fsm.start(0.0, 0)
    st = fsm.tick(M.Inputs(now=0.1, armed=True, status_ok=False))
    assert st.state == M.S.ABORT and st.cmd == M.Cmd.STOP


def test_disarm_aborts():
    fsm = M.MissionFSM(M.MissionParams())
    fsm.start(0.0, 0)
    st = fsm.tick(M.Inputs(now=0.1, armed=False, status_ok=True))
    assert st.state == M.S.ABORT and st.cmd == M.Cmd.STOP


def test_vision_wp_filter():
    fsm = M.MissionFSM(M.MissionParams(vision_wp_ids=(3,)))
    fsm.start(0.0, 0)
    # hold di WP lain -> diabaikan
    assert fsm.tick(M.Inputs(now=0.1, armed=True, hold=True, wp_id=1)).state == M.S.TRAVEL
    assert fsm.tick(M.Inputs(now=0.2, armed=True, hold=True, wp_id=3)).state == M.S.FIND_BOX


# ------------------------------------------------------------------ keselamatan (R-R14 v2)
def test_safety_latch_v2():
    L = M.SafetyLatch()
    assert not L.armed and not L.on_status(True, True, False)
    L.arm()
    assert not L.on_status(True, True, False)
    assert L.on_status(False, True, False) and not L.armed and 'link' in L.reason
    L.arm()
    assert L.on_status(True, False, False) and 'pv' in L.reason
    L.arm()
    assert L.on_status(True, True, True) and 'trip' in L.reason
    L.arm()
    L.on_estop()
    assert not L.armed


def test_mission_config_consistent():
    import yaml
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    m = yaml.safe_load(open(os.path.join(here, 'config', 'mission.yaml')))['omni_mission']['ros__parameters']
    assert m['find_box_timeout_s'] == 8.0
    assert m['tol_lateral_m'] == 0.02 and m['tol_yaw_deg'] == 3.0 and m['tol_dist_m'] == 0.01
    assert m['converge_frames'] == 3
    assert isinstance(m['vision_wp_ids'], list)
    assert m['control_rate_hz'] >= 20.0
    br = yaml.safe_load(open(os.path.join(os.path.dirname(here), 'omni_bridge', 'config', 'bridge.yaml')))['omni_bridge']['ros__parameters']
    assert m['align_max_v'] <= br['max_vx'] and m['align_max_w'] <= br['max_w']
