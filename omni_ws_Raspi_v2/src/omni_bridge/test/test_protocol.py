import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from omni_bridge import protocol as P  # noqa: E402


def test_non_json_lines_ignored():
    assert P.parse_line(b'[NAV] moving to wp 3') is None
    assert P.parse_line('[SAFE] trip: slip') is None
    assert P.parse_line(b'{broken json') is None
    assert P.parse_line(b'[1,2,3]') is None
    assert P.parse_line(b'') is None
    assert P.parse_line(b'{"hb":1}\r') == {'hb': 1}


def test_line_splitter_partial_and_overlong():
    sp = P.LineSplitter(max_len=20)
    assert sp.feed(b'{"a":1}\n{"b"') == [b'{"a":1}']
    assert sp.feed(b':2}\n') == [b'{"b":2}']
    out = sp.feed(b'x' * 100 + b'\n{"ok":1}\n')
    assert out == [b'{"ok":1}'] and sp.dropped == 1


def test_parse_odom_and_reject_bad():
    o = P.parse_odom({'o': [1, 1000, 100.0, 50.0, 90.0, 10.0, 20.0, 30.0, 31.0, 5]})
    assert (o.seq, o.ms, o.x_cm, o.y_cm, o.yaw_deg, o.fl) == (1, 1000, 100.0, 50.0, 90.0, 5)
    assert P.parse_odom({'o': [1, 2, 3]}) is None
    assert P.parse_odom({'o': [1, 2, 'a', 4, 5, 6, 7, 8, 9, 0]}) is None
    assert P.parse_odom({'o': [1, 2, float('nan'), 4, 5, 6, 7, 8, 9, 0]}) is None
    assert P.parse_odom({'x': 1}) is None


def test_frame_conversion_matches_design():
    # DESIGN §3: x_ros = y_fw/100, y_ros = -x_fw/100
    x, y, yaw = P.fw_pose_to_ros(x_cm=30.0, y_cm=100.0, yaw_deg=90.0)
    assert (x, y) == pytest.approx((1.0, -0.30))
    assert yaw == pytest.approx(math.pi / 2)
    # maju di firmware (+y) = maju di ROS (+x)
    assert P.fw_vel_to_ros(0.0, 20.0, 0.0)[:2] == pytest.approx((0.2, 0.0))
    # kanan firmware (+x) = -y ROS
    assert P.fw_vel_to_ros(20.0, 0.0, 0.0)[:2] == pytest.approx((0.0, -0.2))
    assert P.fw_pose_to_ros(0, 0, 90, yaw_sign=-1)[2] == pytest.approx(-math.pi / 2)


@pytest.mark.parametrize('vx,vy,w', [(0.2, 0.0, 0.0), (0.0, 0.15, 0.0), (0.1, -0.1, 0.5), (-0.3, 0.2, -1.0)])
@pytest.mark.parametrize('sign', [1, -1])
def test_vel_roundtrip(vx, vy, w, sign):
    fx, fy, fw = P.ros_vel_to_fw(vx, vy, w, sign)
    rx, ry, rw = P.fw_vel_to_ros(fx, fy, fw, sign)
    assert (rx, ry, rw) == pytest.approx((vx, vy, w), abs=1e-9)


def test_ros_to_fw_axes():
    # ROS maju (+x) -> vy firmware depan+ ; ROS kiri (+y) -> vx firmware kanan negatif
    assert P.ros_vel_to_fw(0.2, 0.0, 0.0)[:2] == pytest.approx((0.0, 20.0))
    assert P.ros_vel_to_fw(0.0, 0.2, 0.0)[:2] == pytest.approx((-20.0, 0.0))
    assert P.ros_vel_to_fw(0.0, 0.0, 1.0)[2] == pytest.approx(math.degrees(1.0))  # CCW+ = jog 5


def test_flags_and_covariance_inflation():
    p = P.CovParams()
    base_pose, base_tw = P.build_odom_covariance(P.decode_flags(0), 1.0, p)
    f = P.decode_flags(1 << 0)                              # slip
    assert f['slip'] and not f['degraded']
    slip_pose, _ = P.build_odom_covariance(f, 1.0, p)
    assert slip_pose[0] == pytest.approx(base_pose[0] * p.slip_factor)
    deg_pose, _ = P.build_odom_covariance(P.decode_flags(1 << 2), 1.0, p)
    assert deg_pose[0] > slip_pose[0] * 0.99 or deg_pose[0] == pytest.approx(base_pose[0] * p.degraded_factor)
    low_pose, low_tw = P.build_odom_covariance(P.decode_flags(0), 0.1, p)   # et rendah
    assert low_pose[0] > base_pose[0] * 5 and low_tw[0] > base_tw[0] * 5
    # et di atas ambang tidak mengubah
    assert P.build_odom_covariance(P.decode_flags(0), 0.9, p)[0][0] == pytest.approx(base_pose[0])
    assert base_pose[14] == p.unused_var and len(base_pose) == 36


def test_normalize_et():
    assert P.normalize_et(80) == pytest.approx(0.8)
    assert P.normalize_et(0.4) == pytest.approx(0.4)
    assert P.normalize_et(None) == 1.0
    assert P.normalize_et('x') == 1.0


def test_clock_sync_removes_jitter():
    cs = P.ClockSync(window=100, base_latency_s=0.0)
    t0 = 5_000_000_000_000
    stamps = []
    for i in range(100):
        ms = 1000 + 20 * i
        jitter = 8_000_000 if i % 7 == 3 else 1_000_000        # sebagian paket telat 7 ms
        recv = t0 + ms * 1_000_000 + jitter
        stamps.append((recv, cs.stamp_ns(ms, recv)))
    recv, st = stamps[3]                                        # paket telat
    assert recv - st <= 8_000_000 and recv - st >= 7_000_000 - 1  # latensi terdeteksi relatif ke min
    recv, st = stamps[-1]
    assert abs((recv - st)) <= 1_000_000 + 1
    # selisih stempel antar pesan = 20 ms tepat (jitter hilang)
    d = [stamps[i + 1][1] - stamps[i][1] for i in range(len(stamps) - 1)]
    assert all(abs(x - 20_000_000) < 1000 for x in d)


def test_clock_sync_wrap_and_reboot():
    cs = P.ClockSync()
    base = 10**15
    a = cs.stamp_ns(0xFFFFFFF0, base)
    b = cs.stamp_ns(0x00000010, base + 32_000_000)   # wrap uint32, +32 ms
    assert b - a == pytest.approx(32_000_000, abs=1000)
    cs2 = P.ClockSync()
    cs2.stamp_ns(500_000, base)
    cs2.stamp_ns(500_020, base + 20_000_000)
    cs2.stamp_ns(100, base + 40_000_000)             # ESP reboot
    assert cs2.resets == 1


def test_seq_loss_counter():
    cs = P.ClockSync()
    for s in (1, 2, 3, 6, 7):
        cs.track_seq(s)
    assert cs.lost == 2
    cs.track_seq(0xFFFFFFFF); cs.track_seq(0)        # wrap seq tidak dihitung hilang
    assert cs.lost >= 2


def test_parse_status():
    st = P.parse_status({'s': {'pv': 2, 'us': [50, 30, 80], 'uv': [1, 1, 0], 'ofl': 3, 'dn': 2, 'et': 55,
                               'ros': 1, 'sf': 0, 'gr': 1}})
    assert st.pv == 2 and st.us_cm == [50.0, 30.0, 80.0] and st.us_valid == [True, True, False]
    assert st.overflow == 3 and st.deny == 2 and st.encoder_trust == pytest.approx(0.55)
    assert st.ros_mode and not st.safety_trip and st.gripper is True
    assert P.parse_status({'x': 1}) is None
    # kunci bisa ditimpa (kontrak PRD ESP)
    st2 = P.parse_status({'s': {'pv': 2, 'rosmode': True}}, {'ros': ['rosmode']})
    assert st2.ros_mode
    assert P.parse_status({'s': {'pv': 2}}).gripper is None


def test_protocol_version_check():
    assert P.PROTOCOL_VERSION == 2
    assert P.check_protocol_version(2)[0]
    ok, msg = P.check_protocol_version(1)            # firmware lama (pv=1) ditolak oleh bridge v2
    assert not ok and 'pv=2' in msg and 'pv=1' in msg
    assert not P.check_protocol_version(None)[0]


def test_clamp_and_gate_timeout():
    lim = P.VelLimits(max_vx=0.4, max_vy=0.4, max_lin=0.4, max_w=1.5)
    assert P.clamp_twist(2.0, 0.0, 9.0, lim) == (0.4, 0.0, 1.5)
    vx, vy, _ = P.clamp_twist(0.4, 0.4, 0.0, lim)
    assert math.hypot(vx, vy) == pytest.approx(0.4)
    assert P.clamp_twist(float('nan'), float('inf'), float('-inf'), lim) == (0.0, 0.0, 0.0)

    g = P.CmdVelGate(lim, timeout_s=0.3)
    assert g.current(0.0) == (0.0, 0.0, 0.0)                 # belum ada perintah
    g.set_cmd(0.2, 0.0, 0.0, now_s=10.0)
    assert g.current(10.1) == pytest.approx((0.0, 20.0, 0.0))
    assert g.current(10.29)[1] == pytest.approx(20.0)        # nilai sama dikirim ulang
    assert g.current(10.31) == (0.0, 0.0, 0.0)               # > 300 ms -> nol
    g.set_cmd(0.1, 0.0, 0.0, 11.0)
    g.zero()
    assert g.current(11.01) == (0.0, 0.0, 0.0)


def test_encode_vel_is_single_json_line():
    import json
    b = P.encode_vel(0.0, 20.0, -5.0, ap=1)
    assert b.endswith(b'\n') and b.count(b'\n') == 1
    d = json.loads(b)
    assert d == {'cmd': 'vel', 'vx': 0.0, 'vy': 20.0, 'w': -5.0, 'ap': 1}
    assert len(b) < 100


def test_analyze_spin():
    n = 200
    ccw = [(2 * math.pi * i / n + math.pi) % (2 * math.pi) - math.pi for i in range(n + 1)]
    assert P.analyze_spin(ccw, +1)[0]
    cw = [-a for a in ccw]
    ok, msg = P.analyze_spin(cw, +1)
    assert not ok and 'TERBALIK' in msg
    assert not P.analyze_spin(ccw[: n // 4], +1)[0]


def test_format_asli_firmware():
    """Baris persis dari rosFormatOdom/rosFormatStatus (src/rosmode.cpp), bukan asumsi."""
    odom = P.parse_line(b'{"o":[1234,56789,10.0,20.0,-45.00,5.0,6.0,0.0,0.5,81]}')     # fl = 1 + 16 + 64
    o = P.parse_odom(odom)
    f = P.decode_flags(o.fl)
    assert f['slip'] and f['reset'] and f['imu_ok'] and not f['pose_jump'] and f['terrain'] == 0
    # datar + IMU baik: fl = 64 harus terbaca imu_ok=True, terrain=0 (FLAT)
    f2 = P.decode_flags(64)
    assert f2['imu_ok'] and f2['terrain'] == 0 and not f2['slip']
    # bukan datar: bit5
    assert P.decode_flags(64 | 32)['terrain'] == 1
    # IMU buruk: bit6 mati
    assert not P.decode_flags(0)['imu_ok']
    s = P.parse_line(b'{"s":{"pv":2,"q":7,"ms":1000,"mode":2,"ros":1,"arm":1,"sf":0,"pl":1,"us":[50.0,30.0,80.0],'
                     b'"uv":[1,1,0],"ir":0,"av":1.00,"et":0.90,"bat":0.0,"gp":1,"pad":0,"ofl":3,"deny":[9,4]}}')
    st = P.parse_status(s)
    assert st.deny == 9 and st.gripper is True and st.pose_valid is False
    assert st.ros_mode and not st.safety_trip and st.overflow == 3
    assert st.encoder_trust == pytest.approx(0.9)


# ---- protokol v2: wp/ph/h/ar, obs, route_go, release ----
def test_parse_status_v2_fields():
    s = P.parse_line(b'{"s":{"pv":2,"q":9,"ms":5,"mode":6,"ros":0,"arm":0,"sf":0,"pl":0,"wp":3,"ph":5,"h":1,"ar":4,'
                     b'"us":[120.0,45.0,47.0],"uv":[1,1,1],"ir":0,"av":1.00,"et":0.98,"bat":-1.0,"gp":0,"pad":1,"ofl":0,"deny":[0,0]}}')
    st = P.parse_status(s)
    assert st.pv == 2 and st.nav_phase == 5 and st.wp_id == 3 and st.hold is True and st.arrival_seq == 4
    assert st.us_cm == [120.0, 45.0, 47.0] and st.gripper is False


def test_parse_status_v2_defaults_and_bad_values():
    st = P.parse_status({'s': {'pv': 2}})
    assert (st.nav_phase, st.wp_id, st.hold, st.arrival_seq) == (0, 0, False, 0)
    st = P.parse_status({'s': {'pv': 2, 'ph': 99, 'wp': -4, 'h': 0, 'ar': 'x'}})
    assert st.nav_phase == 5 and st.wp_id == 0 and st.hold is False and st.arrival_seq == 0


def test_encode_route_go_and_release():
    assert P.encode_route_go(0) == b'{"cmd":"route_go","r":0}\n'
    assert P.encode_route_go(3).endswith(b'\n')
    for bad in (-1, 4, True, 1.5, '1'):
        with pytest.raises(ValueError):
            P.encode_route_go(bad)
    assert P.encode_release() == b'{"cmd":"release"}\n'


def test_ros_obstacle_to_fw_frame_conversion():
    # ROS: 0.35 m di depan, 0.10 m di kiri, radius 0.08 -> fw: x kanan = -10, y depan = 35, r = 8 cm
    assert P.ros_obstacle_to_fw(0.35, 0.10, 0.08, 0.9) == [-10.0, 35.0, 8.0, 0.9]
    assert P.ros_obstacle_to_fw(0.2, -0.15, 0.05)[0] == 15.0              # kanan robot = x_fw positif
    assert P.ros_obstacle_to_fw(float('nan'), 0, 0.1) is None
    assert P.ros_obstacle_to_fw(0.2, 0, 0.1, 5.0)[3] == 1.0              # conf dijepit 0..1


def test_encode_obs_replaces_caps_and_sorts_by_distance():
    assert P.encode_obs([]) == b'{"cmd":"obs","pts":[]}\n'
    pts = [[0.0, 10.0 * i + 5.0, 3.0, 1.0] for i in range(12)]
    line = P.encode_obs(list(reversed(pts)))
    import json
    d = json.loads(line)
    assert d['cmd'] == 'obs' and len(d['pts']) == P.MAX_OBS_POINTS
    assert d['pts'][0][1] == 5.0 and d['pts'][-1][1] == 75.0             # terdekat dulu, 8 titik
    bad = json.loads(P.encode_obs([[float('inf'), 1, 1, 1], [1, 2, 3, 1]]))
    assert bad['pts'] == [[1, 2, 3, 1]]
    assert line.count(b'\n') == 1 and len(line) < 256                    # satu baris, muat batas baris masuk firmware


def test_obs_buffer_fresh_stale_and_clear_once():
    b = P.ObsBuffer(0.5)
    assert b.payload(0.0) is None                                   # belum pernah ada set: tidak mengirim apa pun
    b.set([[1.0, 20.0, 5.0, 0.9]], 1.0)
    assert b.payload(1.2) == P.encode_obs([[1.0, 20.0, 5.0, 0.9]])  # segar: terus dikirim
    assert b.payload(1.4) == P.encode_obs([[1.0, 20.0, 5.0, 0.9]])
    assert b.payload(2.0) == P.encode_obs([])                       # basi: sekali set kosong
    assert b.payload(2.1) is None and b.payload(5.0) is None        # lalu diam
    b.set([], 6.0)
    assert b.payload(6.1) == P.encode_obs([])                       # set kosong segar tetap dikirim (mengosongkan firmware)
    b.set([None, [0.0, 10.0, 3.0, 1.0]], 7.0)                       # titik tak valid (None) disaring
    assert b.payload(7.1) == P.encode_obs([[0.0, 10.0, 3.0, 1.0]])
