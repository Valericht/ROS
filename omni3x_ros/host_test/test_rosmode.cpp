// PRD ESP ROS (R-E1..R-E11): validasi perintah, state machine, kecepatan (tanda, clamp, slew, kedaluwarsa), pembatas ultrasonik,
// format pesan 'o' / 's', dan penulis pose di mode ROS. rosmode.cpp disertakan LANGSUNG (tanpa fork).
// Navigasi (navigation.cpp) sudah dikompilasi di test_navigation.cpp; di sini hanya lewat header.
#include "Arduino.h"
#include "rosmode.cpp"
#include "navigation.h"
#include "motors.h"
#include "host_stubs.h"
#include "test_main.h"
#include <cstring>

namespace {

const float DT = CONTROL_PERIOD_MS / 1000.0f;
const float FAR_US[3] = {200, 200, 200};
const bool  ALL_OK[3] = {true, true, true};
const bool  NONE_OK[3] = {false, false, false};

void fresh() { rosReset(); host_store_clear(); host_set_millis(10000); navSetRosMode(false); }
RosIn okIn() { RosIn i; i.nowMs = millis(); i.hbSerialMs = millis(); return i; }
void enter() { rosPostOn(true); RosEvt e = rosUpdateState(okIn()); CHECK(e.entered); CHECK(rosActive()); }
// satu tick penuh 20 ms: jam maju, detak segar
RosCmd tick(const float us[3] = FAR_US, const bool ok[3] = ALL_OK) { host_advance_ms(20); return rosCommand(millis(), DT, true, us, ok); }

// Pi mengirim 'vel' terus-menerus (50 Hz): ulangi vel tiap tick, lalu tick penuh
RosCmd run(int n, float vx, float vy, float w, bool ap = false, const float us[3] = FAR_US, const bool ok[3] = ALL_OK) {
  RosCmd r; for (int i = 0; i < n; i++) { rosPostVel(vx, vy, w, ap); r = tick(us, ok); } return r;
}

}  // namespace

// ---------------- R-E1: parser / validasi ----------------
TEST(test_RE1_velocity_validation_rejects_nan_inf_and_out_of_range) {
  fresh();
  CHECK(rosVelValid(0, 0, 0)); CHECK(rosVelValid(-25, 25, -60)); CHECK(rosVelValid(ROS_VEL_INPUT_MAX, -ROS_VEL_INPUT_MAX, 0));   // batas masih sah
  CHECK(!rosVelValid(NAN, 0, 0)); CHECK(!rosVelValid(0, INFINITY, 0)); CHECK(!rosVelValid(0, 0, -INFINITY));
  CHECK(!rosVelValid(ROS_VEL_INPUT_MAX + 1, 0, 0)); CHECK(!rosVelValid(0, -ROS_VEL_INPUT_MAX - 1, 0)); CHECK(!rosVelValid(0, 0, 1e30f));
  CHECK(!rosPostVel(NAN, 0, 0, false));                                           // S8: pertahanan berlapis di rosPostVel juga
  CHECK(rosPostVel(1, 2, 3, true));
}
TEST(test_RE1_tlm_rate_bounds_and_defaults) {
  fresh();
  CHECK(rosTlmHzValid(0)); CHECK(rosTlmHzValid(10)); CHECK(!rosTlmHzValid(-1)); CHECK(!rosTlmHzValid(11)); CHECK(!rosTlmHzValid(100000));
  CHECK(rosFullTlmHz() == ROS_FULL_TLM_HZ_IDLE);                                  // di luar mode ROS: perilaku lama
  enter(); CHECK(rosFullTlmHz() == ROS_FULL_TLM_HZ);                              // R-E6: default 2 Hz di mode ROS
  CHECK(!rosPostTlm(11)); CHECK(rosFullTlmHz() == ROS_FULL_TLM_HZ);               // tak sah: tidak berubah
  CHECK(rosPostTlm(5)); CHECK(rosFullTlmHz() == 5);
  CHECK(rosPostTlm(0)); CHECK(rosFullTlmHz() == 0);                               // 0 = mati
}

// ---------------- R-E2: state machine ----------------
TEST(test_RE2_enter_and_command_exit) {
  fresh();
  RosEvt e = rosUpdateState(okIn()); CHECK(!e.on && !e.entered && !e.denied);     // tanpa permintaan: diam
  rosPostOn(true); e = rosUpdateState(okIn()); CHECK(e.on && e.entered && !e.denied);
  e = rosUpdateState(okIn()); CHECK(e.on && !e.entered);                          // stabil
  rosPostOn(true); e = rosUpdateState(okIn()); CHECK(e.on && !e.entered && !e.exited);   // 'on' berulang: tanpa efek
  rosPostOn(false); e = rosUpdateState(okIn()); CHECK(!e.on && e.exited && e.exitWhy == ROSX_CMD && !rosActive());
  rosPostOn(false); e = rosUpdateState(okIn()); CHECK(!e.on && !e.exited);        // 'off' saat off: tanpa efek
}
TEST(test_RE2_enter_denied_for_every_precondition) {
  struct C { const char* n; void (*set)(RosIn&); } cases[] = {
    {"pengaman terkunci", [](RosIn& i) { i.tripped = true; }},
    {"navigasi/rute/jog jalan", [](RosIn& i) { i.navBusy = true; }},
    {"poseLost", [](RosIn& i) { i.poseLost = true; }},
    {"mtest/autotune", [](RosIn& i) { i.testBusy = true; }},
    {"detak serial tidak ada", [](RosIn& i) { i.hbSerialMs = 0; }},
    {"detak serial basi", [](RosIn& i) { i.hbSerialMs = i.nowMs - ROS_HB_TIMEOUT_MS - 1; }},
    {"stik/B ditekan", [](RosIn& i) { i.padOverride = true; }},
    {"STOP", [](RosIn& i) { i.stopReq = true; }},
    {"gamepad lepas", [](RosIn& i) { i.padLost = true; }},
  };
  for (auto& c : cases) {
    fresh(); RosIn in = okIn(); c.set(in);
    rosPostOn(true); RosEvt e = rosUpdateState(in);
    CHECK_MSG(e.denied && !e.on && !rosActive(), c.n);
  }
}
TEST(test_RE2_automatic_exits) {
  struct C { const char* n; void (*set)(RosIn&); uint8_t why; } cases[] = {
    {"stop", [](RosIn& i) { i.stopReq = true; }, ROSX_STOP},
    {"stik atau B", [](RosIn& i) { i.padOverride = true; }, ROSX_PAD},
    {"gamepad lepas", [](RosIn& i) { i.padLost = true; }, ROSX_PAD},
    {"pengaman trip", [](RosIn& i) { i.tripped = true; }, ROSX_SAFETY},
    {"detak hilang", [](RosIn& i) { i.hbSerialMs = i.nowMs - ROS_HB_TIMEOUT_MS - 1; }, ROSX_HB},
    {"posisi hilang", [](RosIn& i) { i.poseLost = true; }, ROSX_POSE},
    {"navigasi dimulai", [](RosIn& i) { i.navBusy = true; }, ROSX_BUSY},
    {"autotune dimulai", [](RosIn& i) { i.testBusy = true; }, ROSX_BUSY},
  };
  for (auto& c : cases) {
    fresh(); enter(); RosIn in = okIn(); c.set(in);
    RosEvt e = rosUpdateState(in);
    CHECK_MSG(e.exited && !e.on && e.exitWhy == c.why && !rosActive(), c.n);
    RosCmd r = rosCommand(millis(), DT, true, FAR_US, ALL_OK); CHECK(r.vx == 0 && r.vy == 0 && r.w == 0);   // keluar = kecepatan 0
  }
}
TEST(test_RE2_heartbeat_boundary_and_clock_skew) {
  fresh(); enter();
  RosIn in = okIn(); in.hbSerialMs = in.nowMs - ROS_HB_TIMEOUT_MS;                // tepat di batas: masih hidup
  CHECK(rosUpdateState(in).on);
  in.hbSerialMs = in.nowMs + 5;                                                   // detak "lebih baru" dari nowMs (thread lain): bukan basi
  CHECK(rosUpdateState(in).on);
  in.hbSerialMs = in.nowMs - ROS_HB_TIMEOUT_MS - 1; CHECK(!rosUpdateState(in).on);
}
TEST(test_RE2_vel_before_entry_is_ignored) {
  fresh();
  CHECK(rosPostVel(20, 0, 0, false));                                             // 'vel' di luar mode ROS: tidak berlaku
  enter();
  RosCmd r = tick(); CHECK(r.vx == 0 && r.vy == 0);                               // vel lama tidak ikut masuk
  CHECK(rosPostVel(20, 0, 0, false)); r = tick(); CHECK(r.vx > 0);
}

// ---------------- R-E3: tanda sumbu, satuan, clamp, slew ----------------
TEST(test_RE3_axis_signs_match_jog_and_w_is_rad_per_s) {
  fresh(); enter();
  RosCmd r = run(1, 10, 0, 0); CHECK(r.vx > 0 && r.vy == 0 && r.w == 0);          // vx>0 = jog 4 (kanan)
  r = run(40, -10, 0, 0); CHECK_NEAR(r.vx, -10, 1e-3);
  r = run(40, 0, 10, 0); CHECK(r.vy > 9.99f && fabsf(r.vx) < 1e-3);               // vy>0 = jog 1 (maju)
  r = run(40, 0, 0, 30); CHECK_NEAR(r.w, 30 * M_PI / 180, 1e-4);                  // w>0 = jog 5 (putar kiri), deg/s -> rad/s
  // arah sama dengan jog di kinematika: jog 4 menghasilkan vx>0, jog 1 vy>0, jog 5 wz>0 (main.cpp), jadi tanda keluaran = tanda jog
}
TEST(test_RE3_clamp_vector_magnitude_and_yaw_rate) {
  fresh(); enter();
  RosCmd r = run(100, 300, 400, 500);                                             // jauh di atas batas, tapi masih "sah" (<= ROS_VEL_INPUT_MAX)
  CHECK_NEAR(hypotf(r.vx, r.vy), ROS_VMAX_CM_S, 1e-3);                            // besar vektor dijepit
  CHECK_NEAR(r.vx / r.vy, 300.0 / 400.0, 1e-3);                                   // arah dipertahankan
  CHECK_NEAR(r.w, ROS_WMAX_DEG_S * M_PI / 180, 1e-4);
  r = run(100, 0, 0, -500); CHECK_NEAR(r.w, -ROS_WMAX_DEG_S * M_PI / 180, 1e-4);
}
TEST(test_RE3_slew_limits_acceleration) {
  fresh(); enter();
  float pvy = 0, pw = 0; int ticks = 0;
  for (; ticks < 200; ticks++) {
    RosCmd r = run(1, 0, 100, 100);
    CHECK(r.vy - pvy <= ROS_ACC_CM_S2 * DT + 1e-4f);                              // naik <= ACC x dt per tick
    CHECK(r.w - pw <= ROS_ALPHA_DEG_S2 * M_PI / 180 * DT + 1e-4f);
    pvy = r.vy; pw = r.w;
    if (r.vy >= ROS_VMAX_CM_S - 1e-3f && r.w >= ROS_WMAX_DEG_S * M_PI / 180 - 1e-4f) break;
  }
  CHECK(ticks > 15 && ticks < 30);                                                // 25 / (60 x 0.02) = ~21 tick
  RosCmd r = run(1, 0, 0, 0);                                                     // perintah 0 yang segar diturunkan lewat slew juga
  CHECK(r.vy < ROS_VMAX_CM_S && r.vy > 0);
  CHECK(pvy - r.vy <= ROS_ACC_CM_S2 * DT + 1e-4f);
}
TEST(test_RE3_slew_does_not_advance_on_fast_override_path) {
  fresh(); enter();
  RosCmd a = run(1, 0, 20, 0); host_advance_ms(5); rosPostVel(0, 20, 0, false); RosCmd b = rosCommand(millis(), 0.02f, false, FAR_US, ALL_OK);   // bukan tick penuh
  CHECK_NEAR(a.vy, b.vy, 1e-6);
}

// ---------------- R-E4: watchdog ----------------
TEST(test_RE4_vel_timeout_zeroes_target_immediately_but_stays_in_ros) {
  fresh(); enter();
  RosCmd r = run(40, 0, 25, 0); CHECK_NEAR(r.vy, 25, 1e-3);
  host_advance_ms(ROS_CMD_TIMEOUT_MS - 20);                                       // umur vel = 20 (tick) + 180 = 200 ms: belum kedaluwarsa
  r = rosCommand(millis(), DT, true, FAR_US, ALL_OK); CHECK(r.vy > 24);
  host_advance_ms(40);                                                            // lewat 200 ms: target 0 seketika (tanpa slew: lolos uji "berhenti < 250 ms")
  r = rosCommand(millis(), DT, true, FAR_US, ALL_OK); CHECK(r.vx == 0 && r.vy == 0 && r.w == 0);
  CHECK(rosActive());                                                             // tetap di mode ROS
  r = run(1, 0, 10, 0); CHECK(r.vy > 0);                                          // vel baru: jalan lagi (dari 0, lewat slew)
  CHECK(r.vy <= ROS_ACC_CM_S2 * DT + 1e-4f);
}
TEST(test_RE4_heartbeat_loss_exits_and_stops) {
  fresh(); enter(); run(2, 0, 20, 0);
  RosIn in = okIn(); in.hbSerialMs = in.nowMs - ROS_HB_TIMEOUT_MS - 1;
  RosEvt e = rosUpdateState(in); CHECK(e.exited && e.exitWhy == ROSX_HB);
  RosCmd r = rosCommand(millis(), DT, true, FAR_US, ALL_OK); CHECK(r.vx == 0 && r.vy == 0 && r.w == 0);
}

// ---------------- R-E8: pembatas ultrasonik (hanya membatasi) ----------------
TEST(test_RE8_front_limit_ramps_to_zero_at_threshold) {
  float vx = 5, vy = 25; float us[3] = {15, 200, 200};
  rosLimitAvoid(vx, vy, false, us, ALL_OK);
  CHECK_NEAR(vy, sqrtf(2 * ROS_AVOID_DECEL_CM_S2 * (15 - OBST_STOP_CM)), 1e-3);   // profil pengereman
  CHECK_NEAR(vx, 5, 1e-6);                                                        // tidak menggeser / mengemudi: komponen lain tidak berubah
  us[0] = OBST_STOP_CM; vy = 25; rosLimitAvoid(vx, vy, false, us, ALL_OK); CHECK(vy == 0);
  us[0] = 3; vy = 25; rosLimitAvoid(vx, vy, false, us, ALL_OK); CHECK(vy == 0);    // sudah di dalam ambang: maju nol
  us[0] = 3; vy = -10; rosLimitAvoid(vx, vy, false, us, ALL_OK); CHECK_NEAR(vy, -10, 1e-6);   // mundur dan menjauh tidak dibatasi
  us[0] = 3; vy = 25; rosLimitAvoid(vx, vy, false, us, NONE_OK); CHECK_NEAR(vy, 25, 1e-6);    // sensor tidak valid: tidak ada halangan yang diketahui
  us[0] = 150; vy = 25; rosLimitAvoid(vx, vy, false, us, ALL_OK); CHECK_NEAR(vy, 25, 1e-6);   // jauh: bebas
}
TEST(test_RE8_side_limits_never_below_side_min) {
  float vx, vy; float us[3] = {200, 200, 12};                                     // kanan 12 cm
  vx = 20; vy = 10; rosLimitAvoid(vx, vy, false, us, ALL_OK);
  CHECK_NEAR(vx, sqrtf(2 * ROS_AVOID_DECEL_CM_S2 * (12 - SIDE_MIN_CM)), 1e-3); CHECK_NEAR(vy, 10, 1e-6);
  us[2] = SIDE_MIN_CM; vx = 20; rosLimitAvoid(vx, vy, false, us, ALL_OK); CHECK(vx == 0);     // S6: tidak mendekat di bawah 8 cm
  vx = -20; rosLimitAvoid(vx, vy, false, us, ALL_OK); CHECK_NEAR(vx, -20, 1e-6);   // menjauhi dinding kanan: bebas (kiri jauh)
  float us2[3] = {200, 9, 200};                                                   // kiri 9 cm
  vx = -20; rosLimitAvoid(vx, vy, false, us2, ALL_OK); CHECK_NEAR(vx, -sqrtf(2 * ROS_AVOID_DECEL_CM_S2 * (9 - SIDE_MIN_CM)), 1e-3);
  vx = 20;  rosLimitAvoid(vx, vy, false, us2, ALL_OK); CHECK_NEAR(vx, 20, 1e-6);  // menuju kanan: kiri tidak peduli
}
TEST(test_RE8_approach_mode_relaxes_front_threshold_and_slows) {
  float vx = 0, vy = 8; float us[3] = {9, 200, 200};                              // di antara 8 dan OBST_STOP_CM (10)
  rosLimitAvoid(vx, vy, false, us, ALL_OK); CHECK(vy == 0);                       // biasa: sudah berhenti
  vy = 8; rosLimitAvoid(vx, vy, true, us, ALL_OK); CHECK(vy > 0);                 // ap=1: masih boleh mendekat
  us[0] = ROS_APPROACH_FRONT_MIN_CM; vy = 8; rosLimitAvoid(vx, vy, true, us, ALL_OK); CHECK(vy == 0);   // berhenti di ambang ap
  fresh(); enter();                                                               // ap=1 membatasi kecepatan ke ROS_APPROACH_VMAX
  RosCmd r = run(60, 0, 25, 0, true); CHECK_NEAR(r.vy, ROS_APPROACH_VMAX_CM_S, 1e-3);
  r = run(60, 0, 25, 0, false); CHECK_NEAR(r.vy, ROS_VMAX_CM_S, 1e-3);   // ap=0: kembali normal
}
TEST(test_RE8_command_path_reports_scale_and_stops_before_wall) {
  fresh(); enter();
  float us[3] = {200, 200, 200}; RosCmd r = run(40, 0, 25, 0, false, us);
  CHECK_NEAR(r.av, 1.0, 1e-6);
  us[0] = OBST_STOP_CM + 2; r = run(1, 0, 25, 0, false, us); CHECK(r.vy < 25 && r.av < 1.0f && r.av > 0);
  us[0] = OBST_STOP_CM; r = run(1, 0, 25, 0, false, us); CHECK(r.vy == 0 && r.av == 0);
  us[0] = 200; r = run(1, 0, 25, 0, false, us); CHECK(r.vy > 0 && r.vy <= ROS_ACC_CM_S2 * DT + 1e-4f);   // halangan hilang: mulai dari 0 lewat slew, tidak melompat
}

// ---------------- R-E5/R-E6/R-E11: format pesan ----------------
TEST(test_RE5_odom_format_and_worst_case_length) {
  RosOdom o; o.x = 123.46f; o.y = -7.04f; o.yawDeg = 450.0f; o.vx = 1.25f; o.vy = -2.5f; o.w = 30.0f; o.gz = -29.5f; o.fl = ROSFL_JUMP | ROSFL_IMU;
  char b[96]; size_t n = rosFormatOdom(b, sizeof b, 7, 123456, o);
  CHECK(n > 0 && n == strlen(b));
  CHECK_MSG(!strcmp(b, "{\"o\":[7,123456,123.5,-7.0,90.00,1.2,-2.5,30.0,-29.5,72]}\n") || !strcmp(b, "{\"o\":[7,123456,123.5,-7.0,90.00,1.3,-2.5,30.0,-29.5,72]}\n"), b);
  RosOdom w; w.x = -1e9f; w.y = -1e9f; w.yawDeg = -179.999f; w.vx = w.vy = w.w = w.gz = -1e9f; w.fl = 255;   // semua ekstrem: harus tetap muat
  n = rosFormatOdom(b, sizeof b, 4294967295u, 4294967295u, w);
  CHECK_MSG(n > 0 && n <= ROS_ODOM_MAX_LEN, std::to_string(n));
  RosOdom nn; nn.x = NAN; nn.vy = INFINITY; n = rosFormatOdom(b, sizeof b, 1, 1, nn); CHECK(n > 0 && !strstr(b, "nan") && !strstr(b, "inf"));
  char tiny[20]; CHECK(rosFormatOdom(tiny, sizeof tiny, 1, 1, o) == 0);           // buffer kecil: tidak ada pesan terpotong
  CHECK(50 * ROS_ODOM_MAX_LEN < 4600);                                            // 50 Hz x 90 B <= 4,5 KB/s
}
TEST(test_RE5_seq_increments_and_drops_are_counted) {
  fresh(); uint32_t a = rosOdomNextSeq(), b = rosOdomNextSeq(); CHECK(b == a + 1);
  uint32_t d0 = rosDropped(); rosCountDrop(); rosCountDrop(); CHECK(rosDropped() == d0 + 2);
}
TEST(test_RE7_jump_and_reset_flags_stick_until_sent) {
  fresh(); RosOdom o; o.fl = ROSFL_IMU; rosOdomSet(o);
  RosOdom p; CHECK(rosOdomPeek(p)); CHECK((p.fl & (ROSFL_JUMP | ROSFL_RESET)) == 0);
  rosOdomMark(true, false); CHECK(rosOdomPeek(p)); CHECK(p.fl & ROSFL_JUMP); CHECK(!(p.fl & ROSFL_RESET));
  CHECK(rosOdomPeek(p)); CHECK(p.fl & ROSFL_JUMP);                                // pesan dibuang (tidak ada rosOdomSent): bit tetap menempel
  rosOdomMark(false, true); rosOdomPeek(p); CHECK((p.fl & ROSFL_JUMP) && (p.fl & ROSFL_RESET));
  rosOdomSent(p.fl); rosOdomPeek(p); CHECK((p.fl & (ROSFL_JUMP | ROSFL_RESET)) == 0);   // terkirim: bersih
  CHECK(p.fl & ROSFL_IMU);                                                        // bit status biasa tidak ikut dibersihkan
}
TEST(test_RE6_status_message_has_protocol_version_and_all_fields) {
  RosStatus s; s.q = 5; s.ms = 999; s.mode = 5; s.ros = true; s.sf = 3; s.pl = true; s.us[0] = 41.25f; s.us[1] = -1; s.us[2] = 8.0f; s.uv[0] = s.uv[2] = true;
  s.ir = 5; s.av = 0.5f; s.et = 0.9f; s.bat = -1; s.gp = true; s.pad = true; s.ofl = 12; s.denyCode = ROS_DENY_CODE; s.denySeq = 3;
  s.wp = 3; s.ph = 5; s.h = true; s.ar = 4;
  char b[320]; size_t n = rosFormatStatus(b, sizeof b, s);
  CHECK(n > 0 && n == strlen(b) && n < 320);
  CHECK(strstr(b, "\"pl\":1,\"wp\":3,\"ph\":5,\"h\":1,\"ar\":4,\"us\""));   // v2: field baru ditambahkan, urutan lama tetap
  CHECK(strstr(b, "{\"s\":{\"pv\":2,\"q\":5,\"ms\":999,\"mode\":5,\"ros\":1,"));   // R-E11: pv di setiap 's'
  CHECK(strstr(b, "\"sf\":3,\"pl\":1,")); CHECK(strstr(b, "\"uv\":[1,0,1]")); CHECK(strstr(b, "\"ir\":5"));
  CHECK(strstr(b, "\"av\":0.50,\"et\":0.90")); CHECK(strstr(b, "\"gp\":1,\"pad\":1,\"ofl\":12,\"deny\":[9,3]}}\n"));   // R-E10: gp = status gripper
  CHECK(ROS_PROTO_VER == 2);
  CHECK(rosFormatStatus(b, 40, s) == 0);                                          // terpotong -> tidak dikirim
}
TEST(test_RE6_bandwidth_budget_fits_60_percent) {
  const double B = 460800.0 / 10.0;                                               // 8N1: 10 bit per byte
  const double FULL_TLM = 1721;                                                   // terukur di host (telemetri penuh tipikal, 16 WP + 4 rute); lihat laporan
  double ros = ROS_ODOM_HZ * (double)ROS_ODOM_MAX_LEN + ROS_STATUS_HZ * 320.0 + ROS_FULL_TLM_HZ * FULL_TLM;
  CHECK_MSG(ros <= 0.60 * B, std::to_string(ros));                                // batas atas (pesan sebesar-besarnya)
}

// ---------------- R-E7: penulis pose di mode ROS ----------------
TEST(test_RE7_ramp_snap_disabled_in_ros_mode_and_flags_jump_otherwise) {
  host_store_clear(); host_set_millis(1000);
  navCancel(); navSetPoseValid(true); navSetPoseDegraded(false); navResetOdom(); navSetRosMode(false); navTakePoseJump();
  for (int i = 1; i <= MAX_WP; i++) { wpDelete(i); navRampMark(i, false); }
  wpSet(1, 3.0f, 0.0f, 0.0f, false); navRampMark(1, true);
  navSetRosMode(true);
  float x, y; CHECK(!navRampSnap(RAMP_SNAP_TOL_CM)); navPose(x, y); CHECK_NEAR(x, 0, 1e-6);   // mode ROS: pose tidak digeser
  CHECK(!navTakePoseJump());                                                      // dan tidak ada flag
  navSetRosMode(false);
  CHECK(navRampSnap(RAMP_SNAP_TOL_CM)); navPose(x, y); CHECK_NEAR(x, 3.0, 1e-6);  // di luar mode ROS: snap tetap jalan (perilaku lama)...
  CHECK(navTakePoseJump()); CHECK(!navTakePoseJump());                            // ...tetapi diberi flag pose_jump (sekali)
  navRampMark(1, false); wpDelete(1); navResetOdom();
}
TEST(test_RE7_dead_reckoning_is_smooth_in_ros_mode) {
  host_store_clear(); host_set_millis(1000);
  navCancel(); navSetPoseValid(true); navSetPoseDegraded(false); navResetOdom(); navSetRosMode(true); navTakePoseJump();
  float wv[3], px0 = 0, py0 = 0, x, y, maxStep = 0; kinInverse(0, 20, 0, wv);
  for (int i = 0; i < 100; i++) { navOdom(wv, 0.0f, DT, 0, 0, 1.0f, false); navPose(x, y); maxStep = fmaxf(maxStep, hypotf(x - px0, y - py0)); px0 = x; py0 = y; }
  CHECK(maxStep < 0.5f);                                                          // penerimaan: tidak ada loncatan > 0,5 cm antar pesan
  CHECK(!navTakePoseJump());
  navSetRosMode(false);
}

// ---------------- HOLD_VISION: vel tanpa mode ROS ----------------
TEST(test_hold_vel_accepted_without_ros_mode_and_expires) {
  fresh(); rosPostVel(0, 20, 0, false); host_advance_ms(10);
  RosCmd r = tick(); CHECK_MSG(r.vx == 0 && r.vy == 0, "di luar hold dan ROS: tidak ada gerak");
  rosSetHold(true);
  CHECK_MSG(tick().vy == 0, "vel sebelum hold dibuang");
  rosPostVel(0, 20, 0, false); r = tick(); CHECK(r.vy > 0); CHECK(rosVelFresh(millis()));
  for (int i = 0; i < 20; i++) r = tick();
  CHECK_MSG(r.vy == 0 && !rosVelFresh(millis()), "vel basi > 200 ms -> nol");
  rosPostVel(0, 20, 0, false); tick(); rosSetHold(false);
  r = tick(); CHECK_MSG(r.vx == 0 && r.vy == 0 && r.w == 0, "keluar hold -> nol");
  CHECK(!rosActive());
}
TEST(test_hold_vel_still_limited_by_front_ultrasonic) {
  fresh(); rosSetHold(true); const float near_[3] = {OBST_STOP_CM, 200, 200};
  rosPostVel(0, 20, 0, false); RosCmd r = tick(near_, ALL_OK);
  CHECK_MSG(r.vy == 0 && r.av < 1.0f, "pembatas ultrasonik tetap aktif saat hold");
  rosSetHold(false);
}

TEST(test_hold_zero_vel_stream_is_not_activity_but_nonzero_is) {
  fresh(); rosSetHold(true);
  rosPostVel(0, 0, 0, false); tick();
  CHECK_MSG(rosVelFresh(millis()) && !rosVelActive(millis()), "vel nol segar (bridge 25 Hz) bukan aktivitas");
  rosPostVel(0, 0.4f, 0.4f, false); tick(); CHECK_MSG(!rosVelActive(millis()), "di bawah epsilon dianggap nol");
  rosPostVel(0, 20, 0, false); tick(); CHECK(rosVelActive(millis()));
  rosPostVel(0, 0, 10, false); tick(); CHECK_MSG(rosVelActive(millis()), "putar saja juga aktivitas");
  for (int i = 0; i < 20; i++) tick();
  CHECK_MSG(!rosVelActive(millis()), "vel basi bukan aktivitas");
  rosSetHold(false);
}
