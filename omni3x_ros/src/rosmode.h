#pragma once
// Mode ROS di firmware (PRD ESP ROS: R-E1..R-E11).
// Modul ini hanya logika + keadaan: validasi perintah, state machine, kecepatan (clamp, slew, kedaluwarsa, pembatas ultrasonik),
// serta format pesan 'o' dan 's'. Tidak menggerakkan roda: hanya controlTask yang memakai hasilnya (DESIGN S1).
// Satuan antarmuka luar: cm, cm/s, deg/s, ms. Frame badan: +x kanan, +y depan, w positif = putar kiri (searah jog 5).
// Keluaran rosCommand(): vx, vy (cm/s) dan w (rad/s, satuan internal kontrol).
#include "config.h"

// ---- R-E1: validasi (murni, dites di host) ----
bool rosNumOk(float v, float lim);                       // terbatas (bukan NaN/inf) dan |v| <= lim
bool rosVelValid(float vx, float vy, float w);           // tiga-tiganya lolos rosNumOk(., ROS_VEL_INPUT_MAX)
bool rosTlmHzValid(long hz);                             // 0..10

// ---- Core 0 (handleMsg) -> Core 1 (task kontrol): hanya mengisi permintaan ----
void rosPostOn(bool on);                                 // 'ros': diproses rosUpdateState()
bool rosPostVel(float vx, float vy, float w, bool ap);   // 'vel': false bila nilai tidak lolos (pertahanan berlapis, S8)
bool rosPostTlm(long hz);                                // 'tlm' full_hz: false bila di luar 0..10
void rosSetHold(bool on);                               // HOLD_VISION: rosCommand() aktif tanpa mode ROS; nol dan buang vel lama saat masuk/keluar
bool rosVelActive(uint32_t nowMs);                       // vel segar DAN tidak nol (> ROS_ACTIVE_EPS_*): satu-satunya tanda aktivitas yang menunda timeout hold; vel nol terus-menerus dari bridge bukan aktivitas
bool rosVelFresh(uint32_t nowMs);                        // ada vel segar (<= ROS_CMD_TIMEOUT_MS): tanda aktivitas Pi
bool rosActive();                                        // mode ROS aktif (dibaca lintas-thread)
int  rosFullTlmHz();                                     // laju telemetri penuh di serial: nilai 'tlm' bila pernah diset, kalau tidak default mode

// ---- R-E2: state machine (dipanggil tiap iterasi task kontrol) ----
enum RosExit : uint8_t { ROSX_NONE = 0, ROSX_CMD = 1, ROSX_STOP = 2, ROSX_PAD = 3, ROSX_SAFETY = 4, ROSX_HB = 5, ROSX_POSE = 6, ROSX_BUSY = 7 };
struct RosIn {
  uint32_t nowMs = 0;
  uint32_t hbSerialMs = 0;      // g_hbSerialMs (detak kabel; 0 = belum pernah)
  bool stopReq = false;         // STOP (rq.cancel / estop)
  bool padOverride = false;     // stik atau tombol B (S2)
  bool padLost = false;         // gamepad lepas / fail-safe
  bool tripped = false;         // pengaman terkunci
  bool poseLost = false;        // posisi tidak valid / IMU reset (S5)
  bool navBusy = false;         // navigasi, rute, atau jalan-terus berjalan
  bool testBusy = false;        // tes gerak atau auto-tune berjalan
};
struct RosEvt { bool on = false; bool entered = false; bool exited = false; bool denied = false; uint8_t exitWhy = ROSX_NONE; };
RosEvt rosUpdateState(const RosIn& in);

// ---- R-E3/R-E4/R-E8: kecepatan ----
struct RosCmd { float vx = 0, vy = 0, w = 0; float av = 1.0f; };   // cm/s, cm/s, rad/s; av = faktor pembatas ultrasonik (1 = bebas)
// advance = tick PID penuh (slew hanya maju di tick penuh). us/ok = median ultrasonik (depan, kiri, kanan).
RosCmd rosCommand(uint32_t nowMs, float dt, bool advance, const float us[3], const bool ok[3]);
// R-E8: pembatas murni. Hanya memperkecil komponen yang menuju halangan; tidak pernah menggeser atau mengemudi.
// Profil: v <= sqrt(2 * ROS_AVOID_DECEL * (jarak - ambang)). Ambang: depan OBST_STOP_CM (ap: ROS_APPROACH_FRONT_MIN_CM), sisi SIDE_MIN_CM.
void rosLimitAvoid(float& vx, float& vy, bool ap, const float us[3], const bool ok[3]);
void rosReset();                                         // kembalikan semua keadaan (tes host)

// ---- R-E5/R-E7: odometri cepat ----
// fl: bit0 slip, bit1 stuck, bit2 pose_degraded, bit3 pose_jump, bit4 odom_reset, bit5 terrain bukan FLAT, bit6 imu_ok
enum : uint8_t { ROSFL_SLIP = 1, ROSFL_STUCK = 2, ROSFL_DEGR = 4, ROSFL_JUMP = 8, ROSFL_RESET = 16, ROSFL_TERRAIN = 32, ROSFL_IMU = 64 };
struct RosOdom { float x = 0, y = 0, yawDeg = 0, vx = 0, vy = 0, w = 0, gz = 0; uint8_t fl = 0; };
void   rosOdomSet(const RosOdom& o);                     // task kontrol, tiap tick penuh
void   rosOdomMark(bool jump, bool reset);               // pose digeser diskret / titik 0: bit menempel sampai pesan 'o' terkirim
bool   rosOdomPeek(RosOdom& o);                          // false bila belum ada data; fl sudah digabung dengan bit menempel
void   rosOdomSent(uint8_t fl);                          // bersihkan bit menempel yang sudah terkirim
uint32_t rosOdomNextSeq();                               // seq naik tiap percobaan kirim (celah seq = pesan dibuang)
void     rosCountDrop();
uint32_t rosDropped();                                   // ofl
size_t rosFormatOdom(char* buf, size_t cap, uint32_t seq, uint32_t ms, const RosOdom& o);   // 0 bila tidak muat (cap atau ROS_ODOM_MAX_LEN)

// ---- R-E6/R-E11: pesan status 's' ----
struct RosStatus {
  uint32_t q = 0, ms = 0;
  uint8_t mode = 0, sf = 0, ir = 0, denyCode = 0, denySeq = 0;
  uint8_t wp = 0, ph = 0; bool h = false; uint32_t ar = 0;   // v2: waypoint aktif, phase, hold, arrival_seq
  bool ros = false, arm = false, pl = false, gp = false, pad = false;
  float us[3] = {-1, -1, -1}; bool uv[3] = {false, false, false};
  float av = 1.0f, et = 1.0f, bat = -1;
  uint32_t ofl = 0;
};
size_t rosFormatStatus(char* buf, size_t cap, const RosStatus& s);   // 0 bila tidak muat
