#include "rosmode.h"

static portMUX_TYPE rmux = portMUX_INITIALIZER_UNLOCKED;
static const float D2R = (float)M_PI / 180.0f;

// ---------------- R-E1: validasi ----------------
bool rosNumOk(float v, float lim) { return isfinite(v) && fabsf(v) <= lim; }
bool rosVelValid(float vx, float vy, float w) {
  return rosNumOk(vx, ROS_VEL_INPUT_MAX) && rosNumOk(vy, ROS_VEL_INPUT_MAX) && rosNumOk(w, ROS_VEL_INPUT_MAX);
}
bool rosTlmHzValid(long hz) { return hz >= 0 && hz <= 10; }

// ---------------- permintaan lintas-thread ----------------
struct PendVel { float vx = 0, vy = 0, w = 0; bool ap = false; uint32_t ms = 0; uint32_t seq = 0; };
static int8_t  pendOn = -1;                 // -1 tidak ada, 0 keluar, 1 masuk
static PendVel pv;
static int8_t  tlmHz = -1;                  // -1 = default menurut mode

static volatile bool holdFlag = false;       // HOLD_VISION (ditulis task kontrol saja)
static volatile bool onFlag = false;        // mode ROS aktif (ditulis task kontrol saja)
// keadaan pengendali (task kontrol saja)
static float curVx = 0, curVy = 0, curW = 0;
static float tgVx = 0, tgVy = 0, tgW = 0; static bool tgAp = false;
static uint32_t velMs = 0, seqSeen = 0; static bool haveVel = false;

void rosPostOn(bool on) { portENTER_CRITICAL(&rmux); pendOn = on ? 1 : 0; portEXIT_CRITICAL(&rmux); }
bool rosPostVel(float vx, float vy, float w, bool ap) {
  if (!rosVelValid(vx, vy, w)) return false;
  uint32_t now = millis();
  portENTER_CRITICAL(&rmux); pv.vx = vx; pv.vy = vy; pv.w = w; pv.ap = ap; pv.ms = now; pv.seq++; portEXIT_CRITICAL(&rmux);
  return true;
}
bool rosPostTlm(long hz) { if (!rosTlmHzValid(hz)) return false; tlmHz = (int8_t)hz; return true; }
bool rosActive() { return onFlag; }
int  rosFullTlmHz() { int h = tlmHz; return h >= 0 ? h : (onFlag ? ROS_FULL_TLM_HZ : ROS_FULL_TLM_HZ_IDLE); }

// ---------------- R-E2: state machine ----------------
static void zeroCtl() { curVx = curVy = curW = 0; tgVx = tgVy = tgW = 0; tgAp = false; haveVel = false; }
void rosSetHold(bool on) {
  if (on == holdFlag) return;
  holdFlag = on; zeroCtl(); velMs = 0;
  portENTER_CRITICAL(&rmux); seqSeen = pv.seq; portEXIT_CRITICAL(&rmux);      // vel sebelum hold tidak berlaku
}
bool rosVelActive(uint32_t nowMs) {
  if (!rosVelFresh(nowMs)) return false;
  return fabsf(tgVx) > ROS_ACTIVE_EPS_CM_S || fabsf(tgVy) > ROS_ACTIVE_EPS_CM_S || fabsf(tgW) > ROS_ACTIVE_EPS_DEG_S * D2R;
}
bool rosVelFresh(uint32_t nowMs) { return (onFlag || holdFlag) && haveVel && (int32_t)(nowMs - velMs) <= (int32_t)ROS_CMD_TIMEOUT_MS; }

RosEvt rosUpdateState(const RosIn& in) {
  RosEvt ev;
  int8_t req;
  portENTER_CRITICAL(&rmux); req = pendOn; pendOn = -1; uint32_t seqNow = pv.seq; portEXIT_CRITICAL(&rmux);

  bool hbFresh = in.hbSerialMs != 0 && (int32_t)(in.nowMs - in.hbSerialMs) <= (int32_t)ROS_HB_TIMEOUT_MS;   // selisih bertanda: detak boleh "lebih baru" dari nowMs
  // sebab keluar / penolak masuk, urut menurut prioritas pelaporan
  uint8_t why = ROSX_NONE;
  if (in.stopReq) why = ROSX_STOP;
  else if (in.padOverride || in.padLost) why = ROSX_PAD;
  else if (in.tripped) why = ROSX_SAFETY;
  else if (!hbFresh) why = ROSX_HB;
  else if (in.poseLost) why = ROSX_POSE;
  else if (in.navBusy || in.testBusy) why = ROSX_BUSY;

  if (onFlag) {
    if (!why && req == 0) why = ROSX_CMD;
    if (why) { onFlag = false; zeroCtl(); ev.exited = true; ev.exitWhy = why; }
  } else if (req == 1) {
    if (why) ev.denied = true;                                   // §4.1: ditolak (kode deny dipasang pemanggil)
    else { onFlag = true; zeroCtl(); seqSeen = seqNow; ev.entered = true; }   // 'vel' lama sebelum masuk diabaikan
  }
  ev.on = onFlag;
  return ev;
}

// ---------------- R-E8: pembatas ultrasonik (hanya membatasi) ----------------
static float brakeLim(float d, float stopCm) {
  float room = d - stopCm;
  return room <= 0 ? 0.0f : sqrtf(2.0f * ROS_AVOID_DECEL_CM_S2 * room);
}
void rosLimitAvoid(float& vx, float& vy, bool ap, const float us[3], const bool ok[3]) {
  float frontStop = ap ? ROS_APPROACH_FRONT_MIN_CM : OBST_STOP_CM;
  if (vy > 0 && ok[0]) vy = fminf(vy, brakeLim(us[0], frontStop));            // depan = sumbu +y
  if (vx > 0 && ok[2]) vx = fminf(vx, brakeLim(us[2], SIDE_MIN_CM));          // kanan = +x (indeks 2)
  if (vx < 0 && ok[1]) vx = -fminf(-vx, brakeLim(us[1], SIDE_MIN_CM));        // kiri = -x (indeks 1)
}

// ---------------- R-E3/R-E4: kecepatan ----------------
static void capMag(float& x, float& y, float cap) {
  float m = hypotf(x, y);
  if (m > cap && m > 1e-6f) { float k = cap / m; x *= k; y *= k; }
}

RosCmd rosCommand(uint32_t nowMs, float dt, bool advance, const float us[3], const bool ok[3]) {
  RosCmd o;
  if (!onFlag && !holdFlag) return o;
  PendVel p; portENTER_CRITICAL(&rmux); p = pv; portEXIT_CRITICAL(&rmux);
  if (p.seq != seqSeen) { seqSeen = p.seq; tgVx = p.vx; tgVy = p.vy; tgW = p.w * D2R; tgAp = p.ap; velMs = p.ms; haveVel = true; }

  bool fresh = haveVel && (int32_t)(nowMs - velMs) <= (int32_t)ROS_CMD_TIMEOUT_MS;
  float vcap = tgAp ? fminf(ROS_VMAX_CM_S, ROS_APPROACH_VMAX_CM_S) : ROS_VMAX_CM_S;   // ap=1: pendekatan pelan (konservatif: seluruh translasi)
  if (!fresh) { curVx = curVy = curW = 0; tgVx = tgVy = tgW = 0; }                    // R-E4: kedaluwarsa -> 0 seketika (tanpa slew; PID motor yang meredam), tetap di mode ROS
  else {
    float tx = tgVx, ty = tgVy, tw = tgW;
    capMag(tx, ty, vcap);                                                              // S8: Pi tidak dipercaya, clamp di sini
    float wmax = ROS_WMAX_DEG_S * D2R; tw = constrain(tw, -wmax, wmax);
    if (advance && dt > 0) {                                                           // slew hanya di tick penuh
      float dx = tx - curVx, dy = ty - curVy, dm = hypotf(dx, dy), st = ROS_ACC_CM_S2 * dt;
      if (dm > st) { curVx += dx * (st / dm); curVy += dy * (st / dm); } else { curVx = tx; curVy = ty; }
      float sw = ROS_ALPHA_DEG_S2 * D2R * dt;
      curW += constrain(tw - curW, -sw, sw);
    }
    capMag(curVx, curVy, vcap);                                                        // batas keras (mis. ap baru menyala)
    curW = constrain(curW, -wmax, wmax);
  }
  float bx = curVx, by = curVy, before = hypotf(bx, by);
  rosLimitAvoid(curVx, curVy, tgAp, us, ok);                                           // keadaan slew = keluaran terbatas: tanpa lonjakan saat halangan hilang
  o.vx = curVx; o.vy = curVy; o.w = curW;
  o.av = before > 0.01f ? hypotf(curVx, curVy) / before : 1.0f;
  return o;
}

void rosReset() {
  portENTER_CRITICAL(&rmux); pendOn = -1; pv = PendVel(); portEXIT_CRITICAL(&rmux);
  onFlag = false; holdFlag = false; tlmHz = -1; zeroCtl(); velMs = 0; seqSeen = 0;
}

// ---------------- R-E5/R-E7: odometri cepat ----------------
static RosOdom odomSnap; static bool odomHave = false; static uint8_t stickyFl = 0;
static uint32_t odomSeq = 0, dropped = 0;

void rosOdomSet(const RosOdom& o) { portENTER_CRITICAL(&rmux); odomSnap = o; odomHave = true; portEXIT_CRITICAL(&rmux); }
void rosOdomMark(bool jump, bool reset) {
  portENTER_CRITICAL(&rmux); if (jump) stickyFl |= ROSFL_JUMP; if (reset) stickyFl |= ROSFL_RESET; portEXIT_CRITICAL(&rmux);
}
bool rosOdomPeek(RosOdom& o) {
  portENTER_CRITICAL(&rmux); bool h = odomHave; o = odomSnap; o.fl |= stickyFl; portEXIT_CRITICAL(&rmux);
  return h;
}
void rosOdomSent(uint8_t fl) { portENTER_CRITICAL(&rmux); stickyFl &= ~(fl & (ROSFL_JUMP | ROSFL_RESET)); portEXIT_CRITICAL(&rmux); }
uint32_t rosOdomNextSeq() { return ++odomSeq; }
void     rosCountDrop()   { dropped++; }
uint32_t rosDropped()     { return dropped; }

static float sat(float v, float lim) { return isfinite(v) ? constrain(v, -lim, lim) : 0.0f; }   // menjaga panjang pesan <= ROS_ODOM_MAX_LEN

size_t rosFormatOdom(char* buf, size_t cap, uint32_t seq, uint32_t ms, const RosOdom& o) {
  float yaw = isfinite(o.yawDeg) ? o.yawDeg : 0.0f;
  while (yaw > 180.0f) yaw -= 360.0f;
  while (yaw <= -180.0f) yaw += 360.0f;
  int n = snprintf(buf, cap, "{\"o\":[%lu,%lu,%.1f,%.1f,%.2f,%.1f,%.1f,%.1f,%.1f,%u]}\n",
                   (unsigned long)seq, (unsigned long)ms, sat(o.x, 99999.0f), sat(o.y, 99999.0f), yaw,
                   sat(o.vx, 999.0f), sat(o.vy, 999.0f), sat(o.w, 999.0f), sat(o.gz, 999.0f), (unsigned)o.fl);
  return (n > 0 && (size_t)n < cap && (size_t)n <= ROS_ODOM_MAX_LEN) ? (size_t)n : 0;
}

// ---------------- R-E6/R-E11: status ----------------
size_t rosFormatStatus(char* buf, size_t cap, const RosStatus& s) {
  int n = snprintf(buf, cap,
    "{\"s\":{\"pv\":%u,\"q\":%lu,\"ms\":%lu,\"mode\":%u,\"ros\":%u,\"arm\":%u,\"sf\":%u,\"pl\":%u,\"wp\":%u,\"ph\":%u,\"h\":%u,\"ar\":%lu,"
    "\"us\":[%.1f,%.1f,%.1f],\"uv\":[%u,%u,%u],\"ir\":%u,\"av\":%.2f,\"et\":%.2f,\"bat\":%.1f,\"gp\":%u,\"pad\":%u,\"ofl\":%lu,\"deny\":[%u,%u]}}\n",
    (unsigned)ROS_PROTO_VER, (unsigned long)s.q, (unsigned long)s.ms, (unsigned)s.mode, s.ros ? 1u : 0u, s.arm ? 1u : 0u, (unsigned)s.sf, s.pl ? 1u : 0u,
    (unsigned)s.wp, (unsigned)s.ph, s.h ? 1u : 0u, (unsigned long)s.ar,
    sat(s.us[0], 9999.0f), sat(s.us[1], 9999.0f), sat(s.us[2], 9999.0f), s.uv[0] ? 1u : 0u, s.uv[1] ? 1u : 0u, s.uv[2] ? 1u : 0u,
    (unsigned)s.ir, sat(s.av, 99.0f), sat(s.et, 99.0f), sat(s.bat, 999.0f), s.gp ? 1u : 0u, s.pad ? 1u : 0u, (unsigned long)s.ofl, (unsigned)s.denyCode, (unsigned)s.denySeq);
  return (n > 0 && (size_t)n < cap) ? (size_t)n : 0;
}
