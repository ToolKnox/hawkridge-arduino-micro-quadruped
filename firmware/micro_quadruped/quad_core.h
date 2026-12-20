// Micro Quadruped firmware by Hawkridge (MIT licence, see ../LICENSE).
//
// Hardware-free logic: leg kinematics, servo calibration, the creep gait, the serial command set and the motion
// state machine. The sketch (micro_quadruped.ino) only moves bytes and servo pulses; the host tests in
// ../host-tests include this same file.
//
// Frames used here
//   body frame: origin in the middle between the four hip1 axes, x to the right, y up, z forward (mm).
//   leg frame:  origin on the leg's hip1 axis, x away from the body (both sides), y up, z forward on the front legs
//               and backward on the back legs (the back legs are the mirror image of the front legs).
// Joint angles (degrees, 0 = the calibrated zero: hip square to the body, leg straight and hanging down)
//   hip1 > 0: the foot swings in under the body.  hip2 > 0: the upper link swings towards -z of the leg frame.
//   knee <= 0: the knee bends (it never bends the other way).
// Servo angle = zero[channel] + dir[channel] * joint angle.
#ifndef QUAD_CORE_H
#define QUAD_CORE_H

#include <stdint.h>
#include <string.h>
#include <math.h>
#include "quad_config.h"

#if defined(__AVR__)
#include <avr/pgmspace.h>
#define QTXT(s) PSTR(s)
#define QTXT_AT(p) ((char)pgm_read_byte(p))
#else
#define QTXT(s) (s)
#define QTXT_AT(p) (*(p))
#endif

namespace quad {

static const float kDeg = 57.2957795f;  // degrees per radian

// Wrap-safe millis() helpers (millis() rolls over after about 49.7 days).
inline uint32_t since(uint32_t now, uint32_t start) { return (uint32_t)(now - start); }
inline bool reached(uint32_t now, uint32_t start, uint32_t span) { return since(now, start) >= span; }

// ---- Legs and channels ----------------------------------------------------------------------------------------
enum { RF = 0, LF = 1, RB = 2, LB = 3 };          // leg number; channel = leg * 3 + joint
enum { HIP1 = 0, HIP2 = 1, KNEE = 2 };
inline int8_t sideOf(uint8_t leg) { return (leg == RF || leg == RB) ? 1 : -1; }  // +1 right, -1 left
inline int8_t endOf(uint8_t leg) { return (leg == RF || leg == LF) ? 1 : -1; }   // +1 front, -1 back

struct Vec3 { float x, y, z; };
struct LegAngles { float hip1, hip2, knee; };

// Foot position in the leg frame -> joint angles. Returns false when the foot is outside the reachable shell.
inline bool legInverse(const Vec3& p, LegAngles& q) {
  const float ofs2 = QC_HIP_OFS * QC_HIP_OFS;
  const float r2 = p.x * p.x + p.y * p.y;
  if (!(r2 > ofs2)) return false;
  const float drop = sqrt(r2 - ofs2);          // foot distance below hip2, measured in the leg plane
  const float reach = sqrt(drop * drop + p.z * p.z);
  if (!(reach < QC_UPPER + QC_LOWER - QC_REACH_MARGIN) || !(reach > QC_REACH_MIN)) return false;
  const float outward = atan2(p.y, p.x) + atan2(drop, QC_HIP_OFS);
  float c = (reach * reach - QC_UPPER * QC_UPPER - QC_LOWER * QC_LOWER) / (2.0f * QC_UPPER * QC_LOWER);
  if (c > 1.0f) c = 1.0f;
  if (c < -1.0f) c = -1.0f;
  const float bend = -acos(c);
  const float upper = atan2(-p.z, drop) - atan2(QC_LOWER * sin(bend), QC_UPPER + QC_LOWER * cos(bend));
  q.hip1 = -outward * kDeg;
  q.hip2 = upper * kDeg;
  q.knee = bend * kDeg;
  return true;
}

// Joint angles -> foot position in the leg frame (used by the tests to check legInverse).
inline Vec3 legForward(const LegAngles& q) {
  const float a = -q.hip1 / kDeg, b = q.hip2 / kDeg, k = q.knee / kDeg;
  const float drop = QC_UPPER * cos(b) + QC_LOWER * cos(b + k);
  Vec3 p;
  p.x = QC_HIP_OFS * cos(a) + drop * sin(a);
  p.y = QC_HIP_OFS * sin(a) - drop * cos(a);
  p.z = -(QC_UPPER * sin(b) + QC_LOWER * sin(b + k));
  return p;
}

inline bool anglesAllowed(const LegAngles& q) {
  return fabs(q.hip1) <= QC_LIM_HIP1 && fabs(q.hip2) <= QC_LIM_HIP2 && q.knee <= 0.0f && q.knee >= -QC_LIM_KNEE;
}

inline Vec3 bodyToLeg(uint8_t leg, const Vec3& b) {
  Vec3 p;
  p.x = (b.x - sideOf(leg) * (QC_BODY_W * 0.5f)) * sideOf(leg);
  p.y = b.y;
  p.z = (b.z - endOf(leg) * (QC_BODY_L * 0.5f)) * endOf(leg);
  return p;
}

// Foot position (body frame) of the stand pose at a body height.
inline Vec3 standFoot(uint8_t leg, float height) {
  Vec3 b;
  b.x = sideOf(leg) * (QC_BODY_W * 0.5f + QC_FOOT_OUT);
  b.y = -height;
  b.z = endOf(leg) * (QC_BODY_L * 0.5f);
  return b;
}
inline void standPose(float height, Vec3 feet[4]) {
  for (uint8_t i = 0; i < 4; i++) feet[i] = standFoot(i, height);
}

// ---- Calibration and its EEPROM record ------------------------------------------------------------------------
struct Calibration {
  uint8_t zero[12];
  int8_t dir[12];
  void setDefaults() {
    for (uint8_t i = 0; i < 12; i++) { zero[i] = QC_DEFAULT_ZERO[i]; dir[i] = QC_DEFAULT_DIR[i]; }
  }
};

inline float jointOf(const LegAngles& q, uint8_t j) { return j == HIP1 ? q.hip1 : (j == HIP2 ? q.hip2 : q.knee); }

// Body-frame feet -> 12 servo angles. Fails (and leaves deg untouched in meaning) on any limit or reach problem.
inline bool feetToServos(const Vec3 feet[4], const Calibration& cal, float deg[12]) {
  float tmp[12];
  for (uint8_t leg = 0; leg < 4; leg++) {
    LegAngles q;
    if (!legInverse(bodyToLeg(leg, feet[leg]), q) || !anglesAllowed(q)) return false;
    for (uint8_t j = 0; j < 3; j++) {
      const uint8_t ch = leg * 3 + j;
      const float d = cal.zero[ch] + cal.dir[ch] * jointOf(q, j);
      if (!(d >= 0.0f && d <= 180.0f)) return false;
      tmp[ch] = d;
    }
  }
  memcpy(deg, tmp, sizeof(tmp));
  return true;
}

// Record: 'H' 'Q' version zero[12] dirmask(lo,hi) fletcher(a,b) = 19 bytes at EEPROM address 0.
static const uint8_t kRecordLen = 19;
static const uint8_t kRecordVersion = 1;
inline void fletcher16(const uint8_t* p, uint8_t n, uint8_t& a, uint8_t& b) {
  uint16_t s1 = 0, s2 = 0;
  for (uint8_t i = 0; i < n; i++) { s1 = (s1 + p[i]) % 255; s2 = (s2 + s1) % 255; }
  a = (uint8_t)s1; b = (uint8_t)s2;
}
inline void packCalibration(const Calibration& c, uint8_t rec[kRecordLen]) {
  rec[0] = 'H'; rec[1] = 'Q'; rec[2] = kRecordVersion;
  uint16_t mask = 0;
  for (uint8_t i = 0; i < 12; i++) {
    rec[3 + i] = c.zero[i];
    if (c.dir[i] < 0) mask |= (uint16_t)1 << i;
  }
  rec[15] = (uint8_t)(mask & 0xFF); rec[16] = (uint8_t)(mask >> 8);
  fletcher16(rec, 17, rec[17], rec[18]);
}
inline bool unpackCalibration(const uint8_t rec[kRecordLen], Calibration& c) {
  if (rec[0] != 'H' || rec[1] != 'Q' || rec[2] != kRecordVersion) return false;
  uint8_t a, b;
  fletcher16(rec, 17, a, b);
  if (a != rec[17] || b != rec[18]) return false;
  const uint16_t mask = (uint16_t)rec[15] | ((uint16_t)rec[16] << 8);
  if (mask & 0xF000) return false;
  Calibration t;
  for (uint8_t i = 0; i < 12; i++) {
    if (rec[3 + i] > 180) return false;
    t.zero[i] = rec[3 + i];
    t.dir[i] = (mask & ((uint16_t)1 << i)) ? -1 : 1;
  }
  c = t;
  return true;
}

// ---- Creep gait -----------------------------------------------------------------------------------------------
// One leg at a time. Per leg: shift the body over the middle of the other three feet, lift the foot (2/3 of its
// stride forward), set it down (the last 1/3), with a pause after each phase. Walking forward the legs go RF, LB,
// LF, RB; walking backward RB, LF, LB, RF with the strides reversed. The first two legs of the first cycle and the
// last two legs of the last cycle take half a stride, so the feet walk in a diagonal stagger and line up again at
// the end; then the body is centred over all four feet, which is the stand pose again. A stop request ends the
// walk at the next moment all four feet are down ("settle": the legs that lag swing up level, then centre).
enum { SEG_SHIFT = 0, SEG_LIFT, SEG_PLACE, SEG_PAUSE, SEG_CENTRE };
struct Segment {
  Vec3 from[4];
  Vec3 to[4];
  uint16_t ms;
  uint8_t kind;
  uint8_t leg;
};

class GaitPlan {
 public:
  GaitPlan()
      : heading_(1), cycles_(0), stride_(0), height_(60), shiftMs_(0), swingMs_(0), phase_(PH_DONE), bx_(0), bz_(0),
        slot_(0), leg_(0), raised_(0xFF), legStride_(0), stopAsked_(false), settling_(false), queueLen_(0),
        queuePos_(0), placed_(0) {
    for (uint8_t i = 0; i < 4; i++) { gx_[i] = 0; gz_[i] = 0; queue_[i] = 0; queueStride_[i] = 0; }
  }

  void start(int8_t heading, uint8_t cycles, uint8_t stride, uint8_t height, uint16_t speedPct) {
    heading_ = heading < 0 ? -1 : 1;
    cycles_ = cycles;
    stride_ = stride;
    height_ = height;
    shiftMs_ = (uint16_t)((uint32_t)QC_SHIFT_MS * speedPct / 100);
    swingMs_ = (uint16_t)((uint32_t)QC_SWING_MS * speedPct / 100);
    for (uint8_t i = 0; i < 4; i++) {
      const Vec3 f = standFoot(i, 0);
      gx_[i] = f.x; gz_[i] = f.z;
    }
    bx_ = 0; bz_ = 0;
    slot_ = 0; raised_ = 0xFF; stopAsked_ = false; settling_ = false;
    queueLen_ = 0; queuePos_ = 0; placed_ = 0;
    phase_ = PH_SHIFT;
  }

  void requestStop() { stopAsked_ = true; }
  bool stopAsked() const { return stopAsked_; }
  bool settling() const { return settling_; }
  uint16_t placed() const { return placed_; }   // feet set down so far
  uint8_t legAt(uint16_t slot) const {
    static const uint8_t fwd[4] = {RF, LB, LF, RB};
    return heading_ > 0 ? fwd[slot % 4] : fwd[3 - slot % 4];
  }
  // Stride of a planned slot (mm, always positive).
  float plannedStride(uint16_t slot) const {
    const uint16_t cyc = slot / 4, k = slot % 4;
    const float s = stride_;
    if (cycles_ <= 1) return s * 0.5f;
    if (cyc == 0 && k < 2) return s * 0.5f;
    if (cyc == (uint16_t)(cycles_ - 1) && k >= 2) return s * 0.5f;
    return s;
  }
  // Current feet in the body frame.
  void feet(Vec3 out[4]) const {
    for (uint8_t i = 0; i < 4; i++) {
      out[i].x = gx_[i] - bx_;
      out[i].y = -(float)height_ + (i == raised_ ? (float)QC_LIFT_MM : 0.0f);
      out[i].z = gz_[i] - bz_;
    }
  }

  // Produces the next motion segment; false when the walk is over (body centred, stand pose).
  bool next(Segment& s) {
    for (;;) {
      switch (phase_) {
        case PH_SHIFT: {
          if (!settling_ && (stopAsked_ || slot_ >= (uint16_t)cycles_ * 4)) { beginSettle(); continue; }
          if (settling_ && queuePos_ >= queueLen_) { phase_ = PH_CENTRE; continue; }
          leg_ = settling_ ? queue_[queuePos_] : legAt(slot_);
          legStride_ = settling_ ? queueStride_[queuePos_] : plannedStride(slot_);
          feet(s.from);
          float cx = 0, cz = 0;
          for (uint8_t i = 0; i < 4; i++) if (i != leg_) { cx += gx_[i]; cz += gz_[i]; }
          bx_ = cx / 3.0f; bz_ = cz / 3.0f;
          feet(s.to);
          return emit(s, SEG_SHIFT, shiftMs_, PH_AFTER_SHIFT);
        }
        case PH_AFTER_SHIFT:
          if (stopAsked_ && !settling_) { beginSettle(); continue; }   // all feet are down: stop here
          return pause(s, PH_LIFT);
        case PH_LIFT:
          if (stopAsked_ && !settling_) { beginSettle(); continue; }
          feet(s.from);
          gz_[leg_] += heading_ * legStride_ * (2.0f / 3.0f);
          raised_ = leg_;
          feet(s.to);
          return emit(s, SEG_LIFT, swingMs_, PH_AFTER_LIFT);
        case PH_AFTER_LIFT:
          return pause(s, PH_PLACE);          // the foot is up: it is always set down before a stop
        case PH_PLACE:
          feet(s.from);
          gz_[leg_] += heading_ * legStride_ * (1.0f / 3.0f);
          raised_ = 0xFF;
          placed_++;
          feet(s.to);
          if (settling_) queuePos_++; else slot_++;
          return emit(s, SEG_PLACE, swingMs_, PH_AFTER_PLACE);
        case PH_AFTER_PLACE:
          if (stopAsked_ && !settling_) { beginSettle(); continue; }
          return pause(s, PH_SHIFT);
        case PH_CENTRE: {
          feet(s.from);
          float cx = 0, cz = 0;
          for (uint8_t i = 0; i < 4; i++) { cx += gx_[i]; cz += gz_[i]; }
          bx_ = cx / 4.0f; bz_ = cz / 4.0f;
          feet(s.to);
          return emit(s, SEG_CENTRE, shiftMs_, PH_DONE);
        }
        default:
          return false;
      }
    }
  }

 private:
  enum { PH_SHIFT, PH_AFTER_SHIFT, PH_LIFT, PH_AFTER_LIFT, PH_PLACE, PH_AFTER_PLACE, PH_CENTRE, PH_DONE };

  bool emit(Segment& s, uint8_t kind, uint16_t ms, uint8_t then) {
    s.kind = kind; s.ms = ms; s.leg = leg_; phase_ = then;
    return true;
  }
  bool pause(Segment& s, uint8_t then) {
    feet(s.from); feet(s.to);
    return emit(s, SEG_PAUSE, QC_PAUSE_MS, then);
  }
  // Bring every foot level with the one that is furthest ahead, in gait order from the next leg.
  void beginSettle() {
    settling_ = true;
    float ahead = 0;
    for (uint8_t i = 0; i < 4; i++) {
      const float d = heading_ * (gz_[i] - standFoot(i, 0).z);
      if (d > ahead) ahead = d;
    }
    queueLen_ = 0; queuePos_ = 0;
    for (uint8_t k = 0; k < 4; k++) {
      const uint8_t leg = legAt(slot_ + k);
      const float gap = heading_ * (standFoot(leg, 0).z + heading_ * ahead - gz_[leg]);
      if (gap > 0.01f) { queue_[queueLen_] = leg; queueStride_[queueLen_] = gap; queueLen_++; }
    }
    phase_ = PH_SHIFT;
  }

  int8_t heading_;
  uint8_t cycles_, stride_, height_;
  uint16_t shiftMs_, swingMs_;
  uint8_t phase_;
  float gx_[4], gz_[4];   // feet on the ground (x, z), relative to where the body centre started
  float bx_, bz_;         // body centre
  uint16_t slot_;
  uint8_t leg_, raised_;
  float legStride_;
  bool stopAsked_, settling_;
  uint8_t queue_[4], queueLen_, queuePos_;
  float queueStride_[4];
  uint16_t placed_;
};

// Sample every segment of a plan (5 points each) through the kinematics, limits and servo range.
inline bool segmentReachable(const Segment& s, const Calibration& cal) {
  for (uint8_t k = 0; k <= 4; k++) {
    const float t = k * 0.25f;
    Vec3 f[4];
    for (uint8_t i = 0; i < 4; i++) {
      f[i].x = s.from[i].x + (s.to[i].x - s.from[i].x) * t;
      f[i].y = s.from[i].y + (s.to[i].y - s.from[i].y) * t;
      f[i].z = s.from[i].z + (s.to[i].z - s.from[i].z) * t;
    }
    float d[12];
    if (!feetToServos(f, cal, d)) return false;
  }
  return true;
}
inline bool planReachable(GaitPlan plan, const Calibration& cal) {
  Segment s;
  while (plan.next(s)) if (!segmentReachable(s, cal)) return false;
  return true;
}

// ---- I/O seen by the robot ------------------------------------------------------------------------------------
class Port {
 public:
  virtual void put(char c) = 0;
  virtual uint8_t romRead(uint16_t addr) = 0;
  virtual void romWrite(uint16_t addr, uint8_t value) = 0;
};

// ---- The robot: commands, poses, attach sequence, rate limit, walking, idle rest ------------------------------
class Robot {
 public:
  enum Mode { LIMP = 0, ATTACHING, HOLDING, MOVING, WALKING };

  explicit Robot(Port& port) : port_(port) {}

  void boot(uint32_t now) {
    mask_ = 0; attachCount_ = 0;
    mode_ = LIMP;
    poseKind_ = POSE_NONE; atStand_ = false;
    step_ = QC_STEP_DEFAULT; speed_ = QC_SPEED_DEFAULT; height_ = QC_HEIGHT_DEFAULT;
    lineLen_ = 0; lineLong_ = false; lastCr_ = false;
    lastCmd_ = now; lastTick_ = now;
    after_ = AFTER_NONE;
    for (uint8_t i = 0; i < 12; i++) { out_[i] = 90; goal_[i] = 90; }
    uint8_t rec[kRecordLen];
    for (uint8_t i = 0; i < kRecordLen; i++) rec[i] = port_.romRead(i);
    fromRom_ = unpackCalibration(rec, cal_);
    if (!fromRom_) cal_.setDefaults();
    say(QTXT(QUAD_FW_NAME " " QUAD_FW_VERSION " | calibration: "));
    say(fromRom_ ? QTXT("EEPROM") : QTXT("defaults (no valid EEPROM record)"));
    say(QTXT(" | servos off | Type ? for help"));
    endLine();
  }

  // One received byte.
  void feed(char c, uint32_t now) {
    // "Both NL & CR": the LF right after a CR belongs to the same line end. It is not a new key, so it must not stop
    // a walk the CR just started.
    const bool lfAfterCr = c == '\n' && lastCr_;
    lastCr_ = c == '\r';
    if (lfAfterCr) return;
    if (mode_ == WALKING && !gait_.stopAsked()) {
      gait_.requestStop();
      sayLine(QTXT("EV STOP"));
    } else if (after_ == AFTER_WALK && (mode_ == ATTACHING || mode_ == MOVING)) {
      after_ = AFTER_NONE;                 // a key while it gets up for a walk cancels the walk; it still stands up
      sayLine(QTXT("EV STOP"));
    }
    if (c == '\r' || c == '\n') {
      if (lineLong_) sayLine(QTXT("ERR long"));
      else if (lineLen_ > 0) { line_[lineLen_] = 0; lastCmd_ = now; command(now); }
      lineLen_ = 0; lineLong_ = false;
      return;
    }
    if (lineLong_) return;
    if (lineLen_ >= kLineMax) { lineLong_ = true; return; }
    line_[lineLen_++] = c;
  }

  void tick(uint32_t now) {
    if (mode_ == ATTACHING) stepAttach(now);
    if (!reached(now, lastTick_, QC_TICK_MS)) return;
    uint32_t dt = since(now, lastTick_);
    lastTick_ = now;
    if (dt > 2u * QC_TICK_MS) dt = 2u * QC_TICK_MS;   // a stalled loop never turns into a jump
    if (mode_ == MOVING || mode_ == WALKING) followMotion(now);
    const float maxStep = QC_MAX_DEG_PER_MS * dt;
    bool settled = true;
    for (uint8_t i = 0; i < 12; i++) {
      const float d = goal_[i] - out_[i];
      if (d > maxStep) { out_[i] += maxStep; settled = false; }
      else if (d < -maxStep) { out_[i] -= maxStep; settled = false; }
      else out_[i] = goal_[i];
    }
    if ((mode_ == MOVING || mode_ == WALKING) && settled && reached(now, segStart_, seg_.ms)) segmentDone(now);
    if (mode_ == HOLDING && reached(now, lastCmd_, QC_IDLE_REST_MS)) {
      sayLine(QTXT("EV IDLE REST"));
      rest(now);
    }
  }

  // Outputs for the sketch: servo angle per channel and which channels have pulses.
  float servoDeg(uint8_t ch) const { return out_[ch]; }
  uint16_t attachedMask() const { return mask_; }

  // Read-only views (tests, status).
  Mode mode() const { return (Mode)mode_; }
  bool atStand() const { return atStand_; }
  uint8_t height() const { return height_; }
  uint8_t stride() const { return step_; }
  uint8_t speed() const { return speed_; }
  const Calibration& calibration() const { return cal_; }
  const GaitPlan& gait() const { return gait_; }
  void currentFeet(Vec3 f[4]) const { memcpy(f, pose_, sizeof(pose_)); }

 private:
  enum { POSE_NONE, POSE_FEET, POSE_SERVO };
  enum { MOTION_FEET, MOTION_SERVO };
  enum { AFTER_NONE, AFTER_WALK, AFTER_DETACH };
  static const uint8_t kLineMax = 32;

  // -- text --
  void say(const char* p) { for (char c; (c = QTXT_AT(p)) != 0; p++) port_.put(c); }
  void sayRam(const char* p) { while (*p) port_.put(*p++); }
  void sayNum(int32_t v) {
    char b[12]; uint8_t n = 0;
    uint32_t u = v < 0 ? (uint32_t)(-(v + 1)) + 1 : (uint32_t)v;
    if (v < 0) port_.put('-');
    do { b[n++] = (char)('0' + u % 10); u /= 10; } while (u);
    while (n) port_.put(b[--n]);
  }
  void endLine() { port_.put('\r'); port_.put('\n'); }
  void sayLine(const char* p) { say(p); endLine(); }
  void ok(const char* word) { say(QTXT("OK ")); say(word); endLine(); }
  void err(const char* why) { say(QTXT("ERR ")); say(why); endLine(); }

  // -- parsing --
  static bool toInt(const char* s, int32_t& v) {
    if (!s) return false;
    bool neg = false;
    if (*s == '+' || *s == '-') { neg = *s == '-'; s++; }
    if (!*s) return false;
    int32_t r = 0; uint8_t n = 0;
    for (; *s; s++, n++) {
      if (*s < '0' || *s > '9' || n >= 6) return false;
      r = r * 10 + (*s - '0');
    }
    v = neg ? -r : r;
    return true;
  }
  static bool same(const char* a, const char* progmemWord) {
    for (;; a++, progmemWord++) {
      const char w = QTXT_AT(progmemWord);
      if (*a != w) return false;
      if (!w) return true;
    }
  }
  // Optional numeric argument with a default; replies ERR itself on failure.
  bool argInRange(const char* tok, int32_t lo, int32_t hi, int32_t dflt, int32_t& v) {
    if (!tok) { v = dflt; return true; }
    if (!toInt(tok, v)) { err(QTXT("arg")); return false; }
    if (v < lo || v > hi) { err(QTXT("range")); return false; }
    return true;
  }

  void command(uint32_t now) {
    char* tok[4] = {0, 0, 0, 0};
    uint8_t n = 0;
    for (char* p = line_; *p; p++) {
      if (*p >= 'a' && *p <= 'z') *p = (char)(*p - 'a' + 'A');
      if (*p == ' ' || *p == '\t') *p = 0;
    }
    for (uint8_t i = 0; i < lineLen_; i++) {
      if (line_[i] && (i == 0 || !line_[i - 1])) {
        if (n >= 4) { err(QTXT("arg")); return; }
        tok[n++] = &line_[i];
      }
    }
    if (n == 0) return;
    const char* w = tok[0];
    if (n == 4) { err(QTXT("arg")); return; }

    if (same(w, QTXT("?"))) { help(); return; }
    if (mode_ == WALKING || mode_ == MOVING || mode_ == ATTACHING) {
      if (same(w, QTXT("STOP"))) ok(QTXT("STOP"));
      else err(QTXT("busy"));
      return;
    }
    int32_t a = 0, b = 0;
    if (same(w, QTXT("STAND"))) {
      if (n > 1) { err(QTXT("arg")); return; }
      Vec3 f[4]; standPose(height_, f);
      if (!goFeet(f, true, QC_RAMP_MS, AFTER_NONE, now)) { err(QTXT("pose")); return; }
      ok(QTXT("STAND"));
    } else if (same(w, QTXT("WALK")) || same(w, QTXT("BACK"))) {
      const bool back = same(w, QTXT("BACK"));
      if (n > 2 || !argInRange(tok[1], 1, QC_WALK_MAX, QC_WALK_DEFAULT, a)) { if (n > 2) err(QTXT("arg")); return; }
      walk(back ? -1 : 1, (uint8_t)a, now, back);
    } else if (same(w, QTXT("STOP"))) {
      ok(QTXT("STOP"));
    } else if (same(w, QTXT("STEP"))) {
      if (n != 2) { err(QTXT("arg")); return; }
      if (!argInRange(tok[1], QC_STEP_MIN, QC_STEP_MAX, 0, a)) return;
      step_ = (uint8_t)a;
      say(QTXT("OK STEP ")); sayNum(a); endLine();
    } else if (same(w, QTXT("SPEED"))) {
      if (n != 2) { err(QTXT("arg")); return; }
      if (!argInRange(tok[1], 1, 5, 0, a)) return;
      speed_ = (uint8_t)a;
      say(QTXT("OK SPEED ")); sayNum(a); endLine();
    } else if (same(w, QTXT("HEIGHT"))) {
      if (n != 2) { err(QTXT("arg")); return; }
      if (!argInRange(tok[1], QC_HEIGHT_MIN, QC_HEIGHT_MAX, 0, a)) return;
      if (mode_ == HOLDING && atStand_) {        // standing: move to the new height now
        Vec3 f[4]; standPose((float)a, f);
        if (!goFeet(f, true, QC_RAMP_MS, AFTER_NONE, now)) { err(QTXT("pose")); return; }
      }
      height_ = (uint8_t)a;
      say(QTXT("OK HEIGHT ")); sayNum(a); endLine();
    } else if (same(w, QTXT("REST"))) {
      if (n > 1) { err(QTXT("arg")); return; }
      ok(QTXT("REST"));
      rest(now);
    } else if (same(w, QTXT("ASSEMBLY")) || same(w, QTXT("ZERO"))) {
      if (n > 1) { err(QTXT("arg")); return; }
      const bool assembly = same(w, QTXT("ASSEMBLY"));
      float d[12];
      for (uint8_t i = 0; i < 12; i++) {
        if (assembly) d[i] = (i % 3 == KNEE) ? QC_DEFAULT_ZERO[i] : 90;
        else d[i] = cal_.zero[i];
      }
      goServos(d, now);
      ok(assembly ? QTXT("ASSEMBLY") : QTXT("ZERO"));
    } else if (same(w, QTXT("Z"))) {
      if (n == 1) { listZeros(); return; }
      if (n != 3) { err(QTXT("arg")); return; }
      if (!argInRange(tok[1], 0, 11, 0, a) || !argInRange(tok[2], 0, 180, 0, b)) return;
      if (!mask_) { err(QTXT("attach")); return; }
      cal_.zero[a] = (uint8_t)b;
      float d[12];
      for (uint8_t i = 0; i < 12; i++) d[i] = goal_[i];
      d[a] = (float)b;
      goServos(d, now);
      say(QTXT("OK Z ")); sayNum(a); port_.put(' '); sayNum(b); endLine();
    } else if (same(w, QTXT("DIR"))) {
      if (n != 3) { err(QTXT("arg")); return; }
      if (!argInRange(tok[1], 0, 11, 0, a) || !argInRange(tok[2], -1, 1, 0, b)) return;
      if (b == 0) { err(QTXT("range")); return; }
      cal_.dir[a] = (int8_t)b;
      say(QTXT("OK DIR ")); sayNum(a); say(b > 0 ? QTXT(" +1") : QTXT(" -1")); endLine();
    } else if (same(w, QTXT("SAVE"))) {
      if (n > 1) { err(QTXT("arg")); return; }
      uint8_t rec[kRecordLen];
      packCalibration(cal_, rec);
      for (uint8_t i = 0; i < kRecordLen; i++) port_.romWrite(i, rec[i]);
      ok(QTXT("SAVE"));
    } else if (same(w, QTXT("DEFAULTS"))) {
      if (n > 1) { err(QTXT("arg")); return; }
      cal_.setDefaults();
      ok(QTXT("DEFAULTS"));
    } else {
      err(QTXT("cmd"));
    }
  }

  void help() {
    sayLine(QTXT("Commands (one per line, 115200 baud):"));
    sayLine(QTXT(" STAND | WALK n | BACK n (n 1-20, default 4) | STOP | REST"));
    sayLine(QTXT(" STEP mm (10-40) | SPEED s (1-5) | HEIGHT mm (45-70)"));
    sayLine(QTXT(" ASSEMBLY | ZERO | Z | Z i deg | DIR i +1/-1 | SAVE | DEFAULTS"));
    sayLine(QTXT(" Any key while walking stops the walk."));
    say(QTXT("Now: step ")); sayNum(step_);
    say(QTXT(" mm, speed ")); sayNum(speed_);
    say(QTXT(", height ")); sayNum(height_);
    say(QTXT(" mm, servos ")); say(mask_ ? QTXT("attached") : QTXT("off"));
    endLine();
  }

  void listZeros() {
    static const char legs[] = "RFLFRBLB";
    for (uint8_t i = 0; i < 12; i++) {
      say(QTXT("Z ")); sayNum(i); port_.put(' ');
      port_.put(legs[(i / 3) * 2]); port_.put(legs[(i / 3) * 2 + 1]);
      say(i % 3 == HIP1 ? QTXT(" hip1 D") : (i % 3 == HIP2 ? QTXT(" hip2 D") : QTXT(" knee D")));
      sayNum(QC_SERVO_PIN[i]);
      say(QTXT(" zero ")); sayNum(cal_.zero[i]);
      say(cal_.dir[i] > 0 ? QTXT(" dir +1") : QTXT(" dir -1"));
      endLine();
    }
  }

  static uint16_t speedPercent(uint8_t s) {
    static const uint8_t pct[5] = {200, 141, 100, 71, 50};
    return pct[(s >= 1 && s <= 5) ? s - 1 : 2];
  }
  uint16_t scaled(uint16_t ms) const { return (uint16_t)((uint32_t)ms * speedPercent(speed_) / 100); }

  // -- poses and moves --
  bool goFeet(const Vec3 target[4], bool isStand, uint16_t baseMs, uint8_t after, uint32_t now) {
    float d[12];
    if (!feetToServos(target, cal_, d)) return false;
    if (!mask_) {
      startAttach(d, now);
    } else {
      motion_ = poseKind_ == POSE_FEET ? MOTION_FEET : MOTION_SERVO;
      for (uint8_t i = 0; i < 4; i++) { seg_.from[i] = pose_[i]; seg_.to[i] = target[i]; }
      memcpy(servoFrom_, goal_, sizeof(servoFrom_));
      memcpy(servoTo_, d, sizeof(servoTo_));
      seg_.ms = scaled(baseMs); seg_.kind = SEG_PAUSE;
      segStart_ = now;
      mode_ = MOVING;
    }
    memcpy(pose_, target, sizeof(pose_));
    poseKind_ = POSE_FEET;
    atStand_ = isStand;
    after_ = after;
    return true;
  }

  void goServos(const float d[12], uint32_t now) {
    if (!mask_) {
      startAttach(d, now);
    } else {
      motion_ = MOTION_SERVO;
      memcpy(servoFrom_, goal_, sizeof(servoFrom_));
      memcpy(servoTo_, d, sizeof(servoTo_));
      seg_.ms = scaled(QC_RAMP_MS);
      segStart_ = now;
      mode_ = MOVING;
    }
    poseKind_ = POSE_SERVO;
    atStand_ = false;
    after_ = AFTER_NONE;
  }

  // Pulses are set to the requested pose first, then the channels attach one by one.
  void startAttach(const float d[12], uint32_t now) {
    for (uint8_t i = 0; i < 12; i++) { out_[i] = d[i]; goal_[i] = d[i]; }
    attachCount_ = 0;
    attachStart_ = now;
    mode_ = ATTACHING;
    stepAttach(now);
  }
  void stepAttach(uint32_t now) {
    while (attachCount_ < 12 && reached(now, attachStart_, (uint32_t)attachCount_ * QC_ATTACH_GAP_MS)) {
      mask_ |= (uint16_t)1 << attachCount_;
      attachCount_++;
    }
    if (attachCount_ >= 12 && reached(now, attachStart_, 12u * QC_ATTACH_GAP_MS)) {
      mode_ = HOLDING;
      runAfter(now);
    }
  }

  void walk(int8_t heading, uint8_t cycles, uint32_t now, bool back) {
    gait_.start(heading, cycles, step_, height_, speedPercent(speed_));
    GaitPlan probe;
    probe.start(heading, cycles > 3 ? 3 : cycles, step_, height_, speedPercent(speed_));
    Vec3 f[4]; standPose(height_, f);
    float d[12];
    if (!feetToServos(f, cal_, d) || !planReachable(probe, cal_)) { err(QTXT("pose")); return; }
    say(back ? QTXT("OK BACK ") : QTXT("OK WALK ")); sayNum(cycles); endLine();
    if (mask_ && mode_ == HOLDING && atStand_) beginWalk(now);
    else goFeet(f, true, QC_RAMP_MS, AFTER_WALK, now);
  }
  void beginWalk(uint32_t now) {
    settleChecked_ = false;
    mode_ = WALKING;
    atStand_ = false;
    nextSegment(now);
  }
  void nextSegment(uint32_t now) {
    GaitPlan before = gait_;
    if (!gait_.next(seg_)) {
      standPose(height_, pose_);
      atStand_ = true;
      mode_ = HOLDING;
      lastCmd_ = now;
      sayLine(QTXT("DONE"));
      return;
    }
    if (gait_.settling() && !settleChecked_) {
      settleChecked_ = true;
      if (!planReachable(before, cal_)) {        // cannot line the feet up again: hold where it is
        gait_.feet(pose_);
        mode_ = HOLDING;
        lastCmd_ = now;
        err(QTXT("pose"));
        return;
      }
    }
    motion_ = MOTION_FEET;
    segStart_ = now;
  }

  void rest(uint32_t now) {
    if (!mask_) { mode_ = LIMP; return; }
    Vec3 f[4]; standPose(QC_HEIGHT_MIN, f);
    float d[12];
    if (!feetToServos(f, cal_, d)) { detachAll(); return; }
    motion_ = poseKind_ == POSE_FEET ? MOTION_FEET : MOTION_SERVO;
    for (uint8_t i = 0; i < 4; i++) { seg_.from[i] = pose_[i]; seg_.to[i] = f[i]; }
    memcpy(servoFrom_, goal_, sizeof(servoFrom_));
    memcpy(servoTo_, d, sizeof(servoTo_));
    seg_.ms = scaled(QC_REST_MS);
    segStart_ = now;
    mode_ = MOVING;
    memcpy(pose_, f, sizeof(pose_));
    poseKind_ = POSE_FEET;
    atStand_ = false;
    after_ = AFTER_DETACH;
  }
  void detachAll() {
    mask_ = 0;
    attachCount_ = 0;
    mode_ = LIMP;
    poseKind_ = POSE_NONE;
    atStand_ = false;
  }

  void followMotion(uint32_t now) {
    const uint32_t el = since(now, segStart_);
    const float t = seg_.ms == 0 || el >= seg_.ms ? 1.0f : (float)el / seg_.ms;
    if (motion_ == MOTION_FEET) {
      Vec3 f[4];
      for (uint8_t i = 0; i < 4; i++) {
        f[i].x = seg_.from[i].x + (seg_.to[i].x - seg_.from[i].x) * t;
        f[i].y = seg_.from[i].y + (seg_.to[i].y - seg_.from[i].y) * t;
        f[i].z = seg_.from[i].z + (seg_.to[i].z - seg_.from[i].z) * t;
      }
      feetToServos(f, cal_, goal_);   // unreachable (never planned): keep the last goal
    } else {
      for (uint8_t i = 0; i < 12; i++) goal_[i] = servoFrom_[i] + (servoTo_[i] - servoFrom_[i]) * t;
    }
  }

  void segmentDone(uint32_t now) {
    if (mode_ == WALKING) {
      memcpy(pose_, seg_.to, sizeof(pose_));
      nextSegment(now);
      return;
    }
    mode_ = HOLDING;
    lastCmd_ = now;
    runAfter(now);
  }
  void runAfter(uint32_t now) {
    const uint8_t a = after_;
    after_ = AFTER_NONE;
    lastCmd_ = now;
    if (a == AFTER_WALK) beginWalk(now);
    else if (a == AFTER_DETACH) detachAll();
  }

  Port& port_;
  Calibration cal_;
  bool fromRom_;
  uint8_t mode_;
  uint16_t mask_;
  uint8_t attachCount_;
  uint32_t attachStart_;
  float out_[12], goal_[12];
  float servoFrom_[12], servoTo_[12];
  Vec3 pose_[4];
  uint8_t poseKind_;
  bool atStand_;
  uint8_t motion_;
  Segment seg_;
  uint32_t segStart_;
  uint8_t after_;
  GaitPlan gait_;
  bool settleChecked_;
  uint8_t step_, speed_, height_;
  char line_[kLineMax + 1];
  uint8_t lineLen_;
  bool lineLong_;
  bool lastCr_;
  uint32_t lastCmd_, lastTick_;
};

}  // namespace quad

#endif
