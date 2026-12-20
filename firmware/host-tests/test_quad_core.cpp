// Host unit tests for the Hawkridge Micro Quadruped firmware logic (quad_core.h). No hardware needed.
// Build and run from the repository root: make -C firmware/host-tests
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "quad_core.h"

using namespace quad;

static int g_checks = 0, g_fail = 0;
#define CHECK(c)                                                         \
  do {                                                                   \
    g_checks++;                                                          \
    if (!(c)) {                                                          \
      g_fail++;                                                          \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);           \
    }                                                                    \
  } while (0)

static bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }

// ---------------------------------------------------------------------------------------------------------------
struct FakePort : Port {
  std::string text;
  uint8_t rom[64];
  int romWrites;
  FakePort() : romWrites(0) { std::memset(rom, 0xFF, sizeof(rom)); }
  void put(char c) override { text.push_back(c); }
  uint8_t romRead(uint16_t a) override { return rom[a]; }
  void romWrite(uint16_t a, uint8_t v) override { rom[a] = v; romWrites++; }
};

static int countOf(const std::string& hay, const std::string& needle) {
  int n = 0;
  for (size_t p = hay.find(needle); p != std::string::npos; p = hay.find(needle, p + 1)) n++;
  return n;
}

// A robot plus a clock; watches the servo outputs on every millisecond.
struct Rig {
  FakePort port;
  Robot bot;
  uint32_t now;
  float prev[12];
  uint16_t prevMask;
  uint32_t lastChange;
  float worstRate;                 // largest |change| / allowed seen on an attached channel (must stay <= 1)
  std::vector<int> attachOrder;
  std::vector<uint32_t> attachTime;
  std::vector<float> attachDeg;
  explicit Rig(uint32_t start = 1000) : bot(port), now(start), prevMask(0), lastChange(start), worstRate(0) {
    bot.boot(now);
    snap();
  }
  void snap() {
    for (int i = 0; i < 12; i++) prev[i] = bot.servoDeg(i);
    prevMask = bot.attachedMask();
  }
  void observe() {
    const uint16_t m = bot.attachedMask();
    bool changed = false;
    for (int i = 0; i < 12; i++) {
      const uint16_t bit = (uint16_t)(1u << i);
      if ((m & bit) && !(prevMask & bit)) {
        attachOrder.push_back(i);
        attachTime.push_back(now);
        attachDeg.push_back(bot.servoDeg(i));
      } else if ((m & bit) && (prevMask & bit)) {
        const float d = std::fabs(bot.servoDeg(i) - prev[i]);
        if (d > 1e-6f) {
          changed = true;
          uint32_t span = since(now, lastChange);
          if (span > 2 * QC_TICK_MS) span = 2 * QC_TICK_MS;
          const float r = d / (QC_MAX_DEG_PER_MS * span + 1e-4f);
          if (r > worstRate) worstRate = r;
        }
      }
    }
    if (changed) lastChange = now;
    snap();
  }
  void send(const char* s) {
    for (; *s; s++) bot.feed(*s, now);
  }
  void run(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
      now++;
      bot.tick(now);
      observe();
    }
  }
  bool runUntilHolding(uint32_t maxMs) {
    for (uint32_t i = 0; i < maxMs; i++) {
      if (bot.mode() == Robot::HOLDING || bot.mode() == Robot::LIMP) return true;
      run(1);
    }
    return false;
  }
  std::string take() {
    std::string t = port.text;
    port.text.clear();
    return t;
  }
};

static void standServos(float height, float deg[12]) {
  Calibration c;
  c.setDefaults();
  Vec3 f[4];
  standPose(height, f);
  CHECK(feetToServos(f, c, deg));
}

// ---------------------------------------------------------------------------------------------------------------
static void testTables() {
  // Spec "Pin map" and "Servo direction" tables, restated here independently of quad_config.h.
  const uint8_t pins[12] = {4, 3, 2, 7, 6, 5, 10, 8, 9, 13, 12, 11};
  const uint8_t zeros[12] = {83, 89, 164, 85, 93, 3, 102, 90, 15, 90, 99, 175};
  const int8_t dirs[12] = {1, -1, 1, -1, 1, -1, -1, 1, -1, 1, -1, 1};
  for (int i = 0; i < 12; i++) {
    CHECK(QC_SERVO_PIN[i] == pins[i]);
    CHECK(QC_DEFAULT_ZERO[i] == zeros[i]);
    CHECK(QC_DEFAULT_DIR[i] == dirs[i]);
  }
  CHECK(sideOf(RF) == 1 && sideOf(RB) == 1 && sideOf(LF) == -1 && sideOf(LB) == -1);
  CHECK(endOf(RF) == 1 && endOf(LF) == 1 && endOf(RB) == -1 && endOf(LB) == -1);
}

static void testKinematicsRoundTrip() {
  // joints -> foot -> joints over the allowed joint ranges: within 0.5 degree wherever the foot is accepted
  int tried = 0, accepted = 0;
  float worst = 0;
  for (float h1 = -40; h1 <= 40; h1 += 5)
    for (float h2 = -80; h2 <= 80; h2 += 5)
      for (float k = -150; k <= -5; k += 5) {
        LegAngles q = {h1, h2, k};
        const Vec3 p = legForward(q);
        LegAngles back = {0, 0, 0};
        tried++;
        if (!legInverse(p, back)) continue;
        const float e = std::fmax(std::fabs(back.hip1 - h1), std::fmax(std::fabs(back.hip2 - h2), std::fabs(back.knee - k)));
        const float drop = QC_UPPER * std::cos(h2 / kDeg) + QC_LOWER * std::cos((h2 + k) / kDeg);
        if (drop <= 1.0f) continue;   // leg folded up above the hip: outside the walking workspace
        accepted++;
        if (e > worst) worst = e;
      }
  CHECK(accepted > tried / 2);
  CHECK(worst < 0.5f);
  // foot -> joints -> foot over a box of feet: within 0.05 mm
  int solved = 0;
  float worstMm = 0;
  for (float x = -10; x <= 50; x += 2.5f)
    for (float y = -78; y <= -20; y += 2.5f)
      for (float z = -60; z <= 60; z += 2.5f) {
        Vec3 p = {x, y, z};
        LegAngles q = {0, 0, 0};
        if (!legInverse(p, q)) continue;
        solved++;
        const Vec3 r = legForward(q);
        const float e = std::sqrt((r.x - x) * (r.x - x) + (r.y - y) * (r.y - y) + (r.z - z) * (r.z - z));
        if (e > worstMm) worstMm = e;
        CHECK(q.knee <= 0.0f);
      }
  CHECK(solved > 1000);
  CHECK(worstMm < 0.05f);
  // the stand foot sits almost straight below the leg plane: hip1 close to zero
  LegAngles q = {0, 0, 0};
  CHECK(legInverse(bodyToLeg(RF, standFoot(RF, 60)), q));
  CHECK(std::fabs(q.hip1) < 1.0f);
  CHECK(q.hip2 > 30 && q.hip2 < 50);
  CHECK(q.knee < -75 && q.knee > -90);
  // body <-> leg frame: left legs mirror the right legs, back legs mirror the front legs
  for (int leg = 0; leg < 4; leg++) {
    const Vec3 l = bodyToLeg(leg, standFoot(leg, 60));
    CHECK(near(l.x, QC_FOOT_OUT, 1e-4f) && near(l.y, -60, 1e-4f) && near(l.z, 0, 1e-4f));
  }
  Vec3 fwd = standFoot(RF, 60); fwd.z += 10;
  CHECK(near(bodyToLeg(RF, fwd).z, 10, 1e-4f));
  Vec3 fwdB = standFoot(RB, 60); fwdB.z += 10;
  CHECK(near(bodyToLeg(RB, fwdB).z, -10, 1e-4f));
  Vec3 outL = standFoot(LF, 60); outL.x -= 5;
  CHECK(near(bodyToLeg(LF, outL).x, QC_FOOT_OUT + 5, 1e-4f));
}

static void testMapping() {
  Calibration c;
  c.setDefaults();
  for (int h = QC_HEIGHT_MIN; h <= QC_HEIGHT_MAX; h++) {
    float d[12];
    standServos((float)h, d);
    for (int i = 0; i < 12; i++) CHECK(d[i] >= 0 && d[i] <= 180);
    // knees on the bending side of their zero: RF and LB below, LF and RB above
    CHECK(d[2] < 164 && d[11] < 175 && d[5] > 3 && d[8] > 15);
  }
  // servo = zero + dir * joint, per channel
  Vec3 f[4];
  standPose(60, f);
  float d[12];
  CHECK(feetToServos(f, c, d));
  for (int leg = 0; leg < 4; leg++) {
    LegAngles q = {0, 0, 0};
    CHECK(legInverse(bodyToLeg(leg, f[leg]), q));
    CHECK(near(d[leg * 3 + 0], c.zero[leg * 3 + 0] + c.dir[leg * 3 + 0] * q.hip1, 1e-3f));
    CHECK(near(d[leg * 3 + 1], c.zero[leg * 3 + 1] + c.dir[leg * 3 + 1] * q.hip2, 1e-3f));
    CHECK(near(d[leg * 3 + 2], c.zero[leg * 3 + 2] + c.dir[leg * 3 + 2] * q.knee, 1e-3f));
  }
  // the stand pose is symmetric: mirrored channels move by the same amount from their zero
  CHECK(near(d[1] - 89, -(d[4] - 93), 1e-3f));
  CHECK(near(d[2] - 164, -(d[5] - 3), 1e-3f));
  // flipping one direction flips only that channel
  Calibration c2 = c;
  c2.dir[7] = -c2.dir[7];
  float d2[12];
  CHECK(feetToServos(f, c2, d2));
  for (int i = 0; i < 12; i++) {
    if (i == 7) CHECK(near(d2[i] - c.zero[i], -(d[i] - c.zero[i]), 1e-3f));
    else CHECK(near(d2[i], d[i], 1e-6f));
  }
}

static void testLimitsAndReach() {
  LegAngles q = {0, 0, 0};
  Vec3 tooFar = {QC_FOOT_OUT, -79, 0};             // 79 mm below the hip2 axis: past the 78 mm limit
  CHECK(!legInverse(tooFar, q));
  Vec3 justIn = {QC_HIP_OFS, -77.5f, 0};
  CHECK(legInverse(justIn, q));
  Vec3 tooClose = {QC_HIP_OFS, -5, 5};
  CHECK(!legInverse(tooClose, q));
  Vec3 onAxis = {0, 0, 0};
  CHECK(!legInverse(onAxis, q));
  Vec3 inside = {5, 10, 0};                        // inside the hip offset circle: no solution, no NaN
  CHECK(!legInverse(inside, q));
  LegAngles a = {40, 80, -150};
  CHECK(anglesAllowed(a));
  a.hip1 = 40.5f; CHECK(!anglesAllowed(a)); a.hip1 = -40.5f; CHECK(!anglesAllowed(a)); a.hip1 = 0;
  a.hip2 = 80.5f; CHECK(!anglesAllowed(a)); a.hip2 = -80.5f; CHECK(!anglesAllowed(a)); a.hip2 = 0;
  a.knee = 0.5f; CHECK(!anglesAllowed(a)); a.knee = -150.5f; CHECK(!anglesAllowed(a));
  // a foot far out to the side needs too much hip1
  Calibration c;
  c.setDefaults();
  Vec3 f[4];
  standPose(60, f);
  float d[12], keep[12];
  CHECK(feetToServos(f, c, d));
  std::memcpy(keep, d, sizeof(d));
  f[RF].x += 45;
  CHECK(!feetToServos(f, c, d));
  CHECK(std::memcmp(keep, d, sizeof(d)) == 0);     // a rejected pose leaves the output untouched
  // servo range: a zero near the end of travel plus a joint angle beyond it is rejected
  standPose(60, f);
  Calibration c3 = c;
  c3.zero[1] = 10;                                  // RF hip2 dir -1, stand needs about -40 -> -30 deg
  CHECK(!feetToServos(f, c3, d));
}

// ---------------------------------------------------------------------------------------------------------------
static std::vector<Segment> segmentsOf(GaitPlan p) {
  std::vector<Segment> v;
  Segment s;
  while (p.next(s)) v.push_back(s);
  return v;
}

static bool sameFeet(const Vec3* a, const Vec3* b, float tol) {
  for (int i = 0; i < 4; i++)
    if (!near(a[i].x, b[i].x, tol) || !near(a[i].y, b[i].y, tol) || !near(a[i].z, b[i].z, tol)) return false;
  return true;
}

static void testGaitSequence(int8_t heading, uint8_t cycles, uint8_t stride, uint8_t height) {
  GaitPlan p;
  p.start(heading, cycles, stride, height, 100);
  const std::vector<Segment> v = segmentsOf(p);
  CHECK(v.size() == (size_t)cycles * 4 * 6 + 1);
  const uint8_t fwdOrder[4] = {RF, LB, LF, RB};
  Vec3 stand[4];
  standPose(height, stand);
  CHECK(sameFeet(v[0].from, stand, 1e-4f));
  std::vector<Vec3> cycleEnd;
  for (size_t slot = 0; slot < (size_t)cycles * 4; slot++) {
    const Segment* s = &v[slot * 6];
    const uint8_t leg = heading > 0 ? fwdOrder[slot % 4] : fwdOrder[3 - slot % 4];
    CHECK(s[0].kind == SEG_SHIFT && s[1].kind == SEG_PAUSE && s[2].kind == SEG_LIFT);
    CHECK(s[3].kind == SEG_PAUSE && s[4].kind == SEG_PLACE && s[5].kind == SEG_PAUSE);
    CHECK(s[0].leg == leg && s[2].leg == leg && s[4].leg == leg);
    CHECK(s[0].ms == QC_SHIFT_MS && s[2].ms == QC_SWING_MS && s[1].ms == QC_PAUSE_MS);
    // shift: the body ends over the middle of the three feet that stay down (body frame mean = 0)
    float mx = 0, mz = 0;
    for (int i = 0; i < 4; i++) if (i != leg) { mx += s[0].to[i].x; mz += s[0].to[i].z; }
    CHECK(near(mx / 3, 0, 1e-3f) && near(mz / 3, 0, 1e-3f));
    for (int i = 0; i < 4; i++) CHECK(near(s[0].to[i].y, -(float)height, 1e-4f));
    // shift moves all feet by the same amount
    const float dx = s[0].to[0].x - s[0].from[0].x, dz = s[0].to[0].z - s[0].from[0].z;
    for (int i = 1; i < 4; i++) CHECK(near(s[0].to[i].x - s[0].from[i].x, dx, 1e-4f) && near(s[0].to[i].z - s[0].from[i].z, dz, 1e-4f));
    // stride: half for the first two legs of the first cycle and the last two of the last cycle
    const size_t cyc = slot / 4, k = slot % 4;
    float want = stride;
    if (cycles == 1 || (cyc == 0 && k < 2) || (cyc == (size_t)cycles - 1 && k >= 2)) want = stride * 0.5f;
    CHECK(near(s[2].to[leg].z - s[2].from[leg].z, heading * want * 2 / 3, 1e-3f));
    CHECK(near(s[2].to[leg].y - s[2].from[leg].y, (float)QC_LIFT_MM, 1e-4f));
    CHECK(near(s[4].to[leg].z - s[4].from[leg].z, heading * want / 3, 1e-3f));
    CHECK(near(s[4].to[leg].y - s[4].from[leg].y, -(float)QC_LIFT_MM, 1e-4f));
    for (int i = 0; i < 4; i++) {
      if (i == leg) continue;
      CHECK(near(s[2].to[i].z, s[2].from[i].z, 1e-6f) && near(s[4].to[i].z, s[4].from[i].z, 1e-6f));
    }
    CHECK(sameFeet(s[1].from, s[1].to, 0) && sameFeet(s[3].from, s[3].to, 0) && sameFeet(s[5].from, s[5].to, 0));
    if (k == 3) cycleEnd.insert(cycleEnd.end(), s[5].to, s[5].to + 4);
  }
  // no drift: every middle cycle ends in exactly the same body-frame stance as the first cycle
  for (size_t c = 1; c + 1 < cycles; c++) CHECK(sameFeet(&cycleEnd[c * 4], &cycleEnd[0], 2e-3f));
  // the walk ends with the body centred over the four feet: the stand pose
  const Segment& last = v.back();
  CHECK(last.kind == SEG_CENTRE);
  CHECK(sameFeet(last.to, stand, 2e-3f));
  CHECK(p.placed() == 0);
}

static void testGait() {
  testGaitSequence(1, 1, 30, 60);
  testGaitSequence(1, 2, 30, 60);
  testGaitSequence(1, 5, 30, 60);
  testGaitSequence(1, 20, 30, 60);
  testGaitSequence(-1, 4, 30, 60);
  testGaitSequence(-1, 1, 20, 50);
  testGaitSequence(1, 3, 40, 45);
  // the default walk and every stride at heights up to 60 mm are reachable, forward and backward
  Calibration c;
  c.setDefaults();
  for (int s = QC_STEP_MIN; s <= QC_STEP_MAX; s += 5)
    for (int h = QC_HEIGHT_MIN; h <= 60; h += 5)
      for (int dir = -1; dir <= 1; dir += 2)
        for (int n = 1; n <= 3; n++) {
          GaitPlan p;
          p.start((int8_t)dir, (uint8_t)n, (uint8_t)s, (uint8_t)h, 100);
          CHECK(planReachable(p, c));
        }
  // a long stride on tall legs is not reachable (the robot answers ERR pose)
  GaitPlan tall;
  tall.start(1, 2, 40, 70, 100);
  CHECK(!planReachable(tall, c));
  // speed scales the move times: speed 1 = x2, speed 5 = x0.5
  GaitPlan slow, fast;
  slow.start(1, 1, 30, 60, 200);
  fast.start(1, 1, 30, 60, 50);
  Segment a, b;
  CHECK(slow.next(a) && fast.next(b));
  CHECK(a.ms == 800 && b.ms == 200);
  // a plan that runs 3 cycles checks the same stances as a plan of 20 (cycles 2..19 repeat cycle 1)
  GaitPlan p20, p3;
  p20.start(1, 20, 30, 60, 100);
  p3.start(1, 3, 30, 60, 100);
  const std::vector<Segment> v20 = segmentsOf(p20), v3 = segmentsOf(p3);
  for (size_t i = 24; i < 24 * 19; i++) CHECK(sameFeet(v20[i].from, v3[24 + i % 24].from, 3e-3f));
}

// Stop after every segment of a walk: the stop takes effect when all feet are down, a raised foot is set down
// first, at most three legs swing to line up, and the robot ends in the stand pose.
static void testGaitStopEverywhere() {
  Calibration c;
  c.setDefaults();
  int stops = 0;
  for (int dir = -1; dir <= 1; dir += 2)
    for (int s = QC_STEP_MIN; s <= QC_STEP_MAX; s += 10)
      for (int h = QC_HEIGHT_MIN; h <= 60; h += 15) {
        GaitPlan full;
        full.start((int8_t)dir, 3, (uint8_t)s, (uint8_t)h, 100);
        const size_t total = segmentsOf(full).size();
        for (size_t k = 1; k < total; k++) {
          GaitPlan p;
          p.start((int8_t)dir, 3, (uint8_t)s, (uint8_t)h, 100);
          Segment seg, lastSeg;
          for (size_t i = 0; i < k; i++) { CHECK(p.next(seg)); lastSeg = seg; }
          p.requestStop();
          CHECK(planReachable(p, c));
          std::vector<Segment> rest = segmentsOf(p);
          int lifts = 0;
          bool liftedBefore = lastSeg.kind == SEG_LIFT || (lastSeg.kind == SEG_PAUSE && lastSeg.to[lastSeg.leg].y > -h + 1);
          size_t first = 0;
          while (first < rest.size() && rest[first].kind == SEG_PAUSE) first++;
          if (liftedBefore && first < rest.size()) CHECK(rest[first].kind == SEG_PLACE && rest[first].leg == lastSeg.leg);
          if (!liftedBefore && lastSeg.kind == SEG_SHIFT && first < rest.size())
            CHECK(!(rest[first].kind == SEG_LIFT && rest[first].leg == lastSeg.leg && !p.settling()));
          for (size_t i = 0; i < rest.size(); i++) if (rest[i].kind == SEG_LIFT) lifts++;
          CHECK(lifts <= 3);
          Vec3 stand[4];
          standPose((float)h, stand);
          if (!rest.empty()) CHECK(sameFeet(rest.back().to, stand, 2e-3f));
          stops++;
        }
      }
  CHECK(stops > 500);
}

// ---------------------------------------------------------------------------------------------------------------
static void testBootLimp() {
  Rig r;
  const std::string banner = r.take();
  CHECK(banner.find(QUAD_FW_NAME " " QUAD_FW_VERSION) == 0);
  CHECK(banner.find("calibration: defaults") != std::string::npos);
  CHECK(banner.find("Type ? for help") != std::string::npos);
  CHECK(countOf(banner, "\r\n") == 1);
  r.run(10000);
  CHECK(r.bot.attachedMask() == 0);
  CHECK(r.attachOrder.empty());
  CHECK(r.bot.mode() == Robot::LIMP);
  CHECK(r.take().empty());
}

static void testStaggeredAttach() {
  Rig r;
  r.take();
  const uint32_t t0 = r.now;
  r.send("STAND\n");
  r.observe();                                       // channel 0 attaches in the same call
  CHECK(r.take() == "OK STAND\r\n");
  CHECK(r.runUntilHolding(5000));
  float want[12];
  standServos(60, want);
  CHECK(r.attachOrder.size() == 12);
  for (size_t i = 0; i < r.attachOrder.size() && i < 12; i++) {
    CHECK(r.attachOrder[i] == (int)i);
    CHECK(r.attachTime[i] == t0 + i * QC_ATTACH_GAP_MS);
    CHECK(near(r.attachDeg[i], want[i], 1e-4f));     // pulse already at the pose when the channel attaches
  }
  CHECK(r.bot.attachedMask() == 0x0FFF);
  CHECK(r.bot.atStand());
  // channel 0 attaches at once; channel 1 only 120 ms later
  Rig r2;
  r2.send("ZERO\n");
  CHECK(r2.bot.attachedMask() == 0x0001);
  r2.run(QC_ATTACH_GAP_MS - 1);
  CHECK(r2.bot.attachedMask() == 0x0001);
  r2.run(1);
  CHECK(r2.bot.attachedMask() == 0x0003);
  CHECK(r2.runUntilHolding(5000));
  for (int i = 0; i < 12; i++) CHECK(near(r2.bot.servoDeg(i), QC_DEFAULT_ZERO[i], 1e-4f));
}

static void testParser() {
  Rig r;
  r.take();
  r.send("speed 2\n");
  CHECK(r.take() == "OK SPEED 2\r\n");
  r.send("SpEeD 3\r");
  CHECK(r.take() == "OK SPEED 3\r\n");
  r.send("SPEED 4\r\n");
  CHECK(r.take() == "OK SPEED 4\r\n");             // CR+LF is one line end, not an extra empty command
  r.send("   step   20  \n");
  CHECK(r.take() == "OK STEP 20\r\n");
  r.send("\n\r\n\r");
  CHECK(r.take().empty());
  // exactly 32 characters is a line; 33 is too long and the next line works again
  std::string l32 = "HEIGHT 50";
  l32.resize(32, ' ');
  r.send((l32 + "\n").c_str());
  CHECK(r.take() == "OK HEIGHT 50\r\n");
  std::string l33 = "HEIGHT 55";
  l33.resize(33, ' ');
  r.send((l33 + "\n").c_str());
  CHECK(r.take() == "ERR long\r\n");
  CHECK(r.bot.height() == 50);
  r.send("HEIGHT 60\n");
  CHECK(r.take() == "OK HEIGHT 60\r\n");
  // ranges
  const char* bad[] = {"STEP 9\n", "STEP 41\n", "SPEED 0\n", "SPEED 6\n", "HEIGHT 44\n", "HEIGHT 71\n", "WALK 0\n",
                       "WALK 21\n", "BACK 21\n", "Z 12 90\n", "Z -1 90\n", "Z 0 181\n", "DIR 0 2\n", "DIR 0 0\n",
                       "DIR 12 1\n"};
  for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
    r.send(bad[i]);
    CHECK(r.take() == "ERR range\r\n");
  }
  const char* badArg[] = {"STEP abc\n", "STEP\n", "STEP 20 1\n", "WALK 3 4\n", "WALK x\n", "SPEED 2.5\n",
                          "Z 1\n", "Z a 90\n", "STAND 2\n", "A B C D E\n", "HEIGHT 1234567\n"};
  for (size_t i = 0; i < sizeof(badArg) / sizeof(badArg[0]); i++) {
    r.send(badArg[i]);
    CHECK(r.take() == "ERR arg\r\n");
  }
  r.send("JUMP\n");
  CHECK(r.take() == "ERR cmd\r\n");
  r.send("Z 3 90\n");
  CHECK(r.take() == "ERR attach\r\n");              // servos not attached
  CHECK(r.bot.calibration().zero[3] == 85);
  CHECK(r.bot.stride() == 20 && r.bot.speed() == 4 && r.bot.height() == 60);
  r.send("?\n");
  const std::string h = r.take();
  CHECK(h.find("WALK n") != std::string::npos && h.find("servos off") != std::string::npos);
  CHECK(h.find("step 20 mm, speed 4, height 60") != std::string::npos);
  r.send("z\n");
  const std::string z = r.take();
  CHECK(countOf(z, "\r\n") == 12);
  CHECK(z.find("Z 0 RF hip1 D4 zero 83 dir +1\r\n") == 0);
  CHECK(z.find("Z 5 LF knee D5 zero 3 dir -1\r\n") != std::string::npos);
  CHECK(z.find("Z 7 RB hip2 D8 zero 90 dir +1\r\n") != std::string::npos);
  CHECK(z.find("Z 11 LB knee D11 zero 175 dir +1\r\n") != std::string::npos);
  r.send("dir 4 -1\n");
  CHECK(r.take() == "OK DIR 4 -1\r\n");
  r.send("DIR 4 +1\n");
  CHECK(r.take() == "OK DIR 4 +1\r\n");
  r.send("STOP\n");
  CHECK(r.take() == "OK STOP\r\n");
  r.send("REST\n");
  CHECK(r.take() == "OK REST\r\n");
  CHECK(r.bot.attachedMask() == 0);
  // busy while a pose change runs
  r.send("STAND\n");
  r.take();
  r.send("SPEED 2\n");
  CHECK(r.take() == "ERR busy\r\n");
  r.send("STOP\n");
  CHECK(r.take() == "OK STOP\r\n");
  CHECK(r.runUntilHolding(5000));
  r.send("SPEED 2\n");
  CHECK(r.take() == "OK SPEED 2\r\n");
}

static void testRateLimitAndPoses() {
  Rig r;
  r.send("STAND\n");
  CHECK(r.runUntilHolding(5000));
  r.send("ZERO\n");
  CHECK(r.runUntilHolding(5000));
  for (int i = 0; i < 12; i++) CHECK(near(r.bot.servoDeg(i), QC_DEFAULT_ZERO[i], 1e-4f));
  r.send("ASSEMBLY\n");
  CHECK(r.runUntilHolding(5000));
  for (int i = 0; i < 12; i++) CHECK(near(r.bot.servoDeg(i), (i % 3 == KNEE) ? QC_DEFAULT_ZERO[i] : 90, 1e-4f));
  r.take();
  r.send("Z 4 180\n");                              // a 87 degree request still moves at the rate limit
  CHECK(r.take() == "OK Z 4 180\r\n");
  r.run(QC_TICK_MS);
  CHECK(r.bot.servoDeg(4) < 90 + QC_MAX_DEG_PER_MS * 2 * QC_TICK_MS + 1e-3f);
  CHECK(r.runUntilHolding(5000));
  CHECK(near(r.bot.servoDeg(4), 180, 1e-4f));
  for (int i = 0; i < 12; i++) if (i != 4) CHECK(near(r.bot.servoDeg(i), (i % 3 == KNEE) ? QC_DEFAULT_ZERO[i] : 90, 1e-4f));
  CHECK(r.bot.calibration().zero[4] == 180);
  r.send("Z 4 93\n");
  CHECK(r.runUntilHolding(5000));
  r.send("STAND\n");
  CHECK(r.runUntilHolding(5000));
  r.send("HEIGHT 50\n");                             // standing: the body moves to the new height now
  CHECK(r.runUntilHolding(5000));
  Vec3 f[4];
  r.bot.currentFeet(f);
  CHECK(near(f[0].y, -50, 1e-4f));
  float want[12];
  standServos(50, want);
  for (int i = 0; i < 12; i++) CHECK(near(r.bot.servoDeg(i), want[i], 1e-3f));
  r.send("WALK 2\n");
  CHECK(r.runUntilHolding(30000));
  r.send("BACK 2\n");
  CHECK(r.runUntilHolding(30000));
  r.send("REST\n");
  CHECK(r.runUntilHolding(10000));
  CHECK(r.bot.attachedMask() == 0 && r.bot.mode() == Robot::LIMP);
  CHECK(r.worstRate > 0.2f && r.worstRate <= 1.0f + 1e-3f);
  // a tick loop that stalls for 500 ms still moves at most 2 ticks' worth of rate
  Rig s;
  s.send("STAND\n");
  CHECK(s.runUntilHolding(5000));
  s.send("ZERO\n");                                  // knees travel about 80 degrees
  const float before = s.bot.servoDeg(2);
  s.now += 500;
  s.bot.tick(s.now);
  CHECK(std::fabs(s.bot.servoDeg(2) - before) > 1.0f);
  CHECK(std::fabs(s.bot.servoDeg(2) - before) <= QC_MAX_DEG_PER_MS * 2 * QC_TICK_MS + 1e-3f);
  // SPEED scales the walk: speed 1 takes clearly longer than speed 3, speed 5 clearly less
  uint32_t took[6] = {0, 0, 0, 0, 0, 0};
  for (int sp = 1; sp <= 5; sp += 2) {
    Rig w;
    w.send("STAND\n");
    CHECK(w.runUntilHolding(5000));
    char cmd[32];
    std::snprintf(cmd, sizeof(cmd), "SPEED %d\n", sp);
    w.send(cmd);
    w.send("WALK 1\n");
    const uint32_t t0 = w.now;
    CHECK(w.runUntilHolding(30000));
    took[sp] = since(w.now, t0);
  }
  CHECK(took[1] > took[3] * 1.6 && took[5] < took[3] * 0.7);
}

static void testWalkCommands() {
  Rig r;
  r.send("WALK\n");                                  // from limp: attach to the stand pose, then walk 4 cycles
  CHECK(r.take().find("OK WALK 4\r\n") != std::string::npos);
  CHECK(r.bot.mode() == Robot::ATTACHING);
  CHECK(r.runUntilHolding(60000));
  CHECK(r.take() == "DONE\r\n");
  CHECK(r.bot.gait().placed() == 16);
  CHECK(r.bot.atStand());
  CHECK(r.worstRate <= 1.0f + 1e-3f);
  r.send("WALK 20\n");
  CHECK(r.take() == "OK WALK 20\r\n");
  uint32_t t0 = r.now;
  CHECK(r.runUntilHolding(200000));
  CHECK(r.take() == "DONE\r\n");
  CHECK(r.bot.gait().placed() == 80);                // WALK_MAX cycles, then it stops by itself
  CHECK(since(r.now, t0) < 80u * 1200u);
  Vec3 f[4], stand[4];
  r.bot.currentFeet(f);
  standPose(60, stand);
  CHECK(sameFeet(f, stand, 2e-3f));
  r.send("BACK 1\n");
  CHECK(r.take() == "OK BACK 1\r\n");
  CHECK(r.runUntilHolding(20000));
  CHECK(r.take() == "DONE\r\n");
  CHECK(r.bot.gait().placed() == 4);
  // unreachable plan: refused before anything moves
  r.send("HEIGHT 70\n");
  CHECK(r.runUntilHolding(5000));
  r.send("STEP 40\n");
  r.take();
  float before[12];
  for (int i = 0; i < 12; i++) before[i] = r.bot.servoDeg(i);
  r.send("WALK 3\n");
  CHECK(r.take() == "ERR pose\r\n");
  CHECK(r.bot.mode() == Robot::HOLDING);
  r.run(1000);
  for (int i = 0; i < 12; i++) CHECK(r.bot.servoDeg(i) == before[i]);
  // from ZERO the robot first moves to the stand pose, then walks
  r.send("STEP 30\n");
  r.send("HEIGHT 60\n");
  CHECK(r.runUntilHolding(5000));
  r.send("ZERO\n");
  CHECK(r.runUntilHolding(5000));
  r.take();
  r.send("WALK 1\n");
  CHECK(r.take() == "OK WALK 1\r\n");
  CHECK(r.bot.mode() == Robot::MOVING);
  CHECK(r.runUntilHolding(20000));
  CHECK(r.bot.atStand());
}

// Any byte during a walk stops it; tried at many moments of a 4-cycle walk.
static void testStopOnAnyByte() {
  uint32_t walkMs = 0;
  {
    Rig r;
    r.send("STAND\n");
    CHECK(r.runUntilHolding(5000));
    r.send("WALK 4\n");
    const uint32_t t0 = r.now;
    CHECK(r.runUntilHolding(60000));
    walkMs = since(r.now, t0);
  }
  int tried = 0;
  for (uint32_t at = 0; at < walkMs; at += 97) {
    Rig r;
    r.send("STAND\n");
    CHECK(r.runUntilHolding(5000));
    r.send("WALK 4\n");
    r.take();
    r.run(at);
    if (r.bot.mode() != Robot::WALKING) continue;
    tried++;
    const uint16_t placedAtStop = r.bot.gait().placed();
    r.bot.feed('x', r.now);
    CHECK(r.take() == "EV STOP\r\n");
    r.bot.feed('y', r.now);                           // a second byte does not stop twice
    CHECK(r.take().empty());
    CHECK(r.runUntilHolding(6000));
    CHECK(r.take() == "DONE\r\n");
    CHECK(r.bot.atStand());
    CHECK(r.bot.gait().placed() <= placedAtStop + 4);  // at most the raised foot plus three to line up
    Vec3 f[4], stand[4];
    r.bot.currentFeet(f);
    standPose(60, stand);
    CHECK(sameFeet(f, stand, 2e-3f));
    CHECK(r.worstRate <= 1.0f + 1e-3f);
  }
  CHECK(tried > 30);
  // STOP typed as a word: EV STOP on the first byte, OK STOP for the line, other lines are busy
  Rig r;
  r.send("WALK 4\n");
  r.run(3000);
  r.take();
  r.send("STOP\n");
  CHECK(r.take() == "EV STOP\r\nOK STOP\r\n");
  r.send("WALK 2\n");
  CHECK(r.take() == "ERR busy\r\n");
  CHECK(r.runUntilHolding(6000));
  CHECK(r.take() == "DONE\r\n");
  CHECK(r.bot.gait().placed() < 16);
}

// Review t_84c388a5: (1) with "Both NL & CR" the LF after the CR is not a key that stops the walk the CR started;
// (2) STOP or any key while the robot is still attaching or getting up for a walk cancels that walk (it only stands).
static void testStopBeforeWalkAndCrLf() {
  {
    Rig r;
    r.send("STAND\r\n");
    CHECK(r.runUntilHolding(5000));
    r.take();
    r.send("WALK 2\r\n");
    CHECK(r.take() == "OK WALK 2\r\n");
    CHECK(r.bot.mode() == Robot::WALKING && !r.bot.gait().stopAsked());
    CHECK(r.runUntilHolding(60000));
    CHECK(r.take() == "DONE\r\n");
    CHECK(r.bot.gait().placed() == 8);
    r.send("BACK 1\r\n");
    CHECK(r.runUntilHolding(20000));
    CHECK(r.take() == "OK BACK 1\r\nDONE\r\n");
    CHECK(r.bot.gait().placed() == 4);
  }
  {
    Rig r;                                            // from limp: STOP while the servos attach
    r.send("WALK 20\n");
    r.run(300);
    CHECK(r.bot.mode() == Robot::ATTACHING);
    r.take();
    r.send("STOP\n");
    CHECK(r.take() == "EV STOP\r\nOK STOP\r\n");
    CHECK(r.runUntilHolding(5000));
    r.run(3000);
    CHECK(r.bot.mode() == Robot::HOLDING && r.bot.atStand());
    CHECK(r.bot.gait().placed() == 0);
    CHECK(r.take().empty());                          // no DONE: the walk never started
  }
  {
    Rig r;                                            // from ZERO: any key during the ramp to the stand pose
    r.send("ZERO\n");
    CHECK(r.runUntilHolding(5000));
    r.send("WALK 20\r\n");
    r.run(200);
    CHECK(r.bot.mode() == Robot::MOVING);
    r.take();
    r.send("x");
    CHECK(r.take() == "EV STOP\r\n");
    r.send("y");
    CHECK(r.take().empty());                          // one EV STOP only
    CHECK(r.runUntilHolding(5000));
    r.run(3000);
    CHECK(r.bot.gait().placed() == 0 && r.bot.atStand());
    r.send("\n");                                     // finish the line: an empty-after-junk line is "xy" -> ERR cmd
    CHECK(r.take() == "ERR cmd\r\n");
    r.send("WALK 1\n");                               // a new walk works normally afterwards
    CHECK(r.runUntilHolding(20000));
    CHECK(r.take() == "OK WALK 1\r\nDONE\r\n");
    CHECK(r.bot.gait().placed() == 4);
  }
}

static void testEeprom() {
  Calibration c;
  c.setDefaults();
  c.zero[4] = 97;
  c.dir[8] = 1;
  uint8_t rec[kRecordLen];
  packCalibration(c, rec);
  CHECK(rec[0] == 'H' && rec[1] == 'Q' && rec[2] == 1);
  Calibration back;
  back.setDefaults();
  CHECK(unpackCalibration(rec, back));
  CHECK(std::memcmp(&back, &c, sizeof(c)) == 0);
  for (int i = 0; i < kRecordLen; i++) {             // any changed byte -> rejected
    uint8_t bad[kRecordLen];
    std::memcpy(bad, rec, sizeof(bad));
    bad[i] ^= 0x10;
    Calibration t;
    t.setDefaults();
    CHECK(!unpackCalibration(bad, t));
    CHECK(t.zero[4] == 93);                           // untouched on failure
  }
  uint8_t blank[kRecordLen];
  std::memset(blank, 0xFF, sizeof(blank));
  CHECK(!unpackCalibration(blank, back));
  // a zero over 180 or a stray direction bit under a valid checksum is still rejected
  uint8_t big[kRecordLen];
  std::memcpy(big, rec, sizeof(big));
  big[3] = 200;
  fletcher16(big, 17, big[17], big[18]);
  CHECK(!unpackCalibration(big, back));
  std::memcpy(big, rec, sizeof(big));
  big[16] |= 0x80;
  fletcher16(big, 17, big[17], big[18]);
  CHECK(!unpackCalibration(big, back));
  std::memcpy(big, rec, sizeof(big));
  big[2] = 2;
  fletcher16(big, 17, big[17], big[18]);
  CHECK(!unpackCalibration(big, back));
  // robot: Z + DIR + SAVE, reboot -> loaded from EEPROM; DEFAULTS is not saved until SAVE
  Rig r;
  r.send("ZERO\n");
  CHECK(r.runUntilHolding(5000));
  r.send("Z 4 97\n");
  CHECK(r.runUntilHolding(5000));
  r.send("DIR 8 1\n");
  r.take();
  r.send("SAVE\n");
  CHECK(r.take() == "OK SAVE\r\n");
  CHECK(r.port.romWrites == kRecordLen);
  r.bot.boot(r.now);
  CHECK(r.take().find("calibration: EEPROM") != std::string::npos);
  CHECK(r.bot.calibration().zero[4] == 97 && r.bot.calibration().dir[8] == 1);
  CHECK(r.bot.attachedMask() == 0);
  r.send("DEFAULTS\n");
  CHECK(r.take() == "OK DEFAULTS\r\n");
  CHECK(r.bot.calibration().zero[4] == 93 && r.bot.calibration().dir[8] == -1);
  r.bot.boot(r.now);
  CHECK(r.bot.calibration().zero[4] == 97);
  r.port.rom[9] ^= 1;
  r.bot.boot(r.now);
  CHECK(r.take().find("calibration: defaults") != std::string::npos);
  CHECK(r.bot.calibration().zero[4] == 93);
}

static void testIdleRest(uint32_t start) {
  Rig r(start);
  r.send("STAND\n");
  CHECK(r.runUntilHolding(5000));
  r.take();
  r.run(QC_IDLE_REST_MS - 100);
  CHECK(r.bot.attachedMask() == 0x0FFF);
  CHECK(r.take().empty());
  r.run(200);
  CHECK(r.take() == "EV IDLE REST\r\n");
  CHECK(r.runUntilHolding(10000));
  CHECK(r.bot.attachedMask() == 0 && r.bot.mode() == Robot::LIMP);
  Vec3 f[4];
  r.bot.currentFeet(f);
  CHECK(near(f[0].y, -(float)QC_HEIGHT_MIN, 1e-4f));   // lowered to 45 mm before going limp
  // a command restarts the idle time; limp robots have no idle event
  Rig q(start);
  q.send("STAND\n");
  CHECK(q.runUntilHolding(5000));
  q.run(QC_IDLE_REST_MS - 1000);
  q.send("SPEED 3\n");
  q.take();
  q.run(2000);
  CHECK(q.bot.attachedMask() == 0x0FFF);
  CHECK(q.take().empty());
  Rig limp(start);
  limp.take();
  limp.run(QC_IDLE_REST_MS + 1000);
  CHECK(limp.take().empty());
}

int main() {
  testTables();
  testKinematicsRoundTrip();
  testMapping();
  testLimitsAndReach();
  testGait();
  testGaitStopEverywhere();
  testBootLimp();
  testStaggeredAttach();
  testParser();
  testRateLimitAndPoses();
  testWalkCommands();
  testStopOnAnyByte();
  testStopBeforeWalkAndCrLf();
  testEeprom();
  testIdleRest(1000);
  testIdleRest(0xFFFFFFFFu - 150000u);                // across the millis() rollover
  std::printf("%d checks, %d failures\n", g_checks, g_fail);
  return g_fail ? 1 : 0;
}
