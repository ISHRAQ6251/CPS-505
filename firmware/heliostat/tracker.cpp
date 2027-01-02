#include "tracker.h"
#include "app.h"
#include "config.h"
#include "homing.h"
#include "motion.h"
#include "settings.h"
#include "timekeeping.h"
#include "SolTrack.h"

static CtrlState st = ST_IDLE;
static String msg = "not homed";
static bool trackAfterHome = false;
static bool nightParking = false;
static uint32_t lastTrackMs = 0, lastSunMs = 0;
static bool trackDue = true;
static bool freshAim = true;  // first aim after tracking starts: free choice of pose
static bool sunValid = false;
static bool azCounted = false;  // azimuth has been homed since power-up or release, so its count still fits the window
static float sunAzV = 0, sunAltV = 0;

static const char* const STATE_NAMES[] = {"IDLE", "HOMING", "TRACKING", "NIGHT", "MANUAL", "STOPPED", "RELEASED", "ERROR"};
const char* stateName(CtrlState s) { return STATE_NAMES[s]; }
CtrlState ctrlState() { return st; }
String ctrlMsg() { return msg; }
bool ctrlBusyHoming() { return homeBusy(); }

// ---- sun ----
static bool computeSun(float& az, float& alt) {
  double unix, lat, lon;
  const char* src;
  if (!timeNow(unix, src) || !locNow(lat, lon)) return false;
  int y, mo, d, h, mi;
  double s;
  civilFromUnix(unix, y, mo, d, h, mi, s);
  STTime t;
  t.year = y; t.month = mo; t.day = d; t.hour = h; t.minute = mi; t.second = s;
  STLocation loc;
  loc.longitude = lon;  // degrees, east positive
  loc.latitude = lat;
  loc.sinLat = loc.cosLat = 0;  // computed inside SolTrack
  loc.pressure = ATM_PRESSURE_KPA;
  loc.temperature = ATM_TEMP_K;
  STPosition p;
  SolTrack(t, loc, &p, 1 /*degrees*/, 1 /*north = 0*/, 0, 0);
  az = (float)p.azimuthRefract;
  alt = (float)p.altitudeRefract;
  return true;
}

bool sunNow(float& az, float& alt) {
  az = sunAzV;
  alt = sunAltV;
  return sunValid;
}

// ---- geometry ----
float azMaxDeg() {
  float gap = cfg.azMargin;
  if (homed[AZ]) gap = max(gap, min(homeWidthDeg[AZ] / 2 + 2, 45.0f));
  return 360.0f - gap;
}
// Manual azimuth range. Homed: 0 .. azMaxDeg(). Not homed: half a turn either
// way from where the count started, or what is left of a window known earlier.
// If the axis is already outside, it may only turn back.
void azRange(float& lo, float& hi) {
  lo = homed[AZ] || azCounted ? 0 : -180;
  hi = homed[AZ] || azCounted ? azMaxDeg() : 180;
  if (homed[AZ]) return;
  float pos = axes[AZ].posDeg();
  lo = min(lo, pos);
  hi = max(hi, pos);
}
float receiverAlt() { return atan2f(cfg.tgtH - cfg.mirH, cfg.tgtDist) * RAD_TO_DEG; }
static bool inAzWindow(float a) { return a >= -0.01f && a <= azMaxDeg() + 0.01f; }

// Elevation turns freely: pick the equivalent angle nearest the current one.
static float nearestEl(float target) {
  float cur = axes[EL].posDeg();
  return target + 360.0f * roundf((cur - target) / 360.0f);
}

void mirrorFacing(float azJoint, float elJoint, float& bearing, float& alt) {
  float e = elJoint * DEG_TO_RAD;
  alt = asinf(constrain(sinf(e), -1.0f, 1.0f)) * RAD_TO_DEG;
  bearing = wrap360(azJoint + cfg.azTrim + (cosf(e) < 0 ? 180.0f : 0.0f));
}

// The glass must face along n, halfway between the sun and the receiver. Two
// joint poses do that: (az, el), and with the yoke turned half round and the
// mirror tipped over the top, (az + 180, 180 - el). At least one of them is
// always inside the azimuth window, so every direction can be reached.
// - First aim: take the azimuth nearest the middle of the window (180), so the
//   day's path rarely runs into the cable limit.
// - After that, keep the pose type in use, and change only when its azimuth is
//   out of the window or the other pose needs more than 90 deg less travel.
bool jointsForSun(float sunAz, float sunAlt, float& az, float& el, String& why) {
  const float D = DEG_TO_RAD;
  float s[3] = {cosf(sunAlt * D) * sinf(sunAz * D), cosf(sunAlt * D) * cosf(sunAz * D), sinf(sunAlt * D)};
  float ta = cfg.tgtAz * D, te = receiverAlt() * D;
  float t[3] = {cosf(te) * sinf(ta), cosf(te) * cosf(ta), sinf(te)};
  float n[3] = {s[0] + t[0], s[1] + t[1], s[2] + t[2]};
  float len = sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
  if (len < 1e-3f) return why = "sun is directly opposite the receiver", false;
  float alt = asinf(constrain(n[2] / len, -1.0f, 1.0f)) * RAD_TO_DEG;
  float a = wrap360(atan2f(n[0], n[1]) * RAD_TO_DEG - cfg.azTrim);

  float ca[2] = {a, wrap360(a + 180.0f)};
  float ce[2] = {nearestEl(alt), nearestEl(180.0f - alt)};
  float curAz = axes[AZ].targetDeg(), curEl = axes[EL].targetDeg();
  float travel[2];
  for (uint8_t i = 0; i < 2; i++) travel[i] = max(fabsf(ca[i] - curAz), fabsf(ce[i] - curEl));
  uint8_t k = cosf(curEl * D) < 0 ? 1 : 0;
  if (st != ST_TRACKING || freshAim) k = fabsf(ca[1] - 180.0f) < fabsf(ca[0] - 180.0f) ? 1 : 0;
  else if (!inAzWindow(ca[k]) || (inAzWindow(ca[1 - k]) && travel[k] > travel[1 - k] + 90.0f)) k = 1 - k;
  az = min(ca[k], azMaxDeg());
  el = ce[k];
  return true;
}

// ---- actions ----
static int8_t testAxis = -1;  // joint under test, -1 = none
static int32_t testFrom = 0;
static void testCancel() {
  if (testAxis >= 0) axes[testAxis].countPulses(false);
  testAxis = -1;
}

static void stopAxes() {
  testCancel();
  azMagnetCancel();
  axes[AZ].stopNow();
  axes[EL].stopNow();
}

// What the motors really do while nothing moves.
String holdText() {
  bool a = axes[AZ].enabled(), e = axes[EL].enabled();
  if (a && e) return "holding position";
  if (a || e) return String(a ? "azimuth" : "elevation") + " holding, " + (a ? "elevation" : "azimuth") + " motor off";
  return "motors off, axes turn freely";
}

void ctrlStop() {
  homeAbort();
  stopAxes();
  trackAfterHome = false;
  nightParking = false;
  st = ST_STOPPED;
  msg = holdText();
}

void ctrlRelease() {
  homeAbort();
  axes[AZ].disable();
  axes[EL].disable();
  homed[AZ] = homed[EL] = false;
  // Turned by hand from here on: start counting again.
  axes[AZ].setZeroHere();
  axes[EL].setZeroHere();
  azCounted = false;
  trackAfterHome = false;
  nightParking = false;
  st = ST_RELEASED;
  msg = "axes free, not homed";
}

bool ctrlEngage(String& m) {
  if (homeBusy()) return m = "busy homing", false;
  axes[AZ].enable();
  axes[EL].enable();
  if (st == ST_RELEASED || st == ST_NIGHT || st == ST_ERROR) st = ST_IDLE;
  msg = homed[AZ] && homed[EL] ? "drivers on" : "drivers on, not homed";
  m = msg;
  return true;
}

bool ctrlHome(bool az, bool el, String& m) {
  if (homeBusy()) return m = "already homing", false;
  homeStart(az, el);
  trackAfterHome = false;
  nightParking = false;
  st = ST_HOMING;
  msg = homeMsg;
  m = String("homing ") + (az && el ? "elevation, then azimuth" : az ? "azimuth" : "elevation");
  return true;
}

bool ctrlTrackStart(String& m) {
  if (st == ST_TRACKING || st == ST_NIGHT) return m = "already tracking", true;
  if (homeBusy()) {
    trackAfterHome = true;
    return m = "will track after homing", true;
  }
  if (!homed[AZ] || !homed[EL]) {
    homeStart(true, true);
    trackAfterHome = true;
    st = ST_HOMING;
    msg = homeMsg;
    return m = "homing first, then tracking", true;
  }
  axes[AZ].enable();
  axes[EL].enable();
  st = ST_TRACKING;
  trackDue = freshAim = true;
  msg = "starting";
  return m = "tracking", true;
}

void ctrlTrackStop() {
  trackAfterHome = false;
  if (st == ST_TRACKING || st == ST_NIGHT) {
    axes[AZ].stopSoft();
    axes[EL].stopSoft();
    nightParking = false;
    st = ST_IDLE;
    msg = "tracking stopped";
  }
}

// Manual moves work without homing: the angles then count from where the axis
// stood at power-up or release.
static void manualMove(uint8_t axis, float deg, float rpm = 0) {
  testCancel();
  azMagnetCancel();
  trackAfterHome = false;
  nightParking = false;
  for (uint8_t i = 0; i < 2; i++) {
    if (axes[i].enabled()) continue;
    homed[i] = false;  // it may have been turned while the driver was off
    axes[i].enable();
  }
  axes[axis].moveToDeg(deg, rpm);
  st = ST_MANUAL;
  msg = homed[AZ] && homed[EL] ? "tracking overridden" : "not homed, angles are not real directions";
}

static bool azAllowed(float deg, String& m) {
  float lo, hi;
  azRange(lo, hi);
  if (deg < lo - 0.01f || deg > hi + 0.01f) {
    m = "azimuth must stay between " + String(lo, 0) + " and " + String(hi, 0) + " deg (cable limit" +
        (homed[AZ] ? ")" : ", not homed)");
    return false;
  }
  float d = deg - axes[AZ].posDeg();
  if (!homed[AZ] && azBlock && d * azBlock > 0.01f) {
    m = String("azimuth is at its magnet, the end of the cable range: turn ") +
        (azBlock > 0 ? "anticlockwise (-)" : "clockwise (+)") + " or home";
    return false;
  }
  return true;
}

bool ctrlMove(uint8_t axis, float deg, String& m) {
  if (homeBusy()) return m = "busy homing", false;
  if (axis == AZ && !azAllowed(deg, m)) return false;
  manualMove(axis, axis == AZ ? deg : nearestEl(deg));
  m = String(axis == AZ ? "azimuth to " : "elevation to ") + String(deg, 1) + " deg" + (homed[axis] ? "" : " (not homed)");
  return true;
}

bool ctrlJog(uint8_t axis, float delta, String& m) {
  if (homeBusy()) return m = "busy homing", false;
  // Add to the move in progress, so quick repeated jogs are not lost.
  float target = axes[axis].targetDeg() + delta;
  if (axis == AZ && !azAllowed(target, m)) return false;
  manualMove(axis, target);
  m = String(axis == AZ ? "azimuth " : "elevation ") + (delta < 0 ? "" : "+") + String(delta, 1) + " deg" +
      (homed[axis] ? "" : " (not homed)");
  return true;
}

bool ctrlTest(uint8_t axis, String& m) {
  if (homeBusy()) return m = "busy homing", false;
  if (axes[axis].running()) return m = "stop the motor first", false;
  if (!axes[axis].ok()) return m = "the step generator did not start for this motor", false;
  float target = axes[axis].posDeg() + 20;
  if (axis == AZ && !azAllowed(target, m) && !azAllowed(target -= 40, m)) return false;
  manualMove(axis, target, 5);
  testAxis = axis;
  testFrom = axes[axis].posSteps();
  axes[axis].countPulses(true);
  msg = m = String("testing ") + (axis == AZ ? "azimuth" : "elevation") + ": the shaft should turn 20 deg in 3 s";
  return true;
}

static void testTick() {
  static uint32_t endedAt = 0;
  if (testAxis < 0) return;
  Axis& a = axes[testAxis];
  if (a.running()) {
    endedAt = millis();
    return;
  }
  if (millis() - endedAt < 100) return;
  uint32_t got = a.pulses(), want = labs(a.posSteps() - testFrom);
  String fault = a.pinFault(), n = testAxis == AZ ? "azimuth" : "elevation";
  String count = String(got) + " of " + want + " step pulses on GPIO " + a.stepPin();
  testCancel();
  if (!want) msg = n + " test: firmware fault, no steps were made";
  else if (got < want * 0.95f || got > want * 1.05f) msg = n + " test: firmware or pin fault, " + count;
  else if (fault.length()) msg = n + " test: " + fault;
  else msg = n + " test: ESP32 is fine, " + count + ". If the shaft did not turn 20 deg, check wiring, current limit and driver";
  Con.println(msg);
}

void ctrlRetrack() {
  if (st == ST_TRACKING) trackDue = true;
}

// ---- state machine ----
void trackerBegin() {
  // home.boot off = no motor moves at power-up. Tracking cannot start without
  // homing, so track.auto then has to wait for the user as well.
  String m;
  if (!cfg.homeBoot) msg = "not homed, home after boot is off";
  else if (cfg.trackAuto) ctrlTrackStart(m);
  else ctrlHome(true, true, m);
}

static void doTrackStep() {
  float az, alt;
  if (!computeSun(az, alt)) {
    double u, la, lo;
    const char* src;
    msg = !locNow(la, lo) ? "waiting for GPS fix" : !timeNow(u, src) ? "waiting for valid time" : "waiting";
    return;
  }
  if (alt < cfg.trackMinAlt) {
    axes[AZ].moveToDeg(0);
    axes[EL].moveToDeg(nearestEl(0));
    nightParking = true;
    st = ST_NIGHT;
    msg = "sun below " + String(cfg.trackMinAlt, 0) + " deg, parking";
    return;
  }
  float axAz, axEl;
  String why;
  if (!jointsForSun(az, alt, axAz, axEl, why)) {
    msg = why;
    return;
  }
  freshAim = false;
  axes[AZ].moveToDeg(axAz);
  axes[EL].moveToDeg(axEl);
  msg = "every " + String(cfg.trackInterval, 0) + " s";
}

void trackerTick() {
  uint32_t now = millis();

  if (now - lastSunMs >= SUN_UPDATE_MS) {
    lastSunMs = now;
    float a, b;
    sunValid = computeSun(a, b);
    if (sunValid) sunAzV = a, sunAltV = b;
  }

  if (homed[AZ]) azCounted = true;
  if (azMagnetTripped() && st == ST_MANUAL) msg = "azimuth stopped at its magnet, the end of the cable range";

  testTick();

  switch (homeTakeResult()) {
    case HOME_OK:
      if (trackAfterHome) {
        trackAfterHome = false;
        st = ST_TRACKING;
        trackDue = freshAim = true;
        msg = "starting";
      } else {
        st = ST_IDLE;
        msg = "homed";
      }
      break;
    case HOME_FAILED:
      trackAfterHome = false;
      st = ST_ERROR;
      msg = homeMsg;
      break;
    default:
      break;
  }

  switch (st) {
    case ST_HOMING:
      msg = homeMsg;
      break;

    case ST_TRACKING:
      if (trackDue || now - lastTrackMs >= (uint32_t)(cfg.trackInterval * 1000)) {
        trackDue = false;
        lastTrackMs = now;
        doTrackStep();
      }
      break;

    case ST_NIGHT:
      if (nightParking && !axes[AZ].running() && !axes[EL].running()) {
        axes[AZ].disable();
        axes[EL].disable();
        nightParking = false;
        msg = "sun below " + String(cfg.trackMinAlt, 0) + " deg, drivers off";
      }
      if (!nightParking && now - lastTrackMs >= (uint32_t)(cfg.trackInterval * 1000)) {
        lastTrackMs = now;
        float az, alt;
        if (computeSun(az, alt) && alt > cfg.trackMinAlt + cfg.trackHyst) {
          // Drivers were off overnight: re-home before tracking again.
          homeStart(true, true);
          trackAfterHome = true;
          st = ST_HOMING;
          msg = homeMsg;
        }
      }
      break;

    default:
      break;
  }
}
