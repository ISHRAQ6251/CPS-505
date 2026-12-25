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
static bool sunValid = false;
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
static float axisFromBearing(float bearing) { return wrap360(bearing - cfg.azTrim); }
static bool inAzWindow(float axisDeg) { return axisDeg >= cfg.azMargin && axisDeg <= 360.0f - cfg.azMargin; }

// Mirror normal (unit) = normalised sum of unit vectors to sun and receiver.
// Returns axis targets: azimuth in [margin, 360 - margin], elevation in degrees.
static bool solve(float sunAz, float sunAlt, float& axAz, float& axEl, String& why) {
  const float D = DEG_TO_RAD;
  float s[3] = {cosf(sunAlt * D) * sinf(sunAz * D), cosf(sunAlt * D) * cosf(sunAz * D), sinf(sunAlt * D)};
  float t[3] = {cosf(cfg.tgtEl * D) * sinf(cfg.tgtAz * D), cosf(cfg.tgtEl * D) * cosf(cfg.tgtAz * D), sinf(cfg.tgtEl * D)};
  float n[3] = {s[0] + t[0], s[1] + t[1], s[2] + t[2]};
  float len = sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
  if (len < 1e-3f) return why = "sun is directly opposite the receiver", false;
  float bearing = wrap360(atan2f(n[0], n[1]) * RAD_TO_DEG);
  float elev = asinf(n[2] / len) * RAD_TO_DEG;
  axAz = axisFromBearing(bearing);
  axEl = elev;
  if (!inAzWindow(axAz)) {
    // Same normal reached the other way round: azimuth + 180, elevation over the top.
    axAz = wrap360(axAz + 180.0f);
    axEl = 180.0f - elev;
  }
  return true;
}

bool mirrorForSun(float sunAz, float sunAlt, float& bearing, float& elev, String& why) {
  float a, e;
  if (!solve(sunAz, sunAlt, a, e, why)) return false;
  bearing = wrap360(a + cfg.azTrim);
  elev = e;
  return true;
}

// Elevation turns freely: pick the equivalent angle nearest the current one.
static float nearestEl(float target) {
  float cur = axes[EL].posDeg();
  return target + 360.0f * roundf((cur - target) / 360.0f);
}

void mirrorNow(float& bearing, float& elev) {
  bearing = wrap360(axes[AZ].posDeg() + cfg.azTrim);
  elev = wrap180(axes[EL].posDeg());
}

// ---- actions ----
static void stopAxes() {
  axes[AZ].stopNow();
  axes[EL].stopNow();
}

void ctrlStop() {
  homeAbort();
  stopAxes();
  trackAfterHome = false;
  nightParking = false;
  st = ST_STOPPED;
  msg = axes[AZ].enabled() || axes[EL].enabled() ? "holding position" : "drivers off";
}

void ctrlRelease() {
  homeAbort();
  axes[AZ].disable();
  axes[EL].disable();
  homed[AZ] = homed[EL] = false;
  trackAfterHome = false;
  nightParking = false;
  st = ST_RELEASED;
  msg = "axes free, home needed";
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
  trackDue = true;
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

static bool checkAxisReady(uint8_t ax, String& m) {
  static const char* const N[2] = {"azimuth", "elevation"};
  if (!homed[ax]) return m = String(N[ax]) + " not homed (send home)", false;
  if (!axes[ax].enabled()) return m = String(N[ax]) + " driver off (send engage or home)", false;
  return true;
}

bool ctrlMove(float bearing, float elev, String& m) {
  if (homeBusy()) return m = "busy homing", false;
  bool doAz = !isnan(bearing), doEl = !isnan(elev);
  float axAz = 0;
  if (doAz) {
    if (!checkAxisReady(AZ, m)) return false;
    axAz = axisFromBearing(bearing);
    if (!inAzWindow(axAz))
      return m = "bearing inside the north no-go zone (allowed " + String(wrap360(cfg.azMargin + cfg.azTrim), 1) +
                 " to " + String(wrap360(360 - cfg.azMargin + cfg.azTrim), 1) + " deg clockwise)",
             false;
  }
  if (doEl && !checkAxisReady(EL, m)) return false;
  trackAfterHome = false;
  nightParking = false;
  if (doAz) axes[AZ].moveToDeg(axAz);
  if (doEl) axes[EL].moveToDeg(nearestEl(elev));
  st = ST_MANUAL;
  msg = "tracking overridden";
  m = "moving";
  if (doAz) m += " az " + String(wrap360(bearing), 1);
  if (doEl) m += " el " + String(elev, 1);
  return true;
}

bool ctrlJogAz(float delta, String& m) {
  if (homeBusy()) return m = "busy homing", false;
  if (!checkAxisReady(AZ, m)) return false;
  float target = axes[AZ].posDeg() + delta;
  if (!inAzWindow(target)) return m = "would leave the azimuth range (no-go zone or cable limit)", false;
  trackAfterHome = false;
  nightParking = false;
  axes[AZ].moveToDeg(target);
  st = ST_MANUAL;
  msg = "tracking overridden";
  m = "jog az " + String(delta, 1);
  return true;
}

void ctrlRetrack() {
  if (st == ST_TRACKING) trackDue = true;
}

// ---- state machine ----
void trackerBegin() {
  String m;
  if (cfg.trackAuto) ctrlTrackStart(m);
  else if (cfg.homeBoot) ctrlHome(true, true, m);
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
  if (!solve(az, alt, axAz, axEl, why)) {
    msg = why;
    return;
  }
  axes[AZ].moveToDeg(axAz);
  axes[EL].moveToDeg(nearestEl(axEl));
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

  switch (homeTakeResult()) {
    case HOME_OK:
      if (trackAfterHome) {
        trackAfterHome = false;
        st = ST_TRACKING;
        trackDue = true;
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
