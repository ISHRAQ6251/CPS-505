#include "homing.h"
#include "motion.h"
#include "settings.h"

bool homed[2] = {false, false};
float homeWidthDeg[2] = {0, 0};
String homeMsg;

enum Phase : uint8_t {
  P_IDLE,
  P_WAIT,         // wait for a previous move to stop, then begin
  P_NUDGE,        // azimuth, just off the home magnet on an unknown side: go positive a little
  P_CLEAR,        // started on the magnet: move until it clears
  P_CLEAR_STOP,
  P_CLEAR_EXTRA,
  P_SEEK,         // fast, negative, until the sensor triggers
  P_SEEK_STOP,
  P_BACKOFF,      // back to the positive side of the entry edge
  P_CROSS,        // slow, negative, record entry and exit edges
  P_CROSS_STOP,
  P_CENTER,       // move to the centre, which is now position 0
};

static const char* const AXIS_NAME[2] = {"azimuth", "elevation"};
static constexpr float CLEAR_DEG = 3.0f;      // clearance past the entry edge
static constexpr float CLEAR_LIMIT_DEG = 45;  // sensor must clear within this
static constexpr uint8_t BACKOFF_TRIES = 5;

static uint8_t order[2];
static uint8_t nAxes = 0, cur = 0;
static Phase ph = P_IDLE;
static int32_t ref = 0, eSeek = 0, e1 = 0, e2 = 0;
static bool gotE1 = false;
static uint8_t tries = 0;
static HomeResult result = HOME_NONE;
static int8_t clearDir = 1;  // way off the magnet when homing starts on it

static Axis& A() { return axes[order[cur]]; }
static int32_t steps(float deg) { return A().degToSteps(deg); }

static void finish(HomeResult r) {
  ph = P_IDLE;
  nAxes = 0;
  result = r;
}

static void fail(const String& why) {
  A().stopNow();
  homeMsg = String(AXIS_NAME[order[cur]]) + ": " + why;
  finish(HOME_FAILED);
}

static void startSeek() {
  ref = A().posSteps();
  A().run(-1, cfg.homeSeek);
  homeMsg = String(AXIS_NAME[order[cur]]) + ": seeking magnet";
  ph = P_SEEK;
}

static void leaveOrSeek() {
  uint8_t ax = order[cur];
  if (hallActive(ax)) {
    ref = A().posSteps();
    // Reached by turning clockwise = far end of the cable window: unwind instead.
    clearDir = ax == AZ && azBlock > 0 ? -1 : 1;
    A().run(clearDir, cfg.homeSeek);
    homeMsg = String(AXIS_NAME[ax]) + ": leaving magnet";
    ph = P_CLEAR;
  } else {
    startSeek();
  }
}

static void startAxis() {
  uint8_t ax = order[cur];
  homed[ax] = false;
  A().enable();
  if (ax == AZ && azBlock < 0 && !hallActive(ax)) {
    // An earlier homing was stopped while crossing. If the axis is already past
    // the magnet, seeking negative would wind the cable by a whole extra turn.
    A().moveToSteps(A().posSteps() + steps(CLEAR_DEG + 1), cfg.homeSeek);
    homeMsg = String(AXIS_NAME[ax]) + ": leaving magnet";
    ph = P_NUDGE;
  } else {
    leaveOrSeek();
  }
}

void homeStart(bool az, bool el) {
  nAxes = 0;
  if (el) order[nAxes++] = EL;
  if (az) order[nAxes++] = AZ;
  if (!nAxes) return;
  for (uint8_t i = 0; i < 2; i++) {
    axes[i].stopNow();
    // Both motors hold from the start, so one axis cannot drift while the other homes.
    if (!axes[i].enabled()) homed[i] = false;  // it may have been turned by hand
    axes[i].enable();
  }
  cur = 0;
  result = HOME_NONE;
  homeMsg = "starting";
  ph = P_WAIT;
}

void homeAbort() {
  if (ph == P_IDLE) return;
  if (nAxes) A().stopNow();
  homeMsg = "aborted";
  finish(HOME_NONE);
}

bool homeBusy() { return ph != P_IDLE; }

HomeResult homeTakeResult() {
  HomeResult r = result;
  result = HOME_NONE;
  return r;
}

void homeTick() {
  if (ph == P_IDLE) return;
  Axis& a = A();
  uint8_t ax = order[cur];
  bool on = hallActive(ax);
  int32_t pos = a.posSteps();
  if ((ph == P_CLEAR || ph == P_SEEK || ph == P_CROSS) && !a.running()) return fail("motor did not start");

  switch (ph) {
    case P_CLEAR:
      if (!on) {
        a.stopSoft();
        ph = P_CLEAR_STOP;
      } else if (labs(pos - ref) > steps(CLEAR_LIMIT_DEG)) {
        fail("sensor stays active (magnet stuck or sensor fault)");
      }
      break;

    case P_CLEAR_STOP:
      if (!a.running()) {
        a.moveToSteps(pos + clearDir * steps(CLEAR_DEG), cfg.homeSeek);
        ph = P_CLEAR_EXTRA;
      }
      break;

    case P_WAIT:
      if (!axes[AZ].running() && !axes[EL].running()) startAxis();
      break;

    case P_NUDGE:
      if (!a.running()) leaveOrSeek();
      break;

    case P_CLEAR_EXTRA:
      if (!a.running()) startSeek();
      break;

    case P_SEEK:
      if (on) {
        eSeek = pos;
        a.stopSoft();
        ph = P_SEEK_STOP;
      } else if (ref - pos > steps(cfg.homeLimit)) {
        fail("magnet not found within " + String(cfg.homeLimit, 0) + " deg");
      }
      break;

    case P_SEEK_STOP:
      if (!a.running()) {
        tries = 0;
        a.moveToSteps(eSeek + steps(CLEAR_DEG), cfg.homeSeek);
        ph = P_BACKOFF;
      }
      break;

    case P_BACKOFF:
      if (!a.running()) {
        if (on) {
          if (++tries > BACKOFF_TRIES) return fail("cannot get clear of the magnet");
          a.moveToSteps(pos + steps(CLEAR_DEG), cfg.homeSeek);
        } else {
          ref = pos;
          gotE1 = false;
          a.run(-1, cfg.homeCross);
          homeMsg = String(AXIS_NAME[ax]) + ": crossing magnet";
          ph = P_CROSS;
        }
      }
      break;

    case P_CROSS: {
      if (!gotE1 && on) {
        e1 = pos;
        gotE1 = true;
      } else if (gotE1 && !on) {
        e2 = pos;
        a.stopSoft();
        ph = P_CROSS_STOP;
      }
      float budget = CLEAR_DEG * (BACKOFF_TRIES + 1) + 2 * max(cfg.homeWidth, 15.0f) + 10;
      if (ph == P_CROSS && ref - pos > steps(budget)) fail("lost the magnet while crossing it");
      break;
    }

    case P_CROSS_STOP:
      if (!a.running()) {
        float width = (e1 - e2) / a.stepsPerDeg();
        homeWidthDeg[ax] = width;
        if (cfg.homeWidth > 0 && fabsf(width - cfg.homeWidth) > cfg.homeWidth * cfg.homeTol / 100) {
          return fail("magnet width " + String(width, 1) + " deg, expected " + String(cfg.homeWidth, 1) +
                      " (check magnet, its distance, pole facing sensor)");
        }
        int32_t centre = (e1 + e2) / 2;
        a.setZeroHere(centre - pos);  // current position becomes pos - centre
        a.moveToSteps(0, cfg.homeSeek);
        ph = P_CENTER;
      }
      break;

    case P_CENTER:
      if (!a.running()) {
        homed[ax] = true;
        homeMsg = String(AXIS_NAME[ax]) + ": home (magnet " + String(homeWidthDeg[ax], 1) + " deg)";
        if (++cur < nAxes) {
          startAxis();
        } else {
          finish(HOME_OK);
        }
      }
      break;

    default:
      break;
  }
}

// ---- azimuth magnet as an end stop ----
int8_t azBlock = 0;
static int32_t azLastPos = 0, azOnPos = 0;
static int8_t azDir = 0;
static bool azTrip = false, azBackOff = false;

void azMagnetTick() {
  Axis& a = axes[AZ];
  int32_t pos = a.posSteps();
  bool running = a.running();
  if (pos != azLastPos) azDir = pos > azLastPos ? 1 : -1;
  // Kept after a move ends (the sensor may answer a moment later); a free axis can be turned by hand.
  if (!a.enabled()) azDir = 0;
  azLastPos = pos;

  if (hallActive(AZ)) {
    if (!azBlock) {
      // Homing only ever arrives at the home end. Not moving (power-up, or
      // turned by hand) also counts as home, as homing itself assumes.
      azBlock = homeBusy() || azDir <= 0 ? -1 : 1;
      if (azDir && !homed[AZ] && !homeBusy()) {
        a.stopNow();
        azTrip = true;
        // Don't rest on the magnet at the far end: after a restart it would be
        // taken for home. Turn back just clear of it.
        azBackOff = azBlock > 0;
      }
    }
    azOnPos = pos;
  } else if (azBlock && (!a.enabled() || labs(pos - azOnPos) >= a.degToSteps(CLEAR_DEG))) {
    azBlock = 0;  // well clear of it, or turned off it by hand
  }
  if (azBackOff && !running) {
    azBackOff = false;
    if (a.enabled() && !homeBusy()) a.moveToSteps(azOnPos - a.degToSteps(CLEAR_DEG + 2), cfg.homeSeek);
  }
}

bool azMagnetTripped() {
  bool t = azTrip;
  azTrip = false;
  return t;
}

void azMagnetCancel() { azBackOff = false; }
