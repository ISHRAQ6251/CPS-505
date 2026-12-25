#include "homing.h"
#include "motion.h"
#include "settings.h"

bool homed[2] = {false, false};
float homeWidthDeg[2] = {0, 0};
String homeMsg;

enum Phase : uint8_t {
  P_IDLE,
  P_WAIT,         // wait for a previous move to stop, then begin
  P_CLEAR,        // started on the magnet: move positive until it clears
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

static void startAxis() {
  uint8_t ax = order[cur];
  homed[ax] = false;
  A().enable();
  if (hallActive(ax)) {
    ref = A().posSteps();
    A().run(+1, cfg.homeSeek);
    homeMsg = String(AXIS_NAME[ax]) + ": leaving magnet";
    ph = P_CLEAR;
  } else {
    startSeek();
  }
}

void homeStart(bool az, bool el) {
  nAxes = 0;
  if (el) order[nAxes++] = EL;
  if (az) order[nAxes++] = AZ;
  if (!nAxes) return;
  for (uint8_t i = 0; i < 2; i++) axes[i].stopNow();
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
        a.moveToSteps(pos + steps(CLEAR_DEG), cfg.homeSeek);
        ph = P_CLEAR_EXTRA;
      }
      break;

    case P_WAIT:
      if (!axes[AZ].running() && !axes[EL].running()) startAxis();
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
                      " (check magnet, pole facing sensor, threshold pot)");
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
