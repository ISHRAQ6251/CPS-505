// Controller state machine: tracking, night parking, manual override, stop and
// release. The mirror normal bisects the sun and receiver directions.
#pragma once
#include <Arduino.h>

enum CtrlState : uint8_t { ST_IDLE, ST_HOMING, ST_TRACKING, ST_NIGHT, ST_MANUAL, ST_STOPPED, ST_RELEASED, ST_ERROR };

void trackerBegin();  // call after the other modules; applies home.boot / track.auto
void trackerTick();

// Actions (call with the app lock held). They return false and set msg on refusal.
void ctrlStop();
void ctrlRelease();
bool ctrlEngage(String& msg);
bool ctrlHome(bool az, bool el, String& msg);
bool ctrlTrackStart(String& msg);
void ctrlTrackStop();
// Manual mirror move to an absolute bearing / elevation (degrees). NAN = keep axis.
bool ctrlMove(float bearing, float elev, String& msg);
// Relative azimuth move in axis degrees (no wrap-around through north).
bool ctrlJogAz(float delta, String& msg);
// Re-aim at once if tracking (after the receiver direction changes).
void ctrlRetrack();

CtrlState ctrlState();
const char* stateName(CtrlState s);
String ctrlMsg();
bool ctrlBusyHoming();

// Latest sun position (updated every second when time and location are known).
bool sunNow(float& az, float& alt);
// Mirror pose as bearing (deg, 0 = north, clockwise) and elevation (deg, 0 = upright).
void mirrorNow(float& bearing, float& elev);
// Mirror normal for the current sun and receiver: bearing/elevation. False if unavailable.
bool mirrorForSun(float sunAz, float sunAlt, float& bearing, float& elev, String& why);
