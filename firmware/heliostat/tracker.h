// Controller state machine: tracking, night parking, manual override, stop and
// release. The mirror normal bisects the sun and receiver directions.
#pragma once
#include <Arduino.h>

enum CtrlState : uint8_t { ST_IDLE, ST_HOMING, ST_TRACKING, ST_NIGHT, ST_MANUAL, ST_STOPPED, ST_RELEASED, ST_ERROR };

void trackerBegin();  // call after the other modules; applies home.boot / track.auto
void trackerTick();

// Actions (call with the app lock held). They return false and set msg on refusal.
void ctrlStop();
String holdText();  // "holding position", or which motors are off
void ctrlRelease();
bool ctrlEngage(String& msg);
bool ctrlHome(bool az, bool el, String& msg);
bool ctrlTrackStart(String& msg);
void ctrlTrackStop();
// Manual joint moves in degrees (see motion.h). They work without homing and
// switch the drivers on. Azimuth is refused outside azRange(). Elevation has no limit: ctrlMove takes the shortest way to
// the angle, ctrlJog turns exactly by delta, even by several turns.
bool ctrlMove(uint8_t axis, float deg, String& msg);
bool ctrlJog(uint8_t axis, float delta, String& msg);
// Turn one joint 20 deg slowly and count the pulses on its STEP pin, to tell a
// firmware fault from a wiring, current or driver fault. Result in ctrlMsg().
bool ctrlTest(uint8_t axis, String& msg);
// Height of the receiver's centre above the horizon, seen from the mirror's centre (deg).
float receiverAlt();
// Largest azimuth joint angle. Stops short of a full turn by az.margin, and by
// at least the home magnet's half width, so the magnet can only mean "home".
float azMaxDeg();
// Manual azimuth range right now, homed or not.
void azRange(float& lo, float& hi);
// Re-aim at once if tracking (after the receiver direction changes).
void ctrlRetrack();

CtrlState ctrlState();
const char* stateName(CtrlState s);
String ctrlMsg();
bool ctrlBusyHoming();

// Latest sun position (updated every second when time and location are known).
bool sunNow(float& az, float& alt);
// Where the glass really faces: compass bearing, and height above the horizon.
void mirrorFacing(float azJoint, float elJoint, float& bearing, float& alt);
// Joint angles that send the sun to the receiver. False if unavailable.
bool jointsForSun(float sunAz, float sunAlt, float& az, float& el, String& why);
