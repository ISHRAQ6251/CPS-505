// Homing: find the centre of the magnet on each axis and call it 0.
// Sequence per axis (always approaching from the positive side, moving negative):
//   seek fast until the sensor triggers, back off past the entry edge,
//   cross slowly recording entry (e1) and exit (e2), centre = (e1 + e2) / 2.
// Order when homing both: elevation first, then azimuth.
#pragma once
#include <Arduino.h>

enum HomeResult : uint8_t { HOME_NONE, HOME_OK, HOME_FAILED };

void homeStart(bool az, bool el);
void homeAbort();
bool homeBusy();
void homeTick();
HomeResult homeTakeResult();  // returns the finished result once, then HOME_NONE

extern bool homed[2];
extern float homeWidthDeg[2];  // measured magnet width from the last homing
extern String homeMsg;         // progress text, or the error after a failure
