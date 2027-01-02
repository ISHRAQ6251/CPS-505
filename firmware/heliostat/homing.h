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

// Azimuth and its magnet. The magnet sits at both ends of the cable window (0
// and a full turn), so reaching it means "go no further this way".
extern int8_t azBlock;         // direction (+1 / -1) not to turn in, 0 = free
void azMagnetTick();           // call after homeTick(); stops an unhomed azimuth on the magnet
bool azMagnetTripped();        // true once after such a stop
void azMagnetCancel();         // a new command or stop replaces the automatic back-off
