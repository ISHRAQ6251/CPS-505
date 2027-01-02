// Stepper axes on top of FastAccelStepper (step pulses generated in hardware,
// so Wi-Fi and the web server cannot disturb them). Angles are output-shaft
// (joint) degrees after the 4:1 gearing, as in the CAD model:
//   azimuth   turns the whole yoke on the pole. 0 = magnet centre = glass faces
//             north (+ az.trim), positive = clockwise from above. The cables
//             cross this joint, so it stays inside one turn.
//   elevation turns the mirror in the yoke. 0 = upright, 90 = glass faces the
//             sky, 180 = upright facing backwards. No cables, no limit.
#pragma once
#include <Arduino.h>
#include <FastAccelStepper.h>
#include "config.h"

class Axis {
 public:
  void begin(uint8_t index);
  float stepsPerDeg() const;
  float posDeg() const;
  float targetDeg() const;                    // where the current move ends (= position when idle)
  int32_t posSteps() const;
  int32_t degToSteps(float deg) const;
  bool moveToDeg(float deg, float rpm = 0);   // rpm 0 = configured speed
  bool moveToSteps(int32_t target, float rpm = 0);
  bool run(int dir, float rpm);               // continuous, dir +1 / -1
  void stopSoft();                            // decelerate
  void stopNow();                             // abrupt stop
  bool running() const;
  void enable();
  void disable();
  bool enabled() const { return en_; }
  void setZeroHere(int32_t offsetSteps = 0);  // current position becomes -offset
  // Re-apply speed, acceleration, microstepping and direction from cfg.
  // Microstep and direction changes are only applied while stopped.
  void applyConfig();
  uint8_t microstep() const { return ms_; }
  // Motor test: count the pulses really present on the STEP pin, and compare
  // the EN and MS pins with what they should be. Returns "" or the first fault.
  void countPulses(bool on);
  uint32_t pulses() const;
  String pinFault() const;
  uint8_t stepPin() const;
  bool ok() const { return s_ != nullptr; }

 private:
  void writeMs();
  void setSpeed(float rpm);
  uint8_t idx_ = 0;
  uint8_t ms_ = 16;
  bool inv_ = false;
  bool en_ = false;
  bool aimed_ = false;                        // tgt_ belongs to the move in progress
  int32_t tgt_ = 0;
  FastAccelStepper* s_ = nullptr;
};

extern Axis axes[2];
void motionBegin();
bool hallActive(uint8_t axis);  // debounced, true = magnet sensed
void hallTick();                // call often from loop()
