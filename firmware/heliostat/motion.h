// Stepper axes on top of FastAccelStepper (step pulses generated in hardware,
// so Wi-Fi and the web server cannot disturb them). Angles are output-shaft
// (mirror) degrees after the 4:1 gearing. Azimuth 0 = magnet centre = north
// (+ az.trim), positive = clockwise from above. Elevation 0 = mirror upright.
#pragma once
#include <Arduino.h>
#include <FastAccelStepper.h>
#include "config.h"

class Axis {
 public:
  void begin(uint8_t index);
  float stepsPerDeg() const;
  float posDeg() const;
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
  bool ok() const { return s_ != nullptr; }

 private:
  void writeMs();
  void setSpeed(float rpm);
  uint8_t idx_ = 0;
  uint8_t ms_ = 16;
  bool inv_ = false;
  bool en_ = false;
  FastAccelStepper* s_ = nullptr;
};

extern Axis axes[2];
void motionBegin();
bool hallActive(uint8_t axis);  // debounced, true = magnet sensed
void hallTick();                // call often from loop()
