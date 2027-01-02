#include "motion.h"
#include "settings.h"
#include "app.h"
#include <driver/gpio.h>

static FastAccelStepperEngine engine;
static constexpr float RUN_DEG = 1000;  // "continuous" run, longer than any homing search
Axis axes[2];

struct AxisPins {
  uint8_t step, dir, en, ms1, ms2, ms3;
};
static const AxisPins PINS[2] = {
    {AZ_STEP, AZ_DIR, AZ_EN, AZ_MS1, AZ_MS2, AZ_MS3},
    {EL_STEP, EL_DIR, EL_EN, EL_MS1, EL_MS2, EL_MS3},
};

static bool hallStable[2] = {false, false};
static bool hallRaw[2] = {false, false};
static uint32_t hallChangedAt[2] = {0, 0};

void motionBegin() {
  engine.init();
  for (uint8_t i = 0; i < 2; i++) {
    pinMode(HALL_PIN[i], INPUT_PULLUP);
    delay(2);
    hallRaw[i] = hallStable[i] = digitalRead(HALL_PIN[i]) == LOW;
    axes[i].begin(i);
  }
}

void Axis::begin(uint8_t index) {
  idx_ = index;
  const AxisPins& p = PINS[idx_];
  pinMode(p.ms1, OUTPUT);
  pinMode(p.ms2, OUTPUT);
  pinMode(p.ms3, OUTPUT);
  s_ = engine.stepperConnectToPin(p.step);
  if (!s_) {
    Con.printf("ERR stepper %u could not be created\n", idx_);
    return;
  }
  s_->setEnablePin(p.en, true);  // LOW = enabled
  s_->setAutoEnable(false);
  ms_ = cfg.ms[idx_];
  inv_ = cfg.invert[idx_];
  writeMs();
  s_->setDirectionPin(p.dir, !inv_);
  setSpeed(0);
  disable();  // drivers stay off until home or engage
}

void Axis::writeMs() {
  // MS1 MS2 MS3: 1 = LLL, 2 = HLL, 4 = LHL, 8 = HHL, 16 = HHH
  const AxisPins& p = PINS[idx_];
  bool m1 = ms_ == 2 || ms_ == 8 || ms_ == 16;
  bool m2 = ms_ == 4 || ms_ == 8 || ms_ == 16;
  bool m3 = ms_ == 16;
  digitalWrite(p.ms1, m1);
  digitalWrite(p.ms2, m2);
  digitalWrite(p.ms3, m3);
}

float Axis::stepsPerDeg() const { return FULL_STEPS_PER_REV * ms_ * GEAR_RATIO / 360.0f; }
int32_t Axis::posSteps() const { return s_ ? s_->getCurrentPosition() : 0; }
float Axis::posDeg() const { return posSteps() / stepsPerDeg(); }
float Axis::targetDeg() const { return aimed_ && running() ? tgt_ / stepsPerDeg() : posDeg(); }
int32_t Axis::degToSteps(float deg) const { return (int32_t)lroundf(deg * stepsPerDeg()); }

void Axis::setSpeed(float rpm) {
  if (!s_) return;
  if (rpm <= 0) rpm = cfg.speed[idx_];
  float stepsPerMotorRev = FULL_STEPS_PER_REV * ms_;
  uint32_t hz = (uint32_t)max(1.0f, rpm * stepsPerMotorRev / 60.0f);
  int32_t acc = (int32_t)max(1.0f, cfg.accel[idx_] * stepsPerMotorRev / 60.0f);
  s_->setSpeedInHz(hz);
  s_->setAcceleration(acc);
}

bool Axis::moveToSteps(int32_t target, float rpm) {
  if (!s_ || !en_) return false;
  setSpeed(rpm);
  tgt_ = target;
  aimed_ = true;
  return s_->moveTo(target) == MOVE_OK;
}

bool Axis::moveToDeg(float deg, float rpm) { return moveToSteps(degToSteps(deg), rpm); }

bool Axis::run(int dir, float rpm) {
  if (!s_ || !en_) return false;
  setSpeed(rpm);
  aimed_ = false;
  // Not runForward()/runBackward(): after a forceStop() FastAccelStepper 2.0.2
  // cancels those at once. A move to a far target clears the stop. Every caller
  // stops it well before the end.
  return s_->moveTo(s_->getCurrentPosition() + (dir > 0 ? 1 : -1) * degToSteps(RUN_DEG)) == MOVE_OK;
}

void Axis::stopSoft() {
  aimed_ = false;
  if (s_) s_->stopMove();
}
void Axis::stopNow() {
  aimed_ = false;
  // On an idle motor forceStop() would stay pending and cancel a later move.
  if (s_ && s_->isRampGeneratorActive()) s_->forceStop();
}
bool Axis::running() const { return s_ && s_->isRunning(); }

void Axis::enable() {
  if (s_) s_->enableOutputs();
  en_ = true;
}
void Axis::disable() {
  stopNow();
  if (s_) s_->disableOutputs();
  en_ = false;
}

// ---- motor test ----
static volatile uint32_t pulseCount[2] = {0, 0};
static void ARDUINO_ISR_ATTR onStepEdge(void* n) { *(volatile uint32_t*)n = *(volatile uint32_t*)n + 1; }

void Axis::countPulses(bool on) {
  uint8_t pin = PINS[idx_].step;
  if (!on) return detachInterrupt(pin);
  pulseCount[idx_] = 0;
  gpio_input_enable((gpio_num_t)pin);  // read the pad back; the pulse output is untouched
  attachInterruptArg(pin, onStepEdge, (void*)&pulseCount[idx_], RISING);
}
uint32_t Axis::pulses() const { return pulseCount[idx_]; }
uint8_t Axis::stepPin() const { return PINS[idx_].step; }

String Axis::pinFault() const {
  const AxisPins& p = PINS[idx_];
  const uint8_t pin[4] = {p.en, p.ms1, p.ms2, p.ms3};
  const bool want[4] = {!en_, ms_ == 2 || ms_ == 8 || ms_ == 16, ms_ == 4 || ms_ == 8 || ms_ == 16, ms_ == 16};
  static const char* const NAME[4] = {"EN", "MS1", "MS2", "MS3"};
  for (uint8_t i = 0; i < 4; i++) {
    gpio_input_enable((gpio_num_t)pin[i]);
    if ((digitalRead(pin[i]) == HIGH) != want[i])
      return String(NAME[i]) + " (GPIO " + pin[i] + ") is " + (want[i] ? "LOW, should be HIGH" : "HIGH, should be LOW");
  }
  return "";
}

void Axis::setZeroHere(int32_t offsetSteps) {
  aimed_ = false;
  if (s_) s_->setCurrentPosition(-offsetSteps);
}

void Axis::applyConfig() {
  if (!s_) return;
  if (!running()) {
    if (cfg.ms[idx_] != ms_) {
      // Keep the same physical angle when the step size changes.
      int32_t pos = s_->getCurrentPosition();
      int32_t scaled = (int32_t)lround((double)pos * cfg.ms[idx_] / ms_);
      ms_ = cfg.ms[idx_];
      writeMs();
      s_->setCurrentPosition(scaled);
    }
    if (cfg.invert[idx_] != inv_) {
      inv_ = cfg.invert[idx_];
      s_->setDirectionPin(PINS[idx_].dir, !inv_);
    }
  }
  setSpeed(0);
}

// ---- Hall sensors, debounced by time ----

void hallTick() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < 2; i++) {
    bool raw = digitalRead(HALL_PIN[i]) == LOW;
    if (raw != hallRaw[i]) {
      hallRaw[i] = raw;
      hallChangedAt[i] = now;
    } else if (raw != hallStable[i] && now - hallChangedAt[i] >= HALL_DEBOUNCE_MS) {
      hallStable[i] = raw;
    }
  }
}

bool hallActive(uint8_t axis) { return hallStable[axis]; }
