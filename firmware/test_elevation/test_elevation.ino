// Motor test. Repeats forever, starting 3 s after power-up:
//   1. Y driver (elevation): 90 deg and back
//   2. X driver (azimuth):   30 deg and back
// The size of the movement shows which driver a motor is really connected to.
// Same pins, microstepping and speed as the old test code that worked. No libraries.
struct Driver { const char* name; int step, dir, en, ms1, ms2, ms3; };
const Driver X = {"X driver (azimuth)", 4, 5, 6, 7, 15, 16};
const Driver Y = {"Y driver (elevation)", 8, 9, 10, 11, 12, 13};

const float RPM = 20;              // motor speed
const float STEPS_PER_REV = 3200;  // 200 full steps x 16 microsteps
const float GEAR = 4;              // 20T to 80T pulley

// Both drivers get defined levels, also while only one moves: a floating STEP
// or EN pin can make the other motor buzz.
void begin(const Driver& d) {
  for (int p : {d.step, d.dir, d.en, d.ms1, d.ms2, d.ms3}) pinMode(p, OUTPUT);
  digitalWrite(d.step, LOW);
  digitalWrite(d.ms1, HIGH);  // all HIGH = 1/16 microstepping
  digitalWrite(d.ms2, HIGH);
  digitalWrite(d.ms3, HIGH);
  digitalWrite(d.en, LOW);    // LOW = driver on
}

void turn(const Driver& d, float deg) {
  Serial.printf("%s: %+.0f deg\n", d.name, deg);
  digitalWrite(d.dir, deg > 0 ? HIGH : LOW);
  delayMicroseconds(5);
  long steps = lround(fabs(deg) / 360 * GEAR * STEPS_PER_REV);
  unsigned long period = 60e6 / (RPM * STEPS_PER_REV);  // microseconds per step
  for (long i = 0; i < steps; i++) {
    digitalWrite(d.step, HIGH);
    delayMicroseconds(5);
    digitalWrite(d.step, LOW);
    delayMicroseconds(period - 5);
  }
  delay(1000);
}

void setup() {
  Serial.begin(115200);
  begin(X);
  begin(Y);
  delay(3000);
}

void loop() {
  turn(Y, 90);
  turn(Y, -90);
  delay(2000);
  turn(X, 30);
  turn(X, -30);
  delay(2000);
}
