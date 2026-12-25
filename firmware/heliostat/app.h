// Shared lock between loop() and the async web server task.
// Every function that touches controller state runs while holding it.
#pragma once
#include <Arduino.h>

extern SemaphoreHandle_t gLock;

struct AppLock {
  AppLock() { xSemaphoreTake(gLock, portMAX_DELAY); }
  ~AppLock() { xSemaphoreGive(gLock); }
  AppLock(const AppLock&) = delete;
  AppLock& operator=(const AppLock&) = delete;
};

// Small helpers used by several modules.
inline float wrap360(float a) {
  a = fmodf(a, 360.0f);
  return a < 0 ? a + 360.0f : a;
}
inline float wrap180(float a) {
  a = wrap360(a);
  return a > 180.0f ? a - 360.0f : a;
}
String jsonEscape(const String& s);

// Serial console. This board has two USB-C ports: the native USB port
// (GPIO 19/20, "USB CDC On Boot") and a CH343 USB-UART bridge on UART0
// (GPIO 43/44). With CDC On Boot enabled, Serial is the native port and
// Serial0 the bridge; Con writes to both and commands are read from both,
// so the Serial Monitor works whichever port the cable is in.
class Console : public Print {
 public:
  size_t write(uint8_t c) override;
  size_t write(const uint8_t* buf, size_t len) override;
};
extern Console Con;
