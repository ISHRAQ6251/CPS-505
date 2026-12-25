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
