// GPS (NEO-6M via TinyGPSPlus), DS3231 RTC and the selectable time source.
// All times are UTC. Between updates the ESP32's millis() carries the clock.
#pragma once
#include <Arduino.h>

void timeBegin();
void timeTick();  // read GPS bytes, detect lock, re-read RTC

// Current UTC as unix seconds (with fraction). src is "GPS", "RTC" or "NONE".
bool timeNow(double& unix, const char*& src);
// Location from GPS. Valid once a fresh fix has been seen since boot; the last
// coordinates are kept if the fix is lost later (the heliostat does not move).
bool locNow(double& lat, double& lon);

struct GpsInfo {
  bool fix;        // fresh fix right now
  uint32_t sats;
  float hdop;
  float ageS;      // age of the last location fix, seconds
  double lat, lon; // last known
  bool everFix;
};
GpsInfo gpsInfo();

bool rtcPresent();
bool rtcTimeValid();               // present and not flagged as having lost power
bool rtcRead(double& unix);        // fresh read (for the "time" command)
bool rtcSyncFromGps(String& msg);  // needs a GPS lock
bool rtcSetManual(int y, int mo, int d, int h, int mi, int s, String& msg);

extern bool gpsRawEcho;
extern uint32_t rtcLastSyncUnix;  // last time the RTC was set (0 = not this boot)

// Calendar helpers (UTC).
double unixFromCivil(int y, int mo, int d, int h, int mi, double s);
void civilFromUnix(double unix, int& y, int& mo, int& d, int& h, int& mi, double& s);
String fmtUnix(double unix);  // "YYYY-MM-DD HH:MM:SS"
