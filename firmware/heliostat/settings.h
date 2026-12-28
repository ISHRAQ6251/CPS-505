// Persistent settings (NVS). One registry of keys shared by serial "set/get"
// and the web settings panel. See CLAUDE.md "Command interface" for the list.
#pragma once
#include <Arduino.h>

enum TimeSource : uint8_t { TS_BOTH = 0, TS_GPS = 1, TS_RTC = 2 };

struct Settings {
  char unitId[9];
  float trackInterval, trackMinAlt, trackHyst;
  bool trackAuto;
  uint8_t timeSource;
  bool rtcAuto;
  float tz;
  float speed[2], accel[2];  // motor rpm, motor rpm/s   [AZ, EL]
  uint8_t ms[2];             // microstep 1..16
  bool invert[2];
  float azTrim, azMargin;
  float homeSeek, homeCross, homeLimit, homeWidth, homeTol;
  bool homeBoot;
  // Receiver as seen from this heliostat. Metres; heights are above the level
  // the base stands on.
  float tgtAz, tgtDist, tgtH;  // bearing, pole centre to cylinder centre, middle of the cylinder
  float tgtDia, tgtLen;        // cylinder size, only used to judge and draw the beam
  float mirH;                  // elevation axle (mirror centre)
  String webUser, webPass, apSsid, apPass;
};

extern Settings cfg;

void settingsBegin();
// Validates, applies and saves one key. On failure returns false and sets err.
bool settingsSet(const String& key, const String& value, String& err);
bool settingsGet(const String& key, String& out);
void settingsList(String& out);   // "key = value" lines for serial
void settingsJson(String& out);   // "k":v,... (no braces) for /api/config
bool settingsSetCredential(const char* nvsKey, const String& value, String& err);
void settingsFactoryReset();
const char* timeSourceName(uint8_t ts);
bool parseBool(const String& s, bool& out);
