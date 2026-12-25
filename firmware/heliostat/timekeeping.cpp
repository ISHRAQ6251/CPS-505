#include "timekeeping.h"
#include <TinyGPSPlus.h>
#include <Wire.h>
#include <RTClib.h>
#include "app.h"
#include "config.h"
#include "settings.h"

static TinyGPSPlus gps;
static HardwareSerial gpsSerial(1);
static RTC_DS3231 rtc;

bool gpsRawEcho = false;
uint32_t rtcLastSyncUnix = 0;

static bool rtcOk = false, rtcLost = true;
static double rtcBase = 0;  // unix seconds at rtcBaseMs
static uint32_t rtcBaseMs = 0, rtcReadMs = 0;
static bool rtcEver = false;

static double gpsBase = 0;  // unix seconds at gpsBaseMs
static uint32_t gpsBaseMs = 0;
static bool gpsEver = false;

static double lastLat = 0, lastLon = 0;
static bool locEver = false;
static bool lockPrev = false;

// ---- calendar (days from civil, Howard Hinnant's algorithm) ----
static int64_t daysFromCivil(int y, int m, int d) {
  y -= m <= 2;
  int64_t era = (y >= 0 ? y : y - 399) / 400;
  int64_t yoe = y - era * 400;
  int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

double unixFromCivil(int y, int mo, int d, int h, int mi, double s) {
  return (double)daysFromCivil(y, mo, d) * 86400.0 + h * 3600.0 + mi * 60.0 + s;
}

void civilFromUnix(double unix, int& y, int& mo, int& d, int& h, int& mi, double& s) {
  int64_t whole = (int64_t)floor(unix);
  double frac = unix - (double)whole;
  int64_t z = whole / 86400;
  int64_t rem = whole - z * 86400;
  if (rem < 0) rem += 86400, z -= 1;
  z += 719468;
  int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  int64_t doe = z - era * 146097;
  int64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  int64_t mp = (5 * doy + 2) / 153;
  d = (int)(doy - (153 * mp + 2) / 5 + 1);
  mo = (int)(mp < 10 ? mp + 3 : mp - 9);
  y = (int)(yoe + era * 400 + (mo <= 2));
  h = (int)(rem / 3600);
  mi = (int)((rem % 3600) / 60);
  s = (double)(rem % 60) + frac;
}

String fmtUnix(double unix) {
  int y, mo, d, h, mi;
  double s;
  civilFromUnix(unix, y, mo, d, h, mi, s);
  char b[24];
  snprintf(b, sizeof b, "%04d-%02d-%02d %02d:%02d:%02d", y, mo, d, h, mi, (int)s);
  return b;
}

// ---- RTC ----
static void rtcRefresh() {
  if (!rtcOk) return;
  DateTime t = rtc.now();
  rtcBase = t.unixtime();
  rtcBaseMs = millis();
  rtcReadMs = rtcBaseMs;
  rtcEver = t.year() >= 2024 && t.year() < 2100;
}

bool rtcPresent() { return rtcOk; }
bool rtcTimeValid() { return rtcOk && !rtcLost && rtcEver; }

bool rtcRead(double& unix) {
  if (!rtcOk) return false;
  rtcRefresh();
  unix = rtcBase;
  return true;
}

static bool gpsTimeNow(double& unix) {
  if (!gpsEver) return false;
  unix = gpsBase + (millis() - gpsBaseMs) / 1000.0;
  return true;
}

static bool gpsLocked() {
  return gps.location.isValid() && gps.location.age() < GPS_FRESH_MS && gps.date.isValid() &&
         gps.time.isValid() && gps.time.age() < GPS_FRESH_MS && gps.date.year() >= 2024;
}

static bool writeRtc(double unix, String& msg, const char* from) {
  if (!rtcOk) return msg = "no DS3231 found on I2C", false;
  uint32_t t = (uint32_t)llround(unix);
  rtc.adjust(DateTime(t));
  rtcLost = false;
  rtcLastSyncUnix = t;
  rtcRefresh();
  msg = String("RTC set ") + from + ": " + fmtUnix(t) + " UTC";
  return true;
}

bool rtcSyncFromGps(String& msg) {
  double now;
  if (!gpsLocked() || !gpsTimeNow(now)) return msg = "no GPS lock with valid date and time", false;
  return writeRtc(now, msg, "from GPS");
}

bool rtcSetManual(int y, int mo, int d, int h, int mi, int s, String& msg) {
  if (y < 2024 || y > 2099 || mo < 1 || mo > 12 || d < 1 || d > 31 || h < 0 || h > 23 || mi < 0 ||
      mi > 59 || s < 0 || s > 59)
    return msg = "invalid date or time (use YYYY-MM-DD HH:MM:SS, UTC)", false;
  return writeRtc(unixFromCivil(y, mo, d, h, mi, s), msg, "manually");
}

// ---- setup / loop ----
void timeBegin() {
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Wire.begin(I2C_SDA, I2C_SCL);
  rtcOk = rtc.begin(&Wire);
  if (rtcOk) {
    rtcLost = rtc.lostPower();
    rtcRefresh();
  }
}

void timeTick() {
  while (gpsSerial.available()) {
    char c = gpsSerial.read();
    if (gpsRawEcho) Con.write((uint8_t)c);
    gps.encode(c);
  }

  bool locked = gpsLocked();
  if (locked && gps.time.isUpdated()) {
    // Take GPS time only with a real fix; without one the module may report
    // its own unsynchronised clock.
    double t = unixFromCivil(gps.date.year(), gps.date.month(), gps.date.day(), gps.time.hour(),
                             gps.time.minute(), gps.time.second() + gps.time.centisecond() / 100.0);
    gpsBase = t + gps.time.age() / 1000.0;
    gpsBaseMs = millis();
    gpsEver = true;
    (void)gps.time.value();  // clears isUpdated()
  }
  if (gps.location.isValid() && gps.location.age() < GPS_FRESH_MS) {
    lastLat = gps.location.lat();
    lastLon = gps.location.lng();
    locEver = true;
  }

  // RTC update "on every lock": on each transition from no lock to lock.
  if (locked && !lockPrev && cfg.rtcAuto && rtcOk) {
    String m;
    if (rtcSyncFromGps(m)) Con.println("INFO " + m + " (auto, new GPS lock)");
  }
  lockPrev = locked;

  if (rtcOk && millis() - rtcReadMs > RTC_REREAD_MS) rtcRefresh();
}

bool timeNow(double& unix, const char*& src) {
  src = "NONE";
  bool rtcGood = rtcTimeValid();
  switch (cfg.timeSource) {
    case TS_GPS:
      if (gpsTimeNow(unix)) return src = "GPS", true;
      return false;
    case TS_RTC:
      if (rtcGood) {
        unix = rtcBase + (millis() - rtcBaseMs) / 1000.0;
        return src = "RTC", true;
      }
      return false;
    default:  // both
      if (gpsEver && millis() - gpsBaseMs < GPS_TIME_PREFER_MS && gpsTimeNow(unix)) return src = "GPS", true;
      if (rtcGood) {
        unix = rtcBase + (millis() - rtcBaseMs) / 1000.0;
        return src = "RTC", true;
      }
      if (gpsTimeNow(unix)) return src = "GPS", true;
      return false;
  }
}

bool locNow(double& lat, double& lon) {
  if (!locEver) return false;
  lat = lastLat;
  lon = lastLon;
  return true;
}

GpsInfo gpsInfo() {
  GpsInfo g;
  g.fix = gps.location.isValid() && gps.location.age() < GPS_FRESH_MS;
  g.sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
  g.hdop = gps.hdop.isValid() ? gps.hdop.hdop() : 0;
  g.ageS = gps.location.isValid() ? gps.location.age() / 1000.0f : -1;
  g.lat = lastLat;
  g.lon = lastLon;
  g.everFix = locEver;
  return g;
}
