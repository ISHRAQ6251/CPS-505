#include "commands.h"
#include "app.h"
#include "config.h"
#include "homing.h"
#include "motion.h"
#include "settings.h"
#include "timekeeping.h"
#include "tracker.h"
#include "webui.h"

static uint32_t rebootAt = 0;
static uint32_t factoryArmedAt = 0;

static const char HELP[] =
    "stop | !                      halt both axes now, hold position\n"
    "release                       drivers off, axes turn by hand (home needed)\n"
    "engage                        drivers on again\n"
    "home [az|el]                  find magnet centre (both: elevation, then azimuth)\n"
    "track start | track stop      sun tracking on/off\n"
    "move az <deg> | move el <deg> manual absolute mirror move (overrides tracking)\n"
    "jog az <+-deg> | jog el <+-deg>  manual relative move\n"
    "test az | test el             turn 20 deg slowly and check the pulses at the ESP32 pin\n"
    "target [az <deg> | dist <m> | h <m>]   receiver: direction, distance, height of its middle\n"
    "sun                           sun position and the mirror pose it needs\n"
    "gps | gps raw on|off          GPS status / raw NMEA echo\n"
    "time                          GPS, RTC and active time\n"
    "time source gps|rtc|both      choose the time source\n"
    "rtc sync                      set RTC from GPS now\n"
    "rtc set YYYY-MM-DD HH:MM:SS   set RTC manually (UTC)\n"
    "rtc auto on|off               set RTC on every GPS lock\n"
    "set <key> <value> | get <key> | config   settings\n"
    "wifi | wifi ssid \"..\" | wifi pass \"..\" | wifi restart   hotspot (serial only)\n"
    "web user \"..\" | web pass \"..\"   web login (serial only)\n"
    "status | help | reboot | factory reset";

static int tokenize(const String& line, String* tok, int maxTok) {
  int n = 0;
  size_t i = 0, len = line.length();
  while (i < len && n < maxTok) {
    while (i < len && isspace((unsigned char)line[i])) i++;
    if (i >= len) break;
    String t;
    if (line[i] == '"') {
      i++;
      while (i < len && line[i] != '"') t += line[i++];
      i++;
    } else {
      while (i < len && !isspace((unsigned char)line[i])) t += line[i++];
    }
    tok[n++] = t;
  }
  return n;
}

static bool is(const String& a, const char* b) { return a.equalsIgnoreCase(b); }

static bool toFloat(const String& s, float& v) {
  if (!s.length()) return false;
  char* end;
  v = strtof(s.c_str(), &end);
  return *end == 0;
}

static int axisArg(const String& s) {
  if (is(s, "az") || is(s, "x")) return AZ;
  if (is(s, "el") || is(s, "y")) return EL;
  return -1;
}

static String f1(float v) { return String(v, 1); }

static String receiverText() {
  return "receiver bearing " + f1(cfg.tgtAz) + ", " + String(cfg.tgtDist, 2) + " m away, " + String(cfg.tgtH, 2) +
         " m high (" + f1(fabsf(receiverAlt())) + (receiverAlt() < 0 ? " deg down" : " deg up") + " from the mirror)";
}

static void cmdStatus(Reply& r) {
  float b, e, sa, sl, ja = axes[AZ].posDeg(), je = axes[EL].posDeg();
  float azLo, azHi;
  azRange(azLo, azHi);
  mirrorFacing(ja, je, b, e);
  r.line(String("state   ") + stateName(ctrlState()) + "  (" + ctrlMsg() + ")");
  r.line(String("homed   az ") + (homed[AZ] ? "yes" : "no") + ", el " + (homed[EL] ? "yes" : "no") +
         "   drivers " + (axes[AZ].enabled() ? "on" : "off") + "/" + (axes[EL].enabled() ? "on" : "off"));
  r.line("joints  azimuth " + f1(ja) + " (" + f1(azLo) + " to " + f1(azHi) + ")  elevation " + f1(wrap180(je)));
  if (homed[AZ] && homed[EL]) r.line("glass   faces bearing " + f1(b) + "  height " + f1(e));
  else r.line("glass   direction unknown (not homed)");
  r.line("target  " + receiverText());
  if (sunNow(sa, sl)) r.line("sun     azimuth " + f1(sa) + "  altitude " + f1(sl));
  else r.line("sun     unknown (needs time and location)");
  double u;
  const char* src;
  if (timeNow(u, src)) r.line("time    " + fmtUnix(u) + " UTC from " + src + " (mode " + timeSourceName(cfg.timeSource) + ")");
  else r.line(String("time    not available (mode ") + timeSourceName(cfg.timeSource) + ")");
  GpsInfo g = gpsInfo();
  r.line(String("gps     ") + (g.fix ? "LOCK" : "no fix") + ", " + g.sats + " sats");
  r.msg = stateName(ctrlState());
}

static void cmdGps(String* t, int n, Reply& r) {
  if (n >= 3 && is(t[1], "raw")) {
    bool on;
    if (!parseBool(t[2], on)) return r.fail("use: gps raw on|off");
    gpsRawEcho = on;
    r.msg = on ? "raw NMEA echo on" : "raw NMEA echo off";
    return;
  }
  GpsInfo g = gpsInfo();
  r.line(String("fix   ") + (g.fix ? "yes" : "no") + ", sats " + g.sats + ", hdop " + String(g.hdop, 1));
  if (g.everFix) {
    r.line("lat   " + String(g.lat, 6) + "   lon " + String(g.lon, 6));
    r.line("age   " + String(g.ageS, 1) + " s");
  }
  r.msg = g.fix ? "GPS LOCK" : g.everFix ? "GPS fix lost, using last location" : "no fix yet";
}

static void cmdTime(String* t, int n, Reply& r) {
  if (n >= 3 && is(t[1], "source")) {
    String err;
    if (!settingsSet("time.source", t[2], err)) return r.fail(err);
    r.msg = String("time source = ") + timeSourceName(cfg.timeSource);
    return;
  }
  double u;
  const char* src;
  bool ok = timeNow(u, src);
  double ru;
  if (rtcPresent() && rtcRead(ru))
    r.line("rtc     " + fmtUnix(ru) + " UTC" + (rtcTimeValid() ? "" : "  (lost power: not trusted until set)"));
  else r.line("rtc     not found on I2C");
  r.line(String("mode    ") + timeSourceName(cfg.timeSource) + ", rtc auto " + (cfg.rtcAuto ? "on" : "off"));
  if (rtcLastSyncUnix) r.line("rtc set " + fmtUnix(rtcLastSyncUnix) + " UTC (this boot)");
  if (!ok) return r.fail("no valid time yet");
  r.msg = fmtUnix(u) + " UTC from " + src;
}

static void cmdRtc(String* t, int n, Reply& r) {
  String m;
  if (n >= 2 && is(t[1], "sync")) {
    if (!rtcSyncFromGps(m)) return r.fail(m);
    r.msg = m;
  } else if (n >= 4 && is(t[1], "set")) {
    int y, mo, d, h, mi, s;
    if (sscanf(t[2].c_str(), "%d-%d-%d", &y, &mo, &d) != 3 || sscanf(t[3].c_str(), "%d:%d:%d", &h, &mi, &s) != 3)
      return r.fail("use: rtc set YYYY-MM-DD HH:MM:SS (UTC)");
    if (!rtcSetManual(y, mo, d, h, mi, s, m)) return r.fail(m);
    r.msg = m;
  } else if (n >= 3 && is(t[1], "auto")) {
    String err;
    if (!settingsSet("rtc.auto", t[2], err)) return r.fail(err);
    r.msg = String("rtc auto ") + (cfg.rtcAuto ? "on" : "off");
  } else {
    r.fail("use: rtc sync | rtc set YYYY-MM-DD HH:MM:SS | rtc auto on|off");
  }
}

static void cmdTarget(String* t, int n, Reply& r) {
  if (n >= 3) {
    const char* key = is(t[1], "az") ? "tgt.az" : is(t[1], "dist") ? "tgt.dist" : is(t[1], "h") ? "tgt.h" : nullptr;
    if (!key) return r.fail("use: target az <deg> | target dist <m> | target h <m>");
    String err;
    if (!settingsSet(key, t[2], err)) return r.fail(err);
    ctrlRetrack();
  }
  r.msg = receiverText();
}

static void cmdSun(Reply& r) {
  float az, alt;
  if (!sunNow(az, alt)) return r.fail("unknown: needs valid time and a GPS location");
  r.line("sun     azimuth " + f1(az) + "  altitude " + f1(alt));
  float ja, je, b, e;
  String why;
  if (jointsForSun(az, alt, ja, je, why)) {
    mirrorFacing(ja, je, b, e);
    r.line("glass   must face bearing " + f1(b) + "  height " + f1(e));
    r.line("joints  azimuth " + f1(ja) + "  elevation " + f1(wrap180(je)));
  } else r.line("mirror  " + why);
  r.msg = "sun " + f1(az) + " / " + f1(alt);
}

static void cmdSet(String* t, int n, Reply& r) {
  if (n < 3) return r.fail("use: set <key> <value>   (list keys with: config)");
  String key = t[1];
  key.toLowerCase();
  int ax = key.startsWith("az.") ? AZ : key.startsWith("el.") ? EL : -1;
  bool needsStop = key.endsWith(".ms") || key.endsWith(".invert");
  if (ax >= 0 && needsStop && (axes[ax].running() || homeBusy())) return r.fail("stop the axis first");
  String err;
  if (!settingsSet(key, t[2], err)) return r.fail(err);
  if (ax >= 0) axes[ax].applyConfig();
  if (key.startsWith("tgt.") || key == "mir.h" || key == "az.trim") ctrlRetrack();
  String v;
  settingsGet(key, v);
  r.msg = key + " = " + v;
}

static void cmdWifi(String* t, int n, Reply& r) {
  String err;
  if (n >= 3 && (is(t[1], "ssid") || is(t[1], "pass"))) {
    bool ssid = is(t[1], "ssid");
    if (!settingsSetCredential(ssid ? "wifi.ssid" : "wifi.pass", t[2], err)) return r.fail(err);
    r.msg = String(ssid ? "hotspot name" : "hotspot password") + " saved; applies after 'wifi restart' or reboot";
  } else if (n >= 2 && is(t[1], "restart")) {
    webRestartAp();
    r.msg = "hotspot restarted as " + cfg.apSsid;
  } else {
    r.line("ssid     " + cfg.apSsid);
    r.line("address  http://" + webIp());
    r.line("clients  " + String(webClientCount()));
    r.msg = "hotspot " + cfg.apSsid;
  }
}

static void cmdWeb(String* t, int n, Reply& r) {
  if (n < 3 || !(is(t[1], "user") || is(t[1], "pass"))) return r.fail("use: web user \"name\" | web pass \"password\"");
  String err;
  bool user = is(t[1], "user");
  if (!settingsSetCredential(user ? "web.user" : "web.pass", t[2], err)) return r.fail(err);
  webClearSessions();
  r.msg = String(user ? "web username" : "web password") + " saved; web sessions signed out";
}

void runCommand(const String& line, bool fromWeb, Reply& r) {
  String t[6];
  int n = tokenize(line, t, 6);
  if (!n) return r.fail("empty command");
  const String& c = t[0];
  String m;

  // Always allowed, even while homing.
  if (is(c, "stop") || c == "!" || is(c, "stopall")) {
    ctrlStop();
    r.msg = "stopped, " + holdText();
    return;
  }
  if (is(c, "release")) {
    ctrlRelease();
    r.msg = "drivers off, axes free (home needed)";
    return;
  }

  bool serialOnly = is(c, "wifi") || is(c, "web") || (is(c, "factory"));
  if (fromWeb && serialOnly) return r.fail("only over USB serial");

  bool motion = is(c, "home") || is(c, "move") || is(c, "jog") || is(c, "engage") || is(c, "test") ||
                (is(c, "track") && n >= 2 && is(t[1], "start"));
  if (motion && homeBusy() && !is(c, "track")) return r.fail("busy homing (send stop to abort)");

  if (is(c, "help") || c == "?") {
    if (!fromWeb) r.line(HELP);
    r.msg = "commands listed";
  } else if (is(c, "status")) {
    cmdStatus(r);
  } else if (is(c, "engage")) {
    if (!ctrlEngage(m)) return r.fail(m);
    r.msg = m;
  } else if (is(c, "home")) {
    int ax = n >= 2 ? axisArg(t[1]) : -1;
    if (n >= 2 && ax < 0) return r.fail("use: home | home az | home el");
    if (!ctrlHome(ax != EL, ax != AZ, m)) return r.fail(m);
    r.msg = m;
  } else if (is(c, "track")) {
    if (n >= 2 && is(t[1], "start")) {
      ctrlTrackStart(m);
      r.msg = m;
    } else if (n >= 2 && is(t[1], "stop")) {
      ctrlTrackStop();
      r.msg = "tracking stopped, " + holdText();
    } else {
      r.msg = String(stateName(ctrlState())) + " (" + ctrlMsg() + ")";
    }
  } else if (is(c, "move") || is(c, "jog")) {
    int ax = n >= 3 ? axisArg(t[1]) : -1;
    float v;
    if (ax < 0 || !toFloat(t[2], v)) return r.fail(String("use: ") + c + " az <deg> | " + c + " el <deg>");
    bool ok = is(c, "move") ? ctrlMove(ax, v, m) : ctrlJog(ax, v, m);
    if (!ok) return r.fail(m);
    r.msg = m;
  } else if (is(c, "test")) {
    int ax = n >= 2 ? axisArg(t[1]) : -1;
    if (ax < 0) return r.fail("use: test az | test el");
    if (!ctrlTest(ax, m)) return r.fail(m);
    r.msg = m;
  } else if (is(c, "target")) {
    cmdTarget(t, n, r);
  } else if (is(c, "sun")) {
    cmdSun(r);
  } else if (is(c, "gps")) {
    cmdGps(t, n, r);
  } else if (is(c, "time")) {
    cmdTime(t, n, r);
  } else if (is(c, "rtc")) {
    cmdRtc(t, n, r);
  } else if (is(c, "set")) {
    cmdSet(t, n, r);
  } else if (is(c, "get")) {
    String v;
    if (n < 2 || !settingsGet(t[1], v)) return r.fail("unknown key (list keys with: config)");
    r.msg = t[1] + " = " + v;
  } else if (is(c, "config")) {
    String all;
    settingsList(all);
    all.trim();
    r.line(all);
    r.msg = "settings listed";
  } else if (is(c, "wifi")) {
    cmdWifi(t, n, r);
  } else if (is(c, "web")) {
    cmdWeb(t, n, r);
  } else if (is(c, "reboot")) {
    ctrlStop();
    rebootAt = millis() + 600;
    r.msg = "rebooting";
  } else if (is(c, "factory") && n >= 2 && is(t[1], "reset")) {
    if (!factoryArmedAt || millis() - factoryArmedAt > 10000) {
      factoryArmedAt = millis();
      r.msg = "send 'factory reset' again within 10 s to erase all settings";
    } else {
      ctrlStop();
      settingsFactoryReset();
      rebootAt = millis() + 600;
      r.msg = "settings erased, rebooting with defaults";
    }
  } else {
    r.fail("unknown command '" + c + "' (try: help)");
  }
}

void printReply(const Reply& r) {
  if (r.info.length()) Con.print(r.info);
  Con.print(r.ok ? "OK " : "ERR ");
  Con.println(r.msg);
}

void commandsTick() {
  if (rebootAt && (int32_t)(millis() - rebootAt) >= 0) ESP.restart();
}

String jsonEscape(const String& s) {
  String o;
  o.reserve(s.length() + 4);
  for (size_t i = 0; i < s.length(); i++) {
    char ch = s[i];
    if (ch == '"' || ch == '\\') o += '\\', o += ch;
    else if (ch == '\n') o += "\\n";
    else if ((uint8_t)ch < 0x20) o += ' ';
    else o += ch;
  }
  return o;
}

String statusJson() {
  double u = 0;
  const char* src;
  bool tv = timeNow(u, src);
  GpsInfo g = gpsInfo();
  float sa = 0, sl = 0;
  bool sv = sunNow(sa, sl);
  String lat = g.everFix ? String(g.lat, 6) : String("null");
  String lon = g.everFix ? String(g.lon, 6) : String("null");
  float azLo, azHi;
  azRange(azLo, azHi);
  char buf[896];
  snprintf(buf, sizeof buf,
           "{\"t\":%.0f,\"tz\":%g,\"gps\":{\"fix\":%d,\"sat\":%u,\"age\":%.1f},\"ts\":\"%s\",\"ta\":\"%s\","
           "\"st\":\"%s\",\"msg\":\"%s\",\"homed\":%d,\"en\":%d,\"sv\":%d,\"sun\":[%.2f,%.2f],"
           "\"mir\":[%.2f,%.2f],\"set\":[%.2f,%.2f],\"azn\":%.1f,\"azm\":%.1f,\"trim\":%g,\"tgt\":[%.1f,%.2f],\"rcv\":[%.3f,%.3f,%.3f,%.3f,%.3f],\"unit\":\"%s\",\"lat\":%s,\"lon\":%s,\"mv\":%d}",
           tv ? u : 0.0, cfg.tz, g.fix, (unsigned)g.sats, g.ageS < 0 ? 0 : g.ageS, timeSourceName(cfg.timeSource),
           tv ? src : "NONE", stateName(ctrlState()), jsonEscape(ctrlMsg()).c_str(), homed[AZ] && homed[EL],
           axes[AZ].enabled() && axes[EL].enabled(), sv, sa, sl, axes[AZ].posDeg(),
           axes[EL].posDeg(), axes[AZ].targetDeg(), axes[EL].targetDeg(), azLo, azHi, cfg.azTrim, cfg.tgtAz, receiverAlt(),
           cfg.tgtDist, cfg.tgtH, cfg.tgtDia, cfg.tgtLen, cfg.mirH,
           jsonEscape(cfg.unitId).c_str(), lat.c_str(), lon.c_str(),
           axes[AZ].running() || axes[EL].running());
  return buf;
}

static void kv(String& o, const char* k, const String& v) {
  o += ",\"";
  o += k;
  o += "\":\"";
  o += jsonEscape(v);
  o += '"';
}

String configJson() {
  String o = "{";
  settingsJson(o);
  GpsInfo g = gpsInfo();
  kv(o, "lat", g.everFix ? String(g.lat, 5) : String("-"));
  kv(o, "lon", g.everFix ? String(g.lon, 5) : String("-"));
  kv(o, "sat", String(g.sats));
  kv(o, "hdop", String(g.hdop, 1));
  kv(o, "age", g.ageS < 0 ? String("-") : String(g.ageS, 1) + " s");
  kv(o, "ssid", cfg.apSsid);
  kv(o, "ip", webIp());
  kv(o, "clients", String(webClientCount()));
  kv(o, "fw", FW_VERSION);
  kv(o, "up", String(millis() / 1000) + " s");
  kv(o, "heap", String(ESP.getFreeHeap() / 1024) + " KB");
  kv(o, "width.az", String(homeWidthDeg[AZ], 1));
  kv(o, "width.el", String(homeWidthDeg[EL], 1));
  o += '}';
  return o;
}
