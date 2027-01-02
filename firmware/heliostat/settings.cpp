#include "settings.h"
#include <Preferences.h>
#include "config.h"
#include "app.h"

Settings cfg;
static Preferences prefs;

enum KeyType : uint8_t { K_FLOAT, K_BOOL, K_MS, K_SRC, K_ID };

struct KeyDef {
  const char* key;  // also the NVS key (max 15 chars)
  KeyType type;
  void* ptr;
  float mn, mx, def;
};

static const KeyDef KEYS[] = {
    {"unit.id", K_ID, cfg.unitId, 0, 0, 0},
    {"track.interval", K_FLOAT, &cfg.trackInterval, 2, 600, 10},
    {"track.minalt", K_FLOAT, &cfg.trackMinAlt, -5, 30, 5},
    {"track.hyst", K_FLOAT, &cfg.trackHyst, 0, 10, 1},
    {"track.auto", K_BOOL, &cfg.trackAuto, 0, 1, 1},
    {"time.source", K_SRC, &cfg.timeSource, 0, 2, TS_BOTH},
    {"rtc.auto", K_BOOL, &cfg.rtcAuto, 0, 1, 1},
    {"tz", K_FLOAT, &cfg.tz, -12, 14, 0},
    {"az.speed", K_FLOAT, &cfg.speed[AZ], 1, 90, 20},
    {"el.speed", K_FLOAT, &cfg.speed[EL], 1, 90, 20},
    {"az.accel", K_FLOAT, &cfg.accel[AZ], 1, 600, 60},
    {"el.accel", K_FLOAT, &cfg.accel[EL], 1, 600, 60},
    {"az.ms", K_MS, &cfg.ms[AZ], 1, 16, 16},
    {"el.ms", K_MS, &cfg.ms[EL], 1, 16, 16},
    {"az.invert", K_BOOL, &cfg.invert[AZ], 0, 1, 0},
    {"el.invert", K_BOOL, &cfg.invert[EL], 0, 1, 0},
    {"az.trim", K_FLOAT, &cfg.azTrim, -30, 30, 0},
    {"az.margin", K_FLOAT, &cfg.azMargin, 1, 20, 3},
    {"home.seek", K_FLOAT, &cfg.homeSeek, 1, 60, 15},
    {"home.cross", K_FLOAT, &cfg.homeCross, 0.5, 20, 2},
    {"home.limit", K_FLOAT, &cfg.homeLimit, 10, 370, 365},
    {"home.width", K_FLOAT, &cfg.homeWidth, 0, 30, 0},  // 0 = width check off
    {"home.tol", K_FLOAT, &cfg.homeTol, 5, 100, 40},
    {"home.boot", K_BOOL, &cfg.homeBoot, 0, 1, 1},
    {"tgt.az", K_FLOAT, &cfg.tgtAz, 0, 360, 180},
    {"tgt.dist", K_FLOAT, &cfg.tgtDist, 0.5, 10, 5},
    {"tgt.h", K_FLOAT, &cfg.tgtH, 0, 10, 1.5},
    {"tgt.dia", K_FLOAT, &cfg.tgtDia, 0.05, 3, 0.4},
    {"tgt.len", K_FLOAT, &cfg.tgtLen, 0.05, 3, 0.5},
    {"mir.h", K_FLOAT, &cfg.mirH, 0.3, 5, 0.87},
};
static constexpr size_t NKEYS = sizeof(KEYS) / sizeof(KEYS[0]);

static const char* const SRC_NAMES[] = {"both", "gps", "rtc"};
const char* timeSourceName(uint8_t ts) { return ts < 3 ? SRC_NAMES[ts] : "?"; }

bool parseBool(const String& s, bool& out) {
  String v = s;
  v.toLowerCase();
  if (v == "1" || v == "on" || v == "true" || v == "yes") return out = true, true;
  if (v == "0" || v == "off" || v == "false" || v == "no") return out = false, true;
  return false;
}

static const KeyDef* findKey(const String& key) {
  for (size_t i = 0; i < NKEYS; i++)
    if (key.equalsIgnoreCase(KEYS[i].key)) return &KEYS[i];
  return nullptr;
}

static String fmtNum(float v) {
  char b[16];
  snprintf(b, sizeof b, "%g", v);
  return b;
}

static String valueOf(const KeyDef& k) {
  switch (k.type) {
    case K_FLOAT: return fmtNum(*(float*)k.ptr);
    case K_BOOL: return *(bool*)k.ptr ? "1" : "0";
    case K_MS: return String(*(uint8_t*)k.ptr);
    case K_SRC: return timeSourceName(*(uint8_t*)k.ptr);
    case K_ID: return String((const char*)k.ptr);
  }
  return "";
}

void settingsBegin() {
  prefs.begin("helio", false);
  for (size_t i = 0; i < NKEYS; i++) {
    const KeyDef& k = KEYS[i];
    switch (k.type) {
      case K_FLOAT: *(float*)k.ptr = prefs.getFloat(k.key, k.def); break;
      case K_BOOL: *(bool*)k.ptr = prefs.getBool(k.key, k.def != 0); break;
      case K_MS:
      case K_SRC: *(uint8_t*)k.ptr = prefs.getUChar(k.key, (uint8_t)k.def); break;
      case K_ID: {
        String s = prefs.getString(k.key, DEF_UNIT_ID);
        strlcpy((char*)k.ptr, s.c_str(), sizeof(cfg.unitId));
        break;
      }
    }
  }
  cfg.webUser = prefs.getString("web.user", DEF_WEB_USER);
  cfg.webPass = prefs.getString("web.pass", DEF_WEB_PASS);
  cfg.apSsid = prefs.getString("wifi.ssid", DEF_AP_SSID);
  cfg.apPass = prefs.getString("wifi.pass", DEF_AP_PASS);
}

// The receiver must be physically possible: its bottom above the ground, its
// side clear of the turning mirror. Only checked against the value being changed.
static bool receiverFits(const void* p, float v, String& err) {
  const float CLEAR = 0.3f, EPS = 0.0005f;  // m, mirror corner to pole centre plus a little air
  float h = p == &cfg.tgtH ? v : cfg.tgtH, len = p == &cfg.tgtLen ? v : cfg.tgtLen;
  float dist = p == &cfg.tgtDist ? v : cfg.tgtDist, dia = p == &cfg.tgtDia ? v : cfg.tgtDia;
  if ((p == &cfg.tgtH || p == &cfg.tgtLen) && h < len / 2 - EPS) {
    err = p == &cfg.tgtH ? "receiver height must be at least " + String(len / 2, 2) + " m, or the cylinder reaches below the ground"
                         : "cylinder height can be at most " + String(h * 2, 2) + " m here, or it reaches below the ground; raise the receiver first";
    return false;
  }
  if ((p == &cfg.tgtDist || p == &cfg.tgtDia) && dist < dia / 2 + CLEAR - EPS) {
    err = p == &cfg.tgtDist ? "receiver distance must be at least " + String(dia / 2 + CLEAR, 2) + " m, or the cylinder touches the mirror"
                            : "cylinder diameter can be at most " + String((dist - CLEAR) * 2, 2) + " m here, or it touches the mirror; move the receiver away first";
    return false;
  }
  return true;
}

bool settingsSet(const String& key, const String& value, String& err) {
  const KeyDef* k = findKey(key);
  if (!k) return err = "unknown key '" + key + "' (try: config)", false;
  size_t saved = 0;  // bytes written to flash, 0 = failed
  switch (k->type) {
    case K_FLOAT: {
      char* end;
      float v = strtof(value.c_str(), &end);
      if (end == value.c_str() || *end) return err = "not a number", false;
      if (!(v >= k->mn && v <= k->mx)) return err = "out of range " + fmtNum(k->mn) + ".." + fmtNum(k->mx), false;
      if (!receiverFits(k->ptr, v, err)) return false;
      *(float*)k->ptr = v;
      saved = prefs.putFloat(k->key, v);
      break;
    }
    case K_BOOL: {
      bool b;
      if (!parseBool(value, b)) return err = "use on or off", false;
      *(bool*)k->ptr = b;
      saved = prefs.putBool(k->key, b);
      break;
    }
    case K_MS: {
      int v = value.toInt();
      if (v != 1 && v != 2 && v != 4 && v != 8 && v != 16) return err = "must be 1, 2, 4, 8 or 16", false;
      *(uint8_t*)k->ptr = v;
      saved = prefs.putUChar(k->key, v);
      break;
    }
    case K_SRC: {
      int v = -1;
      for (int i = 0; i < 3; i++)
        if (value.equalsIgnoreCase(SRC_NAMES[i])) v = i;
      if (v < 0) return err = "use both, gps or rtc", false;
      *(uint8_t*)k->ptr = v;
      saved = prefs.putUChar(k->key, v);
      break;
    }
    case K_ID: {
      if (!value.length() || value.length() > 8) return err = "1 to 8 characters", false;
      strlcpy((char*)k->ptr, value.c_str(), sizeof(cfg.unitId));
      saved = prefs.putString(k->key, value);
      break;
    }
  }
  if (!saved) return err = "changed until restart only: saving to flash failed", false;
  return true;
}

bool settingsGet(const String& key, String& out) {
  const KeyDef* k = findKey(key);
  if (!k) return false;
  out = valueOf(*k);
  return true;
}

void settingsList(String& out) {
  for (size_t i = 0; i < NKEYS; i++) {
    out += KEYS[i].key;
    out += " = ";
    out += valueOf(KEYS[i]);
    out += '\n';
  }
}

void settingsJson(String& out) {
  for (size_t i = 0; i < NKEYS; i++) {
    const KeyDef& k = KEYS[i];
    if (i) out += ',';
    out += '"';
    out += k.key;
    out += "\":";
    bool str = k.type == K_SRC || k.type == K_ID;
    if (str) out += '"';
    out += str ? jsonEscape(valueOf(k)) : valueOf(k);
    if (str) out += '"';
  }
}

bool settingsSetCredential(const char* nvsKey, const String& value, String& err) {
  String* dst = nullptr;
  size_t minLen = 1, maxLen = 32;
  if (!strcmp(nvsKey, "web.user")) dst = &cfg.webUser;
  else if (!strcmp(nvsKey, "web.pass")) dst = &cfg.webPass, minLen = 4, maxLen = 64;
  else if (!strcmp(nvsKey, "wifi.ssid")) dst = &cfg.apSsid;
  else if (!strcmp(nvsKey, "wifi.pass")) dst = &cfg.apPass, minLen = 8, maxLen = 63;
  if (!dst) return err = "unknown credential", false;
  if (value.length() < minLen || value.length() > maxLen)
    return err = "length must be " + String(minLen) + ".." + String(maxLen), false;
  *dst = value;
  prefs.putString(nvsKey, value);
  return true;
}

void settingsFactoryReset() { prefs.clear(); }
