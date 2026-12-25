// CPS-505 heliostat controller (ESP32-S3 N16R8).
// Tracks the sun with SolTrack (GPS location + GPS/RTC time) and points the
// mirror normal halfway between the sun and the receiver.
// Control: USB serial at 115200 (type "help") and a web page on the unit's own
// hotspot at http://192.168.4.1. Project notes and decisions: CLAUDE.md.
//
// Arduino IDE settings: Board "ESP32S3 Dev Module", USB CDC On Boot: Enabled,
// Flash Size 16MB, PSRAM: OPI PSRAM.
// Libraries: FastAccelStepper, ESP Async WebServer + Async TCP (ESP32Async),
// TinyGPSPlus, RTClib. SolTrack is included in this folder.

#include "app.h"
#include "config.h"
#include "settings.h"
#include "motion.h"
#include "timekeeping.h"
#include "homing.h"
#include "tracker.h"
#include "commands.h"
#include "webui.h"

SemaphoreHandle_t gLock;
static String serialLine;

static void serialPoll() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (serialLine.length() < 200) serialLine += c;
      continue;
    }
    String line = serialLine;
    serialLine = "";
    line.trim();
    if (!line.length()) continue;
    Reply r;
    {
      AppLock lock;
      runCommand(line, false, r);
    }
    printReply(r);
  }
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);

  gLock = xSemaphoreCreateMutex();
  {
    AppLock lock;
    settingsBegin();
    motionBegin();
    timeBegin();
    webBegin();
    trackerBegin();
  }

  Serial.printf("\nCPS-505 heliostat, unit %s, firmware %s\n", cfg.unitId, FW_VERSION);
  Serial.printf("Hotspot \"%s\" -> http://%s   RTC %s\n", cfg.apSsid.c_str(), webIp().c_str(),
                rtcPresent() ? (rtcTimeValid() ? "ok" : "found, time not set") : "not found");
  Serial.println("Type 'help' for commands.");
}

void loop() {
  serialPoll();
  {
    AppLock lock;
    timeTick();
    hallTick();
    homeTick();
    trackerTick();
  }
  commandsTick();
  delay(1);  // yield; step pulses are generated in hardware
}
