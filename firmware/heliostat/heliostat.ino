// CSP-505 heliostat controller (ESP32-S3 N16R8).
// Tracks the sun with SolTrack (GPS location + GPS/RTC time) and points the
// mirror normal halfway between the sun and the receiver.
// Control: USB serial at 115200 (type "help") and a web page on the unit's own
// hotspot at http://192.168.4.1. Project notes and decisions: CLAUDE.md.
//
// Board: ESP32-S3-WROOM-1 N16R8 dev board with two USB-C ports (native USB and CH343).
// Arduino IDE settings: Board "ESP32S3 Dev Module", USB CDC On Boot: Enabled,
// Flash Size 16MB, PSRAM: OPI PSRAM, Partition Scheme: 16M Flash (3MB APP/9.9MB FATFS).
// The serial console answers on either USB-C port.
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
Console Con;

#if ARDUINO_USB_CDC_ON_BOOT
#define HAVE_UART_CONSOLE 1  // Serial = native USB, Serial0 = CH343 bridge
#else
#define HAVE_UART_CONSOLE 0  // Serial is already the UART (CH343 bridge)
#endif

size_t Console::write(uint8_t c) {
#if HAVE_UART_CONSOLE
  Serial0.write(c);
#endif
  return Serial.write(c);
}
size_t Console::write(const uint8_t* buf, size_t len) {
#if HAVE_UART_CONSOLE
  Serial0.write(buf, len);
#endif
  return Serial.write(buf, len);
}

static void runLine(String line) {
  line.trim();
  if (!line.length()) return;
  Reply r;
  {
    AppLock lock;
    runCommand(line, false, r);
  }
  printReply(r);
}

static void pollStream(Stream& in, String& buf) {
  while (in.available()) {
    char c = (char)in.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (buf.length() < 200) buf += c;
      continue;
    }
    String line = buf;
    buf = "";
    runLine(line);
  }
}

static String usbLine, uartLine;
static void serialPoll() {
  pollStream(Serial, usbLine);
#if HAVE_UART_CONSOLE
  pollStream(Serial0, uartLine);
#endif
}

void setup() {
  Serial.begin(115200);
#if HAVE_UART_CONSOLE
  Serial0.begin(115200);
#endif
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

  Con.printf("\nCSP-505 heliostat, unit %s, firmware %s\n", cfg.unitId, FW_VERSION);
  Con.printf("Hotspot \"%s\" -> http://%s   RTC %s\n", cfg.apSsid.c_str(), webIp().c_str(),
                rtcPresent() ? (rtcTimeValid() ? "ok" : "found, time not set") : "not found");
  Con.println("Type 'help' for commands.");
}

void loop() {
  serialPoll();
  {
    AppLock lock;
    timeTick();
    hallTick();
    homeTick();
    azMagnetTick();
    trackerTick();
  }
  commandsTick();
  delay(1);  // yield; step pulses are generated in hardware
}
