// Fixed hardware configuration. Pins and constants live here only.
// See CLAUDE.md (Pinout, Hardware) before changing anything.
#pragma once
#include <Arduino.h>

#define FW_VERSION "0.1.0"

// Axis index used everywhere: X driver = azimuth, Y driver = elevation.
enum AxisId : uint8_t { AZ = 0, EL = 1 };

// Stepper drivers (A4988). EN is LOW = enabled.
constexpr uint8_t AZ_STEP = 4, AZ_DIR = 5, AZ_EN = 6, AZ_MS1 = 7, AZ_MS2 = 15, AZ_MS3 = 16;
constexpr uint8_t EL_STEP = 8, EL_DIR = 9, EL_EN = 10, EL_MS1 = 11, EL_MS2 = 12, EL_MS3 = 13;

// NEO-6M GPS on UART1.
constexpr uint8_t GPS_RX_PIN = 18;  // ESP32 RX  <- GPS TX
constexpr uint8_t GPS_TX_PIN = 17;  // ESP32 TX  -> GPS RX
constexpr uint32_t GPS_BAUD = 9600;

// Hall home sensors (DOUT, active LOW, powered from 3.3 V).
constexpr uint8_t HALL_PIN[2] = {1, 2};  // [AZ, EL]

// DS3231 RTC on I2C (default pins 8/9 are taken by the elevation driver).
constexpr uint8_t I2C_SDA = 21, I2C_SCL = 14;

// Mechanics: 1.8 deg motors, 20T -> 80T pulleys on both axes.
constexpr float FULL_STEPS_PER_REV = 200.0f;
constexpr float GEAR_RATIO = 4.0f;

// Fixed atmosphere for SolTrack's refraction correction.
constexpr double ATM_PRESSURE_KPA = 101.0;
constexpr double ATM_TEMP_K = 298.0;

// First-boot defaults (restored by "factory reset"). The repository is public:
// change these over serial on any deployed unit.
#define DEF_WEB_USER "CSP"
#define DEF_WEB_PASS "csp505"
#define DEF_AP_SSID "CSP-505"
#define DEF_AP_PASS "csp50555"
#define DEF_UNIT_ID "01"

// Timing.
constexpr uint32_t GPS_FRESH_MS = 3000;          // a fix older than this is "lost"
constexpr uint32_t GPS_TIME_PREFER_MS = 600000;  // "both": prefer GPS clock this long after the last GPS time
constexpr uint32_t RTC_REREAD_MS = 60000;        // re-read the DS3231 this often
constexpr uint32_t SUN_UPDATE_MS = 1000;         // recompute the sun for the status display
constexpr uint32_t HALL_DEBOUNCE_MS = 2;         // sensor must be stable this long
constexpr uint32_t WEB_SESSION_IDLE_MS = 30UL * 60UL * 1000UL;
