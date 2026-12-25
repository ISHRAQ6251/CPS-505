# Handoff: ESP32-S3 dual stepper + NEO-6M GPS controller

Context carried over from an earlier chat. Read this before changing any code.

## Rule: the pin configuration is fixed

The hardware is wired to this map. Do not change, swap or "optimise" any pin unless the user asks. New peripherals must use free pins.

| Signal | X driver | Y driver |
|---|---|---|
| STEP | GPIO 4 | GPIO 8 |
| DIR | GPIO 5 | GPIO 9 |
| EN (LOW = enabled) | GPIO 6 | GPIO 10 |
| MS1 | GPIO 7 | GPIO 11 |
| MS2 | GPIO 15 | GPIO 12 |
| MS3 | GPIO 16 | GPIO 13 |

| GPS (UART1, 9600 baud) | ESP32-S3 |
|---|---|
| NEO-6M TX | GPIO 18 (ESP32 RX) |
| NEO-6M RX | GPIO 17 (ESP32 TX) |

```cpp
// X axis
const int X_STEP_PIN = 4,  X_DIR_PIN = 5,  X_EN_PIN = 6;
const int X_MS1_PIN  = 7,  X_MS2_PIN = 15, X_MS3_PIN = 16;
// Y axis
const int Y_STEP_PIN = 8,  Y_DIR_PIN = 9,  Y_EN_PIN = 10;
const int Y_MS1_PIN  = 11, Y_MS2_PIN = 12, Y_MS3_PIN = 13;
// GPS
const int GPS_RX_PIN = 18, GPS_TX_PIN = 17;
```

(The current sketch holds the motor pins in an `Axis axes[2]` struct array; the numbers are the same.)

- RESET and SLEEP on each driver are tied together and pulled HIGH (3.3V). They use no GPIO.
- An early single-motor ESP32 sketch used GPIO 17 for SLEEP. That is obsolete: GPIO 17 is now GPS TX.
- Avoid for new hardware: 0, 3, 45, 46 (strapping), 19, 20 (native USB), 26-32 (flash/PSRAM), 33-37 (used on octal flash/PSRAM boards), 43, 44 (UART0).
- The original Arduino Uno pins (3, 4, 5, 8, 9, 10) are obsolete.

## Hardware

- Board: ESP32-S3 dev board, Arduino IDE. Exact board model not stated.
- Motors: 17HS8401 NEMA 17, 1.8 deg/step (200 full steps/rev). The model was given for the first motor; the second is assumed to be the same.
- Drivers: two AliExpress A4988 clones (first called "A4899" in the chat).
- Gearing, both axes: 20T on the motor drives an 80T pulley, so 4 motor turns = 1 pulley turn.
- GPS: NEO-6M.
- Driver VDD: 3.3V, not 5V, so the ESP32's 3.3V logic is read reliably.
- VMOT: 12V supply recommended. All grounds common.
- Coils: one coil to 1A/1B, the other to 2A/2B. Swapping the two wires of one coil reverses direction. Vibration without rotation usually means the coil pairs are mixed up.
- Current limit: with 0.1 ohm (R100) sense resistors, Vref = 0.8 x current. Check the resistor marking on the clone. Motor rating is typically 1.7 A/phase (check the label). About 1.0 V gives 1.25 A; fit a heatsink above roughly 1 A.

## Motion numbers

- Default microstepping 16: 3200 microsteps per motor turn, **12800 per pulley turn**.
- MS1/MS2/MS3: 1 = LLL, 2 = HLL, 4 = LHL, 8 = HHL, 16 = HHH.
- Default speed 20 motor rpm = 5 pulley rpm, so about 12 s per pulley turn.
- Minimum step period 200 us, so at 16 microsteps the ceiling is about 94 motor rpm.

## Current firmware

The latest version is the last full sketch in the old chat (the one where the pattern repeats until stopped). Start from it rather than rewriting.

- Library: TinyGPSPlus by Mikal Hart.
- Non-blocking: `loop()` runs `readSerial()`, `pollGps()`, `tickAxis()` for each axis, `patternTick()`, then the periodic GPS print. Do not add blocking delays to it.
- Each `Axis` holds its pins, microstep, rpm, step period, remaining steps (-1 = run continuously, 0 = idle), direction, invert flag, position and enabled state.
- Pattern states: CW, 1 s pause, CCW, 1 s pause, repeat.

### Serial commands (USB, 115200 baud, line ending Newline)

`x`, `y` or `both` can prefix any axis command.

| Command | Action |
|---|---|
| `x move <deg>` | Relative move in pulley degrees, + = CW, - = CCW |
| `x turns <n>` | Relative move in pulley turns |
| `x goto <deg>` | Absolute pulley angle from zero |
| `x run cw` / `x run ccw` | Rotate continuously |
| `x stop` | Stop that axis only (also cancels the pattern) |
| `x speed <rpm>` | Motor speed |
| `x ms <n>` | Microstep 1, 2, 4, 8, 16 (axis must be stopped) |
| `x zero` | Set current position as 0 |
| `x en` / `x dis` | Enable or disable the driver |
| `x invert` | Flip direction |
| `x status` | Axis status |
| `start [turns] [cycles]` | Start pattern; default 1 turn, repeats until stopped |
| `stop`, `stopall`, `!` | Stop both motors and the pattern |
| `pattern start` / `pattern stop` / `pattern status` | Pattern control |
| `gps` | Lock, satellites, latitude, longitude |
| `gps on [sec]` / `gps off` | Periodic location print (default 2 s) |
| `gps raw on` / `gps raw off` | Raw NMEA for troubleshooting |
| `status`, `help` | Overall status, command list |

## What the user asked for (keep these)

- Both motors move simultaneously, and can also be controlled and stopped individually.
- Pattern: both pulleys turn 1 turn CW, then 1 turn CCW, repeating until stopped, with start and stop commands.
- "Serial provisioning" means a USB serial interface for viewing GPS lock, latitude and longitude, plus motor control. No device name and no saved settings.
- Periodic location printing as an option.
- Fixed GPS baud rate of 9600.
- "Servo motors" was said once; it was taken to mean these steppers, and the user did not object.

## Status and open points

- One upload succeeded ("Hard resetting via RTS pin"), around the time of the Y-axis-only test sketch.
- The user then reported that serial communication was not working. Suggested fixes: Tools > USB CDC On Boot = Enabled, correct USB port, 115200 baud, line ending Newline, reopen the monitor after RESET. **Whether this was solved is unknown. Ask first.**
- The final sketch has not been confirmed as compiled or tested on hardware.

Known limitations of the final sketch:

1. **GPS lock can be stale.** It uses `gps.location.isValid()`, which stays true after the first fix even if the signal is lost. Also check `gps.location.age()` (for example, under 3000 ms).
2. **No acceleration ramp.** Moves start at full speed, so high speeds may stall or lose steps.
3. **Axes are not step-locked.** They start together and match only while speed and microstep settings are equal.
4. **Position is open-loop** and resets to 0 at power-up. There are no limit switches.
