# Heliostat thesis project

Source of truth for this project. If it conflicts with `HANDOFF.md`, this file wins.

## Maintaining this file

- Update it in the same turn as any change or decision (hardware, pins, algorithm, firmware structure, calibration values, test results).
- Edit the relevant section so it states what is true now, and add a dated line to the decision log.
- Keep confirmed facts, assumptions and proposals distinct. Move an item out of "Open questions" only when the user answers it or a hardware test settles it.

## Repository

- GitHub: https://github.com/ISHRAQ6251/CSP-505 (branch `main`). It was readable without signing in when first pushed, so assume it is **public**: never commit real secrets. The first-boot defaults in this file are public too, so change them over serial on deployed units.
- Commit and push only when the user asks. Keep CLAUDE.md updated in the same commit as the change it describes.

## Goal

Build one small-scale heliostat: a motorised mirror that follows the sun and keeps its reflection on a fixed central receiver. The receiver is a salt container; the heated salt is used to generate energy, as in a concentrated solar power (CSP) tower plant.

The single unit must be replicable to hundreds or thousands of units aimed at the same receiver. So keep everything that differs between units (position relative to the receiver, axis offsets, direction inverts) in configuration, not scattered through the code.

## How it works

- Two stepper motors: one for elevation, one for azimuth (360-degree rotation).
- The sun's position is calculated, not sensed: GPS module for location, RTC module for time.
- **The mirror does not point at the sun.** Its normal must bisect the directions to the sun and to the receiver. With unit vectors from the mirror, `s` to the sun and `t` to the receiver: `n = (s + t) / |s + t|`. The axis angles come from `n`.
- Therefore the firmware also needs the receiver's direction from the mirror (azimuth and elevation, or relative position). GPS accuracy (metres) is too coarse to derive this at small scale, so it must be measured or calibrated.

## Sun position: SolTrack library

Decided by the user 2026-12-25: the sun's position is computed with **SolTrack** (Marc van der Sluys, https://github.com/MarcvdSluys/SolTrack-Arduino), fed by GPS location and RTC time.

API facts, from `SolTrack.h` in that repo:

- `void SolTrack(struct STTime time, struct STLocation location, struct STPosition *position, int useDegrees, int useNorthEqualsZero, int computeRefrEquatorial, int computeDistance);`
- `STTime {int year, month, day, hour, minute; double second;}`: time must be **UT**, not local time.
- `STLocation {double longitude, latitude, sinLat, cosLat, pressure, temperature;}`: the caller fills in `sinLat` and `cosLat`. Pressure and temperature feed the refraction correction.
- `STPosition`: the useful outputs are `azimuthRefract` and `altitudeRefract`, the apparent sun direction corrected for atmospheric refraction.
- Stated accuracy is about 0.003 deg, even in single precision on an Arduino Uno. On the ESP32-S3, `double` runs in software but is fast enough at our update rate.
- The header does not document units or sign conventions. My understanding is radians unless `useDegrees`, east longitude positive, pressure in kPa and temperature in K. **Verify all of these against the library's example sketch before relying on them.**
- Not confirmed to be in the Arduino Library Manager; it may need a ZIP install from GitHub. Licence: the README says LGPL v3, the repo says GPL-3.0.

## Libraries

Approved for the firmware (Arduino IDE):

- **SolTrack** (Marc van der Sluys): sun position. It is not a packaged Arduino library, so it is vendored into `firmware/heliostat/` (LGPL v3).
- **TinyGPSPlus** (Mikal Hart): NMEA parsing for the NEO-6M.
- **FastAccelStepper** (gin66): step pulses generated in ESP32 hardware, with acceleration ramps. Approved 2026-12-25. It replaces the hand-written step timing from the test sketch.
- **ESPAsyncWebServer + AsyncTCP**, from the maintained **ESP32Async** forks (not the old me-no-dev versions): web server running outside `loop()`. Approved 2026-12-25. Handlers only queue commands or copy a status snapshot; they never touch the motors directly.
- Built into the ESP32 Arduino core: `Wire` (DS3231 over I2C), `Preferences` (settings in NVS), `WiFi` (access point).
- **RTClib** (Adafruit): DS3231 driver, approved 2026-12-25. Use its `lostPower()` flag to tell when the RTC time can't be trusted.

## Firmware

Arduino sketch in `firmware/heliostat/`; all files in the folder belong to it.

| File | Role |
|---|---|
| `heliostat.ino` | `setup()` / `loop()`, serial line input, the shared lock |
| `config.h` | Pins, mechanics, first-boot defaults, timing constants |
| `app.h` | `AppLock` (mutex shared by `loop()` and the async web task), angle helpers |
| `settings.*` | Settings registry: NVS load/save, `set`/`get`, JSON for the web |
| `motion.*` | `Axis` wrapper on FastAccelStepper (degrees to steps, microstep pins, enable), debounced Hall inputs |
| `homing.*` | Homing state machine (magnet centre = 0; elevation, then azimuth) |
| `timekeeping.*` | TinyGPSPlus, DS3231, selectable time source, RTC update on lock, calendar maths |
| `tracker.*` | Controller states, SolTrack sun position, mirror-normal maths, night parking, manual moves |
| `commands.*` | The one command parser (serial + web), status and config JSON |
| `webui.*` | Wi-Fi access point, async web server, login sessions, API |
| `web_page.h` | Generated, gzipped `web/index.html` (`python tools/build_web.py`) |
| `SolTrack.h/.cpp` | Vendored SolTrack (LGPL v3); only change: `.ino` renamed to `.cpp` plus two includes |

**Concurrency rule:** everything that touches controller state runs while holding `AppLock`. `loop()` holds it for one tick at a time, and web handlers take it per request. Nothing inside the lock blocks or delays. `loop()` ends with `delay(1)`; step pulses come from hardware.

**Build (Arduino IDE):** board **ESP32S3 Dev Module**, USB CDC On Boot **Enabled**, Flash Size **16MB**, PSRAM **OPI PSRAM**, Partition Scheme **16M Flash (3MB APP/9.9MB FATFS)**. The default 1.3 MB app partition is already 82 % full, so use the larger one.

**Build (CLI):** `arduino-cli compile --fqbn "esp32:esp32:esp32s3:CDCOnBoot=cdc,FlashSize=16M,PSRAM=opi,PartitionScheme=app3M_fat9M_16MB" firmware/heliostat`. The CLI ships with the Arduino IDE at `%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe`.

Installed library versions on the user's PC: FastAccelStepper 2.0.2, RTClib 2.1.4, ESP Async WebServer 3.12.1, Async TCP 3.5.0, TinyGPSPlus 1.0.3.

## Pinout

The bench wiring guide is `PINOUT.md` (tables, drawings, current limit, checklist). **Update it together with this section and `config.h` whenever a pin or connection changes.**

Current pin map. Since 2026-12-25 the user allows any pin to change when that benefits the project or simplifies wiring, as long as it respects the ESP32-S3's limits (see the avoid list below). Record every change here and in the decision log, and tell the user so the wiring matches.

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

- Driver RESET and SLEEP are tied together and pulled to 3.3V; they use no GPIO.
- **RTC (DS3231, I2C): SDA = GPIO 21, SCL = GPIO 14.** Chosen 2026-12-25. Call `Wire.begin(21, 14)`, because the Arduino-ESP32 default I2C pins (8 and 9) are the Y driver's STEP and DIR. Power the DS3231 from 3.3V so its I2C pull-ups go to 3.3V.
- **Hall home sensors (DOUT, active low, `INPUT_PULLUP`): azimuth on GPIO 1, elevation on GPIO 2.** Chosen 2026-12-25. AOUT is not used (see Homing).
- Avoid for new hardware: 0, 3, 45, 46 (strapping); 19, 20 (native USB); 26-32 (flash/PSRAM); 33-37 (octal flash/PSRAM boards); 43, 44 (UART0).
- Still unassigned and outside that list: 38-42, 47 (48 drives this board's RGB LED). 39-42 double as JTAG.

## Hardware

From the testing phase unless noted.

- Controller board (photo checked 2026-12-25): Sixspan **S3-N16R8** module on a dev board with an AMS1117 3.3V regulator, RST and BOOT buttons, an RGB LED and **two USB-C ports**. One port is native USB (GPIO 19/20); the other goes through a CH343 USB-UART bridge to UART0 (GPIO 43/44, labelled TX/RX).
  - Left header: 3V3, 3V3, RST, 4, 5, 6, 7, 15, 16, 17, 18, 8, 3, 46, 9, 10, 11, 12, 13, 14, 5Vin, GND.
  - Right header: GND, TX, RX, 1, 2, 42, 41, 40, 39, 38, 37, 36, 35, 0, 45, 48, 47, 21, 20, 19, GND, GND.
  - Every firmware pin is broken out and safe on this module. The firmware avoids 35-37 (octal PSRAM, although they are on the header), 0/3/45/46 (strapping), 19/20 (USB), 43/44 (UART0) and 48 (RGB LED).
  - The serial console reads and writes on **both** USB-C ports (`Con` in `app.h`), so either cable position works with USB CDC On Boot enabled.
- Controller: generic ESP32-S3-WROOM-1 **N16R8** clone (16 MB flash, 8 MB octal PSRAM), Arduino IDE. USB serial works at 115200. Octal PSRAM takes GPIO 35-37, which are already on the avoid list. The onboard RGB LED is usually on GPIO 48, sometimes 38; check before using either.
- Motors: 17HS8401 NEMA 17, 1.8 deg/step. Second motor assumed to be the same model.
- Drivers: two A4988 clones, VDD at 3.3V (not 5V), 12V VMOT recommended, all grounds common.
- Current limit: `Vref = 0.8 x current` with 0.1 ohm sense resistors (check the marking on the clone). About 1.0 V gives 1.25 A; heatsink above roughly 1 A.
- Gearing: 20T motor pulley to 80T pulley (4:1) on both axes. Confirmed for the final mechanism 2026-12-25.
- GPS: NEO-6M. RTC: DS3231 (I2C, temperature-compensated).
- Home sensors: one Hall-effect module per axis. RoboticsBD "Hall Effect Sensor Switch Magnetic Detector Module" (ref RBD-0822): 3144 Hall switch plus LM393 comparator, with a trimmer pot for the threshold and an LED. Pins VCC, GND, AOUT, DOUT. Supply 2.3-5.3V. The retailer says DOUT goes LOW when the field trips it (active low) and only a **south pole** at the sensor's branded face triggers it. Its output stage (open-collector or push-pull) is not stated.
  - Power the modules from **3.3V**, not 5V, so DOUT never exceeds the ESP32's 3.3V input limit. Also enable `INPUT_PULLUP` on the pins.
  - Unverified risk: many 3144 chips are specified for 4.5 V and up, although the shop lists the module for 2.3-5.3 V. If a sensor does not react at 3.3V, power it from 5V with a level shifter on DOUT.
  - The 3144 is a switch with hysteresis, not a linear sensor, so AOUT carries no useful field-strength gradient. Use DOUT only.
  - **Magnet placement:** on the output (80T) side of the gearing, so home is a mirror angle rather than one of four motor positions per output turn. Face the south pole at the sensor.

## Motion numbers

Valid for 1/16 microstepping and 4:1 gearing:

- 3200 microsteps per motor turn, 12800 per output turn, so **0.028 deg per microstep** at the output.
- Microstep pins MS1/MS2/MS3: 1 = LLL, 2 = HLL, 4 = LHL, 8 = HHL, 16 = HHH.
- Rotating the mirror by an angle in the plane of reflection moves the beam by twice that angle.
- Tracking is slow: the sun moves about 15 deg/hour, the mirror normal about half that, so roughly one microstep every 13 s. Precision, backlash and holding matter more than speed.

## Axes and travel limits

- **Azimuth** (the user also calls it the z-axis): wires pass through it, so its **total travel span is 360 deg** (confirmed by the user 2026-12-25). The firmware tracks azimuth position relative to home and refuses any move outside the window, including homing and manual jog moves. The range runs **clockwise from home** seen from above (confirmed 2026-12-25).
  - **Window layout: home at one end** (confirmed by the user 2026-12-25). The window runs from 0 (home) to 360 deg in one direction, and the axis never goes below 0. Wherever the axis is at power-up, searching toward negative reaches the magnet within 360 deg without leaving the window, so homing never has to guess a direction. That resolves the power-up ambiguity.
  - **Home faces true north** (bearing 0 deg). Every unit is installed that way (user decision 2026-12-25), so the azimuth position equals the compass bearing: position p deg clockwise from home = bearing p. Keep a small trim constant (default 0) in config, to correct installation error later if needed. Use true north, not magnetic north. Check the local magnetic declination if aligning with a compass.
  - Usable tracking range is slightly less than 360 deg, from `+m` to `360 - m`. The margin `m` covers the half magnet width plus the homing overshoot, so centring never pushes the cable past its limit.
  - Consequence: the window ends at north, so the mirror normal can never point near due north. Place each unit so its normal never needs a bearing near 0 deg. In the northern hemisphere that means putting the receiver south of the heliostats, as in a north-field tower plant. The firmware must refuse targets inside the margin and report them.
- **Elevation:** no wires cross it, so it may rotate freely with no travel limit. Home (magnet centre) = mirror upright, its normal horizontal, at 0 deg altitude, pointing along the azimuth bearing. Confirmed fully free 2026-12-25.
- **X driver = azimuth, Y driver = elevation** (confirmed 2026-12-25).

## Tracking behaviour

Decided 2026-12-25:

- Location: live GPS only. Tracking starts only with a valid, fresh fix (check `location.age()`). If the fix is lost later, keep tracking with the last coordinates, because the unit doesn't move.
- **Time source is a selectable module** (user decision 2026-12-25). Modes:
  - `gps`: GPS UTC only. The ESP32 clock carries time between fixes.
  - `rtc`: DS3231 only.
  - `both`: GPS when it has valid time, the RTC otherwise.
  - Keep the RTC in UTC. Detect at boot whether the DS3231 answers on I2C. If it is missing, fall back to GPS and report it.
  - Default mode **`both`**. A mode chosen over serial is **saved in flash** (NVS) and survives reboot.
  - **RTC update from GPS:** automatic **on every lock**, meaning each time GPS goes from no valid fix/time to valid. Also available as a manual serial command. Wait for the GPS leap-second correction (about 12.5 min after a cold start; until then GPS time can be 18 s off) or accept a small error. Hardware stays as is: DS3231 on SDA 21 / SCL 14.
  - Location still comes from live GPS in every mode (see above).
- Refraction: SolTrack gets fixed standard values, 101 kPa and about 25 C (298 K). No sensor.
- Re-aim every **10 s**: compute the sun position, then the mirror normal, then move both axes.
- Night: when the sun's altitude is below **5 deg**, go home and disable the drivers. Resume above 5 deg + `track.hyst`. Because the drivers were off overnight, the unit **re-homes before tracking resumes** (implemented 2026-12-25).
- **North no-go handling:** if the required mirror normal falls inside the azimuth no-go zone, the firmware uses the equivalent pose (azimuth + 180, elevation = 180 - altitude, tilting over the top). This is possible because elevation turns freely, so tracking never stalls at the cable limit. Manual `move az` into the zone is still refused.
- Elevation moves always take the equivalent angle nearest the current position, so the free axis never unwinds needlessly.

## Homing

A `home` command homes **elevation first, then azimuth** (decided 2026-12-25), so the mirror is upright while azimuth turns. Each axis has a Hall switch and a magnet at its home position.

Per-axis sequence, as specified by the user 2026-12-25 (not yet built). **Home is the centre of the magnet on both axes.**

1. **Seek:** move toward the magnet until DOUT goes LOW. Record that step position as `e1`, the entry edge.
2. **Cross:** keep moving in the same direction until DOUT goes HIGH again. Record that as `e2`, the exit edge.
3. **Centre:** home = `(e1 + e2) / 2`. Move back to it and set position = 0.
4. **Sanity check:** the width `|e2 - e1|` should be close to the expected magnet width. If not, report a fault, for example a missing or weak magnet or a north pole facing the sensor.

- Run the crossing (step 2) at a low, constant speed so the edges are repeatable. A fast seek can be followed by a back-off and a slow re-approach before step 1.
- Because the crossing always runs in the same direction, switch hysteresis shifts the measured centre by the same small amount every time. Calibration absorbs it, because home's absolute angle is measured once anyway.

Rules:

- Read DOUT with debouncing, for example several consistent samples. Do not use a blocking delay.
- Every search phase has a step budget. If the magnet is not found within it, stop and report an error rather than spinning.
- Azimuth homing must obey its travel limit. With home at the window's end, the seek always runs toward negative. The sequence above adapts to this: the excursions past the magnet's far side stay within the margin `m`.
- Special case: the magnet already triggers at power-up. The axis is then at home or at the window's far end (the same bearing). Treat it as home, because the excursion either way is at most the margin.

## Command interface (serial)

Designed 2026-12-25 and not yet implemented. USB serial at 115200, one command per line, newline-terminated. Case-insensitive, except credential values. Values containing spaces go in double quotes.

- Every command answers with exactly one result line, `OK <message>` or `ERR <reason>`. Info lines may come before it.
- Grammar is `<noun> <verb> [args]`, using the same words as the web UI.
- **One shared parser:** the web page sends the same command strings to `/api/cmd`, so serial and web behave the same. Commands marked *serial only* are rejected from the web.
- `stop`, `!` and `release` are accepted at any moment, including mid-homing and mid-move. Other commands are rejected while homing, with `ERR busy homing`.
- Angles are mirror-frame degrees. Azimuth is a compass bearing (0 = north = home, clockwise); elevation 0 = upright, 90 = facing straight up.

| Command | Action |
|---|---|
| `stop`, `!` | Halt both axes at once and cancel tracking, homing and moves. Drivers stay on, holding position. |
| `release` | Stop, then disable both drivers so the axes turn freely by hand. Position becomes unknown, so the axes must be homed again. |
| `engage` | Re-enable the drivers (still unhomed). |
| `home` / `home az` / `home el` | Home both axes (elevation, then azimuth) or one axis, finding the centre of the magnet. |
| `track start` | Start sun tracking. Homes first if not homed. Needs valid time and location. |
| `track stop` | Stop tracking and hold position. |
| `move az <deg>` / `move el <deg>` | Manual absolute mirror move. Stops tracking (manual override). Azimuth is refused outside `[margin, 360 - margin]`. |
| `jog az <±deg>` / `jog el <±deg>` | Relative manual move, same rules. |
| `target az <deg>` / `target el <deg>` / `target` | Set or show the receiver's direction from this mirror. Saved in flash. |
| `sun` | Sun azimuth and altitude, plus the mirror normal it implies right now. |
| `gps` / `gps raw on\|off` | Fix, satellites, HDOP, latitude and longitude, fix age / raw NMEA echo. |
| `time` | GPS time, RTC time, active source and mode. |
| `time source gps\|rtc\|both` | Choose the time source (saved). |
| `rtc sync` | Copy GPS UTC into the RTC now. Needs a valid GPS date and time. |
| `rtc set YYYY-MM-DD HH:MM:SS` | Set the RTC manually, in UTC. |
| `rtc auto on\|off` | Auto-set the RTC on every GPS lock (default on). Alias of `set rtc.auto`. |
| `set <key> <value>` / `get <key>` / `config` | Change, read or list any setting. Saved to flash immediately. Same keys as the web settings panel. |
| `wifi ssid "<name>"`, `wifi pass "<pw>"`, `wifi` | Set the hotspot's name and password (WPA2, 8 or more characters), or show the hotspot's status and connected clients. *Serial only.* Applies after a restart of the access point. |
| `web user "<name>"`, `web pass "<pw>"` | Change the web login. *Serial only.* Signs out existing web sessions. |
| `status`, `help [topic]` | Overall status / command list. |
| `reboot`, `factory reset` | Restart / erase all settings (`factory reset` must be sent twice). *factory reset is serial only.* |

Setting keys (defaults in brackets):

- Unit: `unit.id` [01].
- Tracking: `track.interval` [10 s], `track.minalt` [5°], `track.hyst` [1°], `track.auto` [1, start tracking after boot].
- Time: `time.source` [both], `rtc.auto` [1], `tz` [0, display-only UTC offset in hours].
- Motion: `az.speed`, `el.speed` [motor rpm]; `az.accel`, `el.accel`; `az.ms`, `el.ms` [16]; `az.invert`, `el.invert` [0]; `az.trim` [0°, ±30]; `az.margin` [3°, north no-go margin].
- Homing: `home.seek` [15], `home.cross` [2] (motor rpm); `home.limit` [365°, search budget]; `home.width` [0 = no check; set it to the measured width after the first homing]; `home.tol` [40%]; `home.boot` [1, home after boot].
- Receiver: `tgt.az` [180], `tgt.el` [10] (also set by `target`).

## Web interface

Designed 2026-12-25. Mockup at `web/index.html`: open it as a file and it runs on simulated data. Served from the ESP32 it talks to the real API. It is the actual page to embed, not a throwaway.

**Hosting and auth**

- **Wi-Fi: the ESP's own access point only** (decided 2026-12-25). There is no station mode: the phone joins the heliostat's hotspot (WPA2) and opens `http://192.168.4.1`. Give each replicated unit its own SSID, for example `HELIOSTAT-01`. Optionally answer captive-portal and DNS probes so the page opens straight away. With no internet, nothing may load from outside.
- Served by the ESP32-S3 itself and opened from a phone browser. All assets are inline in one HTML file, with no CDN or web fonts, because the phone may have no internet when joined to the ESP's access point.
- Login page, then a session cookie with a random token (HttpOnly; expires on reboot or after idle time). Every `/api/*` call except login checks it and answers 401 otherwise, and the page then shows the login.
- Username and password are stored in NVS and changeable only over serial (`web user`, `web pass`).
- **First-boot defaults** (user decision 2026-12-25), used until changed over serial and restored by `factory reset`:
  - Web login: username `CSP`, password `csp505`.
  - Hotspot: SSID `CSP-505`, WPA2 password `csp50555`.
- **Unit ID:** `set unit.id <id>` (default `01`), saved in NVS. One firmware image goes on every unit; the ID appears in the page header, serial status and logs.
- Several units nearby would all broadcast `CSP-505`. Give each a distinct SSID with `wifi ssid` (for example `CSP-505-02`), or decide later to append the unit ID automatically. Plain HTTP means the password crosses Wi-Fi unencrypted; HTTPS is too heavy for this use and is a known limitation.

**API** (keep it this small)

| Endpoint | Purpose |
|---|---|
| `POST /api/login` (form `u`, `p`) | Check credentials and set the session cookie. |
| `GET /api/status` | Compact JSON polled every 1 s, and only while the page is visible: `t` (UTC unix time), `tz`, `gps{fix,sat,age}`, `lat`, `lon` (last known, or null), `ts` (mode), `ta` (active source), `st` (state), `msg`, `homed`, `en`, `sun[az,alt]`, `mir[az,el]`, `tgt[az,el]`, `mv` (1 while either motor is moving; the page then polls every 250 ms). |
| `POST /api/cmd` (form field `c` = one command) | Runs through the shared parser. Returns `{ok,msg}`; `msg` includes the info lines. |
| `GET /api/config` | All setting keys plus read-only info (lat, lon, sat, hdop, age, ssid, ip, clients, fw, up, heap). |

States (`st`): `IDLE`, `HOMING`, `TRACKING`, `NIGHT`, `MANUAL`, `STOPPED`, `RELEASED`, `ERROR`.

**Main page** (top to bottom; redesigned 2026-12-27)

1. Header: "Heliostat", unit ID, settings button (solid square-toothed gear).
2. Masthead: local time in 12-hour `h:MM:SS AM/PM` (ticks between polls, offset by `tz`) and date; GPS lock (Locked or No fix, satellites, fix age) and **latitude and longitude**, left-aligned under the satellite count (marked "last" when the fix is lost). The GPS cell turns orange with no fix.
3. **State and sky:** big state word plus a short message (orange band for manual, stopped, released or error) above a live panorama. Horizontal = bearing N-E-S-W-N, vertical = height above the horizon. It shows the sun, today's sun arc (approximate, computed in the page from latitude and date, for drawing only), the receiver on its tower, and the mirror normal (diamond, once homed). The dotted line is the great circle from sun to receiver; on aim, the mirror sits halfway. The sky goes black when the sun is down.
4. **Live position:** the mirror's azimuth and elevation in large numerals, with the compass name, upright/tilted, and moving (orange) / holding / motors off / not homed. Polled every 1 s, every 250 ms while a motor moves.
5. Mode switch: **Receiver** or **Mirror, manual**.
   - Receiver mode: the dial sets the receiver bearing (`target az`) and the slider its elevation (`target el`).
   - Mirror mode: the same controls move the mirror directly (`move az|el`). An orange stripe warns that this stops tracking, and the north no-go zone is hatched on the dial. Dial, buttons and arrow keys stop at the no-go margin and **never wrap through north** (a wrap would swing the mirror almost a full turn).
6. Dial: 360 one-degree ticks, labels every 30°, N/E/S/W, orange round handle outside the scale = set point, black triangle = mirror's actual azimuth, centre readout with a 16-point compass name. Also −10/−1/+1/+10 buttons, a number box and arrow keys.
7. Elevation slider (custom, not a native range input): −10..90° in receiver mode, −90..90° in mirror mode, degree scale, same buttons and number box.
8. **Home mirror** (big black button) and Start/Stop tracking.
9. Details list: sun, receiver, time source, homed, motors. Then the last few command replies. Every reply also appears briefly in a strip above the bottom bar (yellow, or orange for a refusal).
10. Fixed bottom bar, always visible: **Release** (asks to confirm) and **STOP**. The STOP colour follows the state: **orange** = can move (tracking, homing, manual, night, error) or a motor is moving; **black** = stopped or idle (reads "STOPPED" after a stop, even with the motors off; it turns black the moment STOP is tapped); **pale** = motors off while not stopped (released, or parked at night). A sub-label names the state or "motors off".

**Accidental-touch protection** (user request 2026-12-27; `grab()` in `web/index.html`). Keep these rules when changing the controls:

- The dial and slider move only by their orange handle, and only after a finger rests on it for 220 ms (a buzz and a larger handle confirm the grab). A mouse grabs at once.
- Moving more than 9 px before that, a second finger, or a touch within 200 ms of page scrolling cancels the grab. Tapping elsewhere only shows a hint.
- `touch-action: pan-y` lets the page scroll normally over both controls. Once a handle is held, `touchmove` is cancelled so the page stays still.
- If the browser or phone interrupts a drag (`pointercancel`, app switch), the old value comes back and **nothing is sent**. Values are sent on release only, and only if changed.
- STOP drops a held handle, so letting go cannot start a new move.
- Empty number boxes are ignored, never sent as 0.

**Haptics** (added 2026-12-25): every button and control taps; the dial and the elevation slider tick on **every 1° detent** (rate-limited to about 35/s). Patterns (lengthened 2026-12-25 because 6-12 ms pulses were not felt on the user's phone): tick 18 ms, tap 30 ms, release of a dial or slider 45 ms, Home/Track/Release 60 ms, STOP 90-50-90 ms, a command error 40-60-40-60-40 ms. Settings → System → "Test haptics" fires a pulse and says whether the browser supports vibration. Android uses the Vibration API. iPhones have no Vibration API, so the page toggles a hidden `<input switch>`, which gives the system tap on iOS 18 (one tap per event, no patterns). The settings panel has "Haptic feedback (this phone)", stored in the phone's localStorage.

**Settings panel** (gear; full-screen overlay; seven groups): Tracking, Time (source, RTC auto, UTC offset, set RTC from GPS / from the phone's clock / manually as 24-hour UTC text `YYYY-MM-DD HH:MM:SS`), Motion, Homing, Location (read-only), Network (read-only, with a note that credentials change over serial only), System (firmware, uptime, free memory, reboot). New settings are added there as the user asks, and each one is a row in the `SCH` array plus a key in the firmware.

**Design language: editorial brutalism** (refined 2026-12-27). Paper `#f1efe8`, darker paper `#e3dfd3`, ink `#111`, signal orange `#ff4a0d` for STOP, handles, set points, alarms, manual override and switches that are on, and sun yellow `#ffc400` only for the sun and reply messages. Text on orange is ink, for contrast. 3px black rules separate main sections and frame controls; 1px grey rules divide items inside them. No rounded corners except the dial, sun and GPS dot; no shadows; no gradients except the warning hatch. Fonts: system serif for titles, state (italic) and big numerals; system sans in sentence case for labels and buttons; system monospace for the clock, coordinates, number entry and log. Confirmations use the page's own `<dialog>`, not browser pop-ups. Light theme only, for readability in sunlight. Mobile first, max width 560px, no sideways scroll down to 340px. The login page has a drawing of sun, mirror and receiver.

**Lightweight rules**

- One file. Embedded build: about 42 KB of HTML, **about 15 KB gzipped**, served from flash with `Content-Encoding: gzip` and `Cache-Control: no-cache`.
- **After any change to `web/index.html`, run `python tools/build_web.py`.** It strips the `MOCK-BEGIN`..`MOCK-END` block, forces `MOCK=false` and regenerates `firmware/heliostat/web_page.h`. Never edit `web_page.h` by hand.
- Polling stops when the tab is hidden. There is no websocket and no continuous streaming of dial moves.
- The web server must never delay step pulses. Approved 2026-12-25: generate steps in hardware with **FastAccelStepper** (ESP32 MCPWM/RMT, which also gives acceleration ramps), and run an async web server (**ESPAsyncWebServer**, ESP32Async fork) whose handlers only queue commands or copy a status snapshot.

## Status

As of 2026-12-25: **firmware v0.1.0 written and compiling** (`arduino-cli`, ESP32 core 3.3.12): 1.08 MB of code (34 % of the 3 MB app partition) and 50 KB of RAM, with no compiler errors or warnings. **Not yet tested on hardware.** The web page (`web/index.html`) runs on simulated data when opened as a file, and on the real API when served by the ESP. The test sketch is mentioned in `HANDOFF.md` but was never saved here, and was not confirmed as compiled or tested on hardware.

Lessons from the test phase to carry into new firmware:

- Keep `loop()` non-blocking so stepping, GPS and serial run together.
- `gps.location.isValid()` (TinyGPSPlus) stays true after the signal is lost; also check `gps.location.age()`.
- Add acceleration ramps; the test sketch started at full speed.
- Position is open-loop and lost at power-off. Hall-effect homing (see Homing) is the reference method for the real heliostat.
- USB serial was reported not working and the outcome is unknown. Suggested fix: USB CDC On Boot = Enabled, 115200 baud, line ending Newline.

## Open questions

Resolved questions are recorded in the decision log and in the sections above.

1. Elevation: which motor direction tilts the mirror's normal upward? Can be settled on the bench; the firmware has a per-axis direction-invert setting.
2. Magnet width on each axis, as an arc in degrees or in steps, for the homing sanity check. Can be measured by the first homing run.
3. Receiver direction for each unit (bearing and elevation from the mirror, or distance and height): to be measured and entered over serial.
4. (Resolved 2026-12-25: Wi-Fi is the ESP's own access point only.)
5. (Resolved 2026-12-25: FastAccelStepper and ESPAsyncWebServer approved.)
6. (Resolved 2026-12-25: first-boot defaults are set; see Web interface.)

## Decision log

- 2026-12-25: Moved from testing to the actual project. `CLAUDE.md` is the source of truth; `HANDOFF.md` is kept for reference only, mainly as the origin of the pinout.
- 2026-12-25: Sun position comes from GPS location and RTC time. Two steppers drive azimuth and elevation.
- 2026-12-25: Sun position will be computed with the SolTrack library. Code writing waits until the open questions are answered.
- 2026-12-25: Each axis gets a Hall-effect home sensor (RoboticsBD RBD-0822, 3144 + LM393, DOUT active low, triggered by a south pole). A `home` command runs a multi-edge centring sequence.
- 2026-12-25: Azimuth must never rotate more than 360 deg in one direction because of its wiring. Elevation is unlimited.
- 2026-12-25: User confirmed the azimuth limit means a 360 deg total span, not ±360 deg from home.
- 2026-12-25: User confirmed azimuth home sits at one end of the window (0 to 360 deg). Homing always seeks toward 0, so it never has to guess a direction at power-up.
- 2026-12-25: Pins may now be changed by Claude when that helps, within ESP32-S3 limits. DS3231 on SDA 21 / SCL 14.
- 2026-12-25: Homing simplified to the user's single pass: record the entry and exit edges of the magnet, and home = midpoint. Home is the magnet centre on both axes.
- 2026-12-25: Azimuth range runs clockwise from home, seen from above. Elevation home = mirror upright, normal horizontal (0 deg altitude).
- 2026-12-25: Units are installed with azimuth home facing true north. Receiver direction is set per unit over serial and stored in flash. Elevation is fully free.
- 2026-12-25: Location from live GPS only. Re-aim every 10 s. Below 5 deg sun altitude, go home and disable the drivers.
- 2026-12-25: RTC kept as an optional module. Time source selectable (gps / rtc / both), with manual and automatic RTC update from GPS time. Refraction uses fixed standard values. Homing order: elevation, then azimuth. SolTrack is installed.
- 2026-12-25: Default time source `both`, saved in NVS. RTC updated from GPS automatically on every lock, plus a manual command. Board: N16R8 clone. USB serial works.
- 2026-12-25: RTC is a DS3231. Hall DOUT pins: azimuth GPIO 1, elevation GPIO 2. X driver = azimuth, Y driver = elevation. 4:1 gearing on both axes.
- 2026-12-25: Serial command set designed (noun-verb grammar, one OK/ERR line per command, shared parser for serial and web). `stop` holds position; `release` frees the axes and requires re-homing.
- 2026-12-25: Web UI designed and mocked up in `web/index.html`: login, receiver/mirror dial and slider, home, track, a stop/release bar, and a settings panel. Editorial brutalism styling; one gzipped file of about 10 KB.
- 2026-12-25: Wi-Fi is the ESP's own WPA2 access point only, with no station mode. The phone connects to the hotspot and opens 192.168.4.1.
- 2026-12-25: Libraries approved: FastAccelStepper for step generation, ESPAsyncWebServer + AsyncTCP (ESP32Async forks) for the web server.
- 2026-12-25: First-boot defaults: web login CSP / csp505, hotspot CSP-505 / csp50555. RTClib approved for the DS3231. Unit ID set over serial (`unit.id`, default 01).
- 2026-12-25: Git initialised and pushed to https://github.com/ISHRAQ6251/CSP-505 (main).
- 2026-12-25: Firmware v0.1.0 written; compiles for ESP32-S3. Additions decided while implementing: equivalent-pose flip instead of stalling at the north no-go zone; re-home every morning after night parking; `home.width` defaults to 0 (check off until measured); `tz` defaults to 0; web commands sent as form field `c`.
- 2026-12-25: Board photo checked: all firmware pins are broken out on the S3-N16R8 dev board and none is reserved. Serial console now mirrored on both USB-C ports (native USB and CH343 bridge).
- 2026-12-25: Web UI: haptics on all controls with per-degree detents, elevation step buttons and number box, dial touch limited to the circle, gear icon, state-coloured STOP button, latitude/longitude in the GPS panel (`lat`/`lon` added to /api/status).
- 2026-12-25: User reported no haptics and a STOP colour that did not hold on the real unit. Pulses lengthened, a Test haptics button added, STOP latches black on tap and whenever the state is STOPPED or IDLE.
- 2026-12-25: Web UI: live azimuth/elevation section, `mv` motion flag in /api/status (STOP turns orange while a motor moves), manual RTC entry changed to a 24-hour text field. The clock was already 24-hour.
- 2026-12-25: Main clock switched to 12-hour with AM/PM at the user's request. The manual RTC entry stays 24-hour UTC.
- 2026-12-26: Project short form corrected from CPS to CSP everywhere, including first-boot defaults: web login CSP / csp505, hotspot CSP-505 / csp50555. GitHub repo and local folder renamed to CSP-505. Units already flashed keep their old credentials in NVS until `factory reset` (or `web user` / `web pass` / `wifi ssid` / `wifi pass`).
- 2026-12-27: User reported the dial and slider still moved while scrolling. Cause: any swipe over them counted, and a gesture taken over by scrolling was still sent. Both now need a press-and-hold on the handle and cancel safely (see Accidental-touch protection). Checked with real touch input in headless Chrome, not yet on the user's phone. Manual mode no longer wraps through north.
- 2026-12-27: Web page restyled: live sky panorama, larger type, sentence-case labels, reply strip, own dialogs, illustrated login.
- 2026-12-28: Added `PINOUT.md`, the wiring guide for one unit. Pins unchanged.
