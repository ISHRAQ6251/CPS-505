# Pinout and wiring

How to wire one CSP-505 heliostat. The pins match the firmware ([`config.h`](firmware/heliostat/config.h)); if you change one, change it in both places.

**Contents:** [Overview](#overview) · [All pins](#all-pins) · [Board map](#board-map) · [Power](#power) · [Motor drivers](#motor-drivers) · [GPS](#gps) · [Clock (RTC)](#clock-rtc) · [Home sensors](#home-sensors) · [Check before power-on](#check-before-power-on) · [Problems](#problems)

> [!CAUTION]
> - **Never connect 12 V to the ESP32 board.** It goes only to VMOT on the motor drivers.
> - **Never plug or unplug a motor while its driver is powered.** This can destroy the driver.
> - **No signal above 3.3 V may reach an ESP32 pin.**

## Overview

```text
 12 V supply ──────┬──────────────────┐
                   │ VMOT             │ VMOT
            ┌──────┴──────┐    ┌──────┴──────┐
            │ A4988  (X)  │    │ A4988  (Y)  │
            │ AZIMUTH     ├─┐  │ ELEVATION   ├─┐
            └──────┬──────┘ │  └──────┬──────┘ │
                   │      motor       │      motor
                   │ 6 wires          │ 6 wires
            ┌──────┴──────────────────┴──────┐
 USB ───────┤       ESP32-S3  (N16R8)        │
            └──┬─────────┬─────────┬───────┬─┘
               │ 2 wires │ 2 wires │ 1     │ 1
            ┌──┴───┐  ┌──┴───┐  ┌──┴───┐ ┌─┴────┐
            │ GPS  │  │ RTC  │  │ Hall │ │ Hall │
            │NEO-6M│  │DS3231│  │ AZ   │ │ EL   │
            └──────┘  └──────┘  └──────┘ └──────┘

 Also connect: 3.3 V to every module, and all grounds together.
```

| Part | Quantity | Job |
|---|---|---|
| ESP32-S3 N16R8 board | 1 | Controller |
| A4988 driver | 2 | X = azimuth (left/right), Y = elevation (up/down) |
| 17HS8401 stepper motor | 2 | One per axis, through 20T to 80T pulleys |
| NEO-6M | 1 | Location and time |
| DS3231 | 1 | Keeps time without GPS |
| Hall sensor module + magnet | 2 | Finds each axis's home position |
| 100 µF capacitor, 25 V or higher | 2 | One per driver, protects it from voltage spikes |
| 12 V supply | 1 | Motors only |

## All pins

| GPIO | Connects to | Direction |
|---:|---|---|
| 1 | Azimuth Hall sensor **DOUT** | in |
| 2 | Elevation Hall sensor **DOUT** | in |
| 4 | Azimuth driver **STEP** | out |
| 5 | Azimuth driver **DIR** | out |
| 6 | Azimuth driver **EN** | out |
| 7 | Azimuth driver **MS1** | out |
| 8 | Elevation driver **STEP** | out |
| 9 | Elevation driver **DIR** | out |
| 10 | Elevation driver **EN** | out |
| 11 | Elevation driver **MS1** | out |
| 12 | Elevation driver **MS2** | out |
| 13 | Elevation driver **MS3** | out |
| 14 | RTC **SCL** | out |
| 15 | Azimuth driver **MS2** | out |
| 16 | Azimuth driver **MS3** | out |
| 17 | GPS **RX** | out |
| 18 | GPS **TX** | in |
| 21 | RTC **SDA** | in/out |

**Free for later:** 38, 39, 40, 41, 42, 47.

**Do not use:**

| GPIO | Why |
|---|---|
| 0, 3, 45, 46 | Set how the chip starts up |
| 19, 20 | USB port |
| 35, 36, 37 | Used inside the module by its memory, even though they are on the header |
| 43 (TX), 44 (RX) | The other USB port (USB serial chip) |
| 48 | On-board RGB LED |

## Board map

Hold the board so the two **3V3** pins are at the top left. AZ = azimuth, EL = elevation. A line means the pin is wired.

```text
                       ┌─────────────────────┐
        3.3 V rail ────┤ 3V3             GND ├──── GND rail
        3.3 V rail ────┤ 3V3              TX ├     USB serial
                       ┤ RST              RX ├     USB serial
    AZ driver STEP ────┤ 4                 1 ├──── AZ Hall DOUT
     AZ driver DIR ────┤ 5                 2 ├──── EL Hall DOUT
      AZ driver EN ────┤ 6                42 ├     free
     AZ driver MS1 ────┤ 7                41 ├     free
     AZ driver MS2 ────┤ 15               40 ├     free
     AZ driver MS3 ────┤ 16               39 ├     free
            GPS RX ────┤ 17               38 ├     free
            GPS TX ────┤ 18               37 ├     do not use
    EL driver STEP ────┤ 8                36 ├     do not use
        do not use     ┤ 3                35 ├     do not use
        do not use     ┤ 46                0 ├     do not use
     EL driver DIR ────┤ 9                45 ├     do not use
      EL driver EN ────┤ 10               48 ├     RGB LED
     EL driver MS1 ────┤ 11               47 ├     free
     EL driver MS2 ────┤ 12               21 ├──── RTC SDA
     EL driver MS3 ────┤ 13               20 ├     USB
           RTC SCL ────┤ 14               19 ├     USB
5 V in (see Power)     ┤ 5Vin            GND ├──── GND rail
          GND rail ────┤ GND             GND ├──── GND rail
                       └─────────────────────┘
                          USB-C     USB-C
```

The pins are **not in number order**. On the left side, 15 to 18 come between 7 and 8, so read the label on the board before plugging in each wire.

## Power

| Rail | Comes from | Feeds |
|---|---|---|
| **12 V** | 12 V supply | **VMOT** on both drivers, nothing else |
| **3.3 V** | ESP32 **3V3** pins | **VDD, RESET, SLEEP** on both drivers, GPS, RTC, both Hall sensors |
| **GND** | Everything | 12 V supply minus, ESP32 GND, both GND pins on each driver, every module |

- **Powering the ESP32:** use either USB-C port. To run without a computer, use a USB charger, or a regulated 5 V supply on **5Vin**. Don't connect USB and 5Vin at the same time unless you know the board isolates them.
- **All grounds must be joined.** Without a common ground, the motors misbehave even if every signal wire is correct.
- **Capacitor:** put one 100 µF capacitor across VMOT and GND, close to each driver. The striped leg goes to GND.
- **Wires:** use thicker wire for 12 V and the motors than for signals. Keep GPS and Hall sensor wires away from motor wires.

## Motor drivers

Both drivers are wired the same way; only the GPIO numbers differ. The drawings show the usual A4988 layout from above. Clones can differ, so **follow the labels printed on your board**.

### Azimuth (X driver)

```text
              ┌───────────────────┐
              │    AZIMUTH (X)    │
 GPIO 6   ────┤ EN           VMOT ├──── +12 V ────┐ 100 µF
 GPIO 7   ────┤ MS1           GND ├──── 12 V GND ─┘ capacitor
 GPIO 15  ────┤ MS2            2B ├──── motor coil 2
 GPIO 16  ────┤ MS3            2A ├──── motor coil 2
 3.3 V ──┬────┤ RESET          1A ├──── motor coil 1
         └────┤ SLEEP          1B ├──── motor coil 1
 GPIO 4   ────┤ STEP          VDD ├──── 3.3 V
 GPIO 5   ────┤ DIR           GND ├──── GND rail
              └───────────────────┘
```

### Elevation (Y driver)

```text
              ┌───────────────────┐
              │   ELEVATION (Y)   │
 GPIO 10  ────┤ EN           VMOT ├──── +12 V ────┐ 100 µF
 GPIO 11  ────┤ MS1           GND ├──── 12 V GND ─┘ capacitor
 GPIO 12  ────┤ MS2            2B ├──── motor coil 2
 GPIO 13  ────┤ MS3            2A ├──── motor coil 2
 3.3 V ──┬────┤ RESET          1A ├──── motor coil 1
         └────┤ SLEEP          1B ├──── motor coil 1
 GPIO 8   ────┤ STEP          VDD ├──── 3.3 V
 GPIO 9   ────┤ DIR           GND ├──── GND rail
              └───────────────────┘
```

| Driver pin | Azimuth (X) | Elevation (Y) | What it does |
|---|---|---|---|
| STEP | GPIO 4 | GPIO 8 | One pulse = one microstep |
| DIR | GPIO 5 | GPIO 9 | Direction |
| EN | GPIO 6 | GPIO 10 | LOW = motor on, HIGH = motor off |
| MS1 | GPIO 7 | GPIO 11 | Microstep size |
| MS2 | GPIO 15 | GPIO 12 | Microstep size |
| MS3 | GPIO 16 | GPIO 13 | Microstep size |
| RESET + SLEEP | 3.3 V | 3.3 V | Join the two pins, then connect to 3.3 V. **If you skip this, the motor goes stiff but doesn't turn** |
| VDD | 3.3 V | 3.3 V | Logic power. **3.3 V, not 5 V** |
| VMOT | +12 V | +12 V | Motor power |
| GND (both) | GND | GND | One for the motor, one for logic |

### Motor coils

Each motor has four wires, forming two coils. One coil goes to **1A and 1B**, the other to **2A and 2B**.

**Find the pairs with a multimeter, not by wire colour:** two wires of the same coil show a few ohms between them. Wires from different coils show no connection.

If a motor turns the wrong way, swap the two wires of one coil (power off first), or turn on **Invert azimuth / elevation** in Settings.

### Set the current limit first

Do this for each driver **before connecting its motor**:

1. Find the two small sense resistors on the driver. **R100** means 0.1 ohm, which the values below assume.
2. Power the 12 V and 3.3 V. Measure from the driver's trimmer screw to GND.
3. Turn the trimmer slowly until you reach the voltage you want.
4. Switch everything off, then connect the motor.

| Trimmer voltage (Vref) | Motor current | Note |
|---:|---:|---|
| 0.64 V | 0.8 A | Good starting point |
| 0.80 V | 1.0 A | Add a heatsink above this |
| 1.00 V | 1.25 A | Heatsink needed |

Formula: `Vref = 0.8 x current`, for 0.1 ohm resistors. Use the lowest setting that moves the mirror without skipping.

### Optional: keep motors off during start-up

The drivers may switch on for a moment before the firmware starts. To prevent it, add a 10 kΩ resistor from **EN to 3.3 V** on each driver.

## GPS

**TX and RX cross over:** the GPS's TX goes to the ESP32's RX.

```text
                      ┌──────────────┐
                      │  NEO-6M GPS  │
 3.3 V rail       ────┤ VCC          │
 GND rail         ────┤ GND          │
 GPIO 18 (RX)     ────┤ TX           │
 GPIO 17 (TX)     ────┤ RX           │
                      └──────────────┘
```

- Most NEO-6M boards accept 3.3 V to 5 V on VCC. Check the label on yours.
- Place the antenna flat side up with a clear view of the sky. The first fix can take several minutes and may never come indoors.

## Clock (RTC)

```text
                      ┌──────────────┐
                      │  DS3231 RTC  │
 3.3 V rail       ────┤ VCC          │
 GND rail         ────┤ GND          │
 GPIO 21          ────┤ SDA          │
 GPIO 14          ────┤ SCL          │
                      │ SQW          │  not connected
                      │ 32K          │  not connected
                      └──────────────┘
```

- **Use 3.3 V, not 5 V.** The module pulls SDA and SCL up to its own supply, and 5 V would be too high for the ESP32.
- Fit the coin cell so it keeps time when the power is off.
- Don't use GPIO 8 and 9, the ESP32's usual clock pins. Here they drive the elevation motor.

## Home sensors

One module per axis. Only **DOUT** is used; leave **AOUT** empty. The board labels them **D0** and **A0**.

Header order, with the parts facing you and the pins pointing down, left to right: **A0, D0, GND, VCC**.

```text
                      ┌──────────────┐
                      │ AZIMUTH Hall │
 3.3 V rail       ────┤ VCC          │
 GND rail         ────┤ GND          │
 GPIO 1           ────┤ DOUT         │
                      │ AOUT         │  not connected
                      └──────────────┘

                      ┌────────────────┐
                      │ ELEVATION Hall │
 3.3 V rail       ────┤ VCC            │
 GND rail         ────┤ GND            │
 GPIO 2           ────┤ DOUT           │
                      │ AOUT           │  not connected
                      └────────────────┘
```

- **Magnet:** the **south pole** must face the printed side of the sensor. The other pole won't trigger it.
- **Where to mount it:** put the magnet on the large **80T pulley side**, not on the motor. The motor turns four times per mirror turn, so it would give four false homes.
- **Azimuth home:** the glass side of the mirror faces **true north** when the magnet is centred on the sensor. The azimuth motor on the pole is then on the south side.
- **Elevation home:** the mirror is **upright** when the magnet is centred on the sensor.
- **Adjusting:** this module has no trimmer. Move the magnet or the sensor until the switch LED (next to A0) changes only when the magnet is close. The other LED (next to VCC) only shows power.

> [!NOTE]
> The shop lists this module for 2.3 to 5.3 V, but many 3144 sensor chips are specified for 4.5 V and up. If the switch LED doesn't react to the magnet at 3.3 V, power the module from 5 V **and** put a level shifter between DOUT and the ESP32.

## Check before power-on

With everything switched off:

- [ ] 12 V goes only to VMOT, and + and − are the right way round
- [ ] No short between 12 V and GND, or between 3.3 V and GND (multimeter)
- [ ] All grounds are joined
- [ ] Drivers' VDD is on 3.3 V
- [ ] RESET and SLEEP are joined and on 3.3 V
- [ ] A capacitor is fitted on each driver, stripe to GND
- [ ] GPS TX goes to GPIO 18, and GPS RX to GPIO 17
- [ ] Motor coil pairs were checked with a multimeter
- [ ] The current limit is set on both drivers

> [!WARNING]
> **The mirror starts moving by itself.** The firmware homes as soon as it starts. For the first tests, take the mirror off, keep clear of the pulleys, and be ready to switch off the 12 V. Homing needs both Hall sensors and magnets in place.

Then test one part at a time over USB serial (115200 baud, line ending Newline):

| Send | What you should see |
|---|---|
| `stop` | Everything stops |
| `time` | The RTC's time |
| `gps` | Satellites, then a location once outdoors |
| `home el`, then `home az` | Each axis finds its magnet and stops on it |

## Problems

| What happens | Check |
|---|---|
| Motor vibrates but doesn't turn | RESET and SLEEP not joined, coil pairs are mixed up, or the current limit is too low |
| Motor goes stiff but doesn't turn | **First check that RESET and SLEEP are joined and on 3.3 V.** Then run the motor test in **Settings → Motion**. If it says the ESP32 is fine, check the STEP wire, coil pairs and current limit |
| Motor turns the wrong way | Swap the two wires of one coil, or use Invert in Settings |
| Motor doesn't move at all | 12 V, EN wire, RESET and SLEEP on 3.3 V, common ground |
| Driver gets very hot | Lower the current limit, add a heatsink |
| RTC not found | SDA on 21, SCL on 14, 3.3 V, GND |
| No GPS data (`gps raw on` prints nothing) | TX and RX swapped, or no power |
| GPS data but no fix | Take the antenna outdoors and wait |
| Homing never finds the magnet | Magnet pole reversed, magnet too far away, DOUT wire |
