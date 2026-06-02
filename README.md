# Teensy 4.1 — Kinetic Sculpture Motor Controller

A Teensy 4.1-based stepper motor controller for kinetic sculpture installations. The sculpture uses ropes attached to stepper motors to control the position of suspended elements. The controller receives OSC commands over Ethernet and drives up to 20 motors independently.

## Hardware

- **Microcontroller:** Teensy 4.1 (ARM Cortex-M7, 600 MHz)
- **Communication:** Ethernet (static IP `192.168.200.10`, OSC port `8000`, reply port `12000`)
- **OSC control software:** [Chataigne](https://benjamin.music/chataigne/)

### Motor Modes

The codebase supports two motor driver configurations, selected with a single `#define` at the top of the sketch:

| | 4-wire (testing) | STEP/DIR (production) |
|---|---|---|
| **Motors** | 28BYJ-48 + ULN2003 | NEMA 17 + TMC2209 (BTT V1.3) |
| **Max motors** | 10 | 20 |
| **Pins per motor** | 4 (half-step) | 2 (STEP + DIR) |
| **Steps/rotation** | ~2048 | 3200 (1/16 microstepping) |
| **Define** | `USE_4WIRE_DRIVERS` | `USE_STEPDIR_DRIVERS` |

For STEP/DIR mode, the TMC2209 drivers should have MS1 and MS2 jumpered to VIO for 1/16 microstepping.

## Software Dependencies

- **Arduino IDE** 2.3.6+
- **AccelStepper** — install via Library Manager
- **OSC** — built into Teensyduino
- **EEPROM** — built into Teensyduino
- **NativeEthernet** — built into Teensyduino

## Features

- Absolute position control via OSC (no relative moves)
- 1-based motor numbering (Motor 1 = first physical motor)
- Per-motor safety limits with clamping (min/max position, enable/disable)
- EEPROM persistence with debounced writes (protects flash from wear)
- Non-blocking LED blink on OSC message receipt
- Factory reset via OSC command
- Explicit `/system/save` command for immediate persistence

## OSC Command Reference

### System

| Command | Args | Description |
|---|---|---|
| `/system/status` | — | Get system info |
| `/system/motorcount` | `Int32: 1–10/20` | Set active motor count |
| `/system/save` | — | Persist settings to EEPROM now |
| `/system/reset` | — | Factory reset all settings |

### Motor Control

Motor number `N` is 1-based.

| Command | Args | Description |
|---|---|---|
| `/motor/N/position` | `Int32: steps` | Move to absolute position |
| `/motor/N/speed` | `Float: steps/sec` | Set max speed |
| `/motor/N/accel` | `Float: steps/sec²` | Set acceleration |
| `/motor/N/home` | — | Set current position as zero |
| `/motor/N/stop` | — | Stop single motor |
| `/motor/all/stop` | — | Emergency stop all motors |

### Safety Limits

| Command | Args | Description |
|---|---|---|
| `/motor/N/limit/min` | `Int32: steps` | Set minimum position |
| `/motor/N/limit/max` | `Int32: steps` | Set maximum position |
| `/motor/N/limit/enable` | `Int32: 0/1` | Enable/disable limits |

### Status

| Command | Returns |
|---|---|
| `/motor/N/status` | id, position, target, speed, ismoving, limit info |

## Version History

| Version | Notes |
|---|---|
| v7 | EEPROM debounce, `/system/save`, non-blocking LED, EEPROM validation, `fabs()` fix, safe reversed limits |
| v6 | 1-based motor numbering |
| v5 | First working unified version (rebuilt from v26 foundation) |
| v1–v4 | Failed unified attempts (EEPROM struct mismatch, corruption, motors not responding) |
| v26 | Original working 4-wire code (4 motors, tested and confirmed) |

## Known Issues Solved

1. **SLIPEncodedSerial vs SLIPEncodedUSBSerial** — Teensy USB Serial needs the USB variant.
2. **getAddress() needs a buffer** — Teensy OSC library requires a `char buffer[64]` parameter.
3. **EEPROM corruption** — Switching between code versions with different `MAX_MOTORS` caused struct size mismatch. Fixed with different `EEPROM_MAGIC` per mode and validation on load.
4. **Motors not moving with unified code** — EEPROM struct from 4-motor version was incompatible with 10-motor version. Solved with unique magic numbers and `/system/reset`.
5. **Flash wear risk** — Every speed/accel OSC message was writing to EEPROM. Fixed with debounced writes in v7.
6. **Blocking delay in OSC handler** — 50ms delay caused motor stuttering during rapid OSC streams. Fixed with non-blocking LED blink in v7.
