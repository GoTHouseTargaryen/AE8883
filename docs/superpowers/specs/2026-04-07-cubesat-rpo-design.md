# CubeSat RPO Control System — Design Spec
**Date:** 2026-04-07  
**Project:** AE8883 — 1U CubeSat Rendezvous & Proximity Operations  
**Hardware:** Arduino Nano 33 BLE Sense Rev 2 (one per CubeSat)

---

## Overview

Two 1U CubeSats perform autonomous rendezvous and docking using passive magnets, electromagnets (EMs), and an ElectroPermanent Magnet (EPM). The **Active Flyer** detects the **Passive Flyer** via a Time-of-Flight sensor and drives the docking sequence. Both boards log sensor data to SD cards independently.

---

## Hardware

### Active Flyer

| Device | Interface | Pin(s) |
|---|---|---|
| ElectroMagnets (×4) | PWM | D3, D6, D9, D10 |
| FG401MA EPM | RCPWM (Servo) | D5 |
| SD Card Module | SPI | CS: D8, SCK/MISO/MOSI: hardware SPI |
| VL53L4CD ToF Sensor | I2C | SDA: A4, SCL: A5 |
| BMI270 IMU | I2C (onboard) | — |
| BMM150 Magnetometer | I2C (onboard) | — |

### Passive Flyer

| Device | Interface | Pin(s) |
|---|---|---|
| SD Card Module | SPI | CS: D8, SCK/MISO/MOSI: hardware SPI |
| BMI270 IMU | I2C (onboard) | — |
| BMM150 Magnetometer | I2C (onboard) | — |

---

## Active Flyer — State Machine

Three states: `IDLE → APPROACH → LATCHED`

### IDLE
- All EMs off (PWM = 0)
- EPM pin detached (floating — holds last state, which is OFF on power-up)
- ToF sensor polling continuously
- Sensor data logged to SD every loop iteration
- Transition → `APPROACH` when `distance < DETECT_RANGE`

### APPROACH
- Bang-Bang closure rate controller active (see below)
- Sensor data logged every loop iteration, including closure rate and EM state
- Transition → `LATCHED` when `distance ≤ DOCK_THRESHOLD`

### LATCHED
- EMs set to 0 immediately
- EPM fired via RCPWM ON pulse (1800 µs) using Servo library, then pin detached
- Sensor data logging continues indefinitely
- No further state transitions — execution continues in logging-only mode

---

## Active Flyer — Bang-Bang Closure Rate Controller

Runs every loop iteration (~50 Hz, 20 ms period).

**Closure rate computation:**
```
closure_rate = (prev_distance - current_distance) / dt
```
Positive value = closing gap. Negative = moving apart.

**Control law:**
```
if closure_rate < TARGET_CLOSURE_RATE:
    EM PWM = MAX_PWM   // full attraction
else:
    EM PWM = 0          // fully off
```

No minimum floor — EMs are either full on or completely off.

---

## EPM Control — RCPWM via Servo Library

The FG401MA EPM is controlled using standard RCPWM (50 Hz, pulse-width modulated):

| State | Pulse Width |
|---|---|
| OFF | 1000 µs |
| ON (latch) | 1800 µs |
| FORCE ON | 2300 µs |

Implementation: `Servo` library attached to D5. `writeMicroseconds()` used to send precise pulses. Pin detached after pulse to float the input — EPM holds its state with no further signal required.

On power-up, EPM is explicitly turned OFF with a 1000 µs pulse before detaching, ensuring a known initial state.

---

## Tunable Constants

All defined at the top of `active.cpp` for easy adjustment:

```cpp
const float TARGET_CLOSURE_RATE = 1.0;  // mm/s
const uint16_t DETECT_RANGE     = 30;   // mm — EMs activate below this
const uint16_t DOCK_THRESHOLD   = 5;    // mm — EPM fires at or below this
const int      MAX_PWM          = 255;  // EM full power
const int      EPM_ON_PULSE     = 1800; // µs
const int      EPM_OFF_PULSE    = 1000; // µs
const int      EPM_FORCE_PULSE  = 2300; // µs
```

---

## Data Logging

### Active Flyer — `active_log.csv`

```
timestamp_ms, accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z, mag_x, mag_y, mag_z, distance_mm, closure_rate_mms, em_pwm, state
```

- `state`: string field — `IDLE`, `APPROACH`, or `LATCHED`
- Header row written once on SD card open
- File opened once at startup and kept open (no open/close per write — reduces latency and SD wear)

### Passive Flyer — `passive_log.csv`

```
timestamp_ms, accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z, mag_x, mag_y, mag_z
```

- Header row written once on SD card open
- Same open-once strategy

---

## Libraries

| Library | Purpose |
|---|---|
| `Arduino_BMI270_BMM150` | IMU (BMI270) + Magnetometer (BMM150) — correct for Nano 33 BLE Sense Rev 2 |
| `Adafruit_VL53L4CD` | Time-of-Flight sensor |
| `Servo` | RCPWM signal generation for FG401MA EPM |
| `SD` + `SPI` | SD card data logging |
| `Wire` | I2C bus for ToF sensor |

---

## Control Loop Timing

- Target loop rate: **50 Hz** (20 ms period)
- `dt` is computed from `millis()` delta each iteration — not assumed to be exactly 20 ms
- `delay(20)` used at end of loop as baseline; actual dt measured for closure rate calculation

---

## Files

| File | Description |
|---|---|
| `active.cpp` | Active Flyer firmware |
| `passive.cpp` | Passive Flyer firmware |

---

## Out of Scope

- Wireless communication between flyers
- Attitude control
- Abort / safe-mode states
- FORCE ON periodic re-pulsing of EPM (single latch pulse is sufficient)
