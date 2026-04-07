# CubeSat RPO Firmware Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Implement Arduino firmware for two 1U CubeSats — an Active Flyer that autonomously detects and docks with a Passive Flyer using a bang-bang closure rate controller, and a Passive Flyer that logs onboard sensor data.

**Architecture:** The Active Flyer runs a three-state machine (IDLE → APPROACH → LATCHED). In APPROACH, a bang-bang controller drives four electromagnets at full power or fully off based on measured closure rate (target: 1 mm/s). At ≤5 mm, the EPM latches via a 1800 µs RCPWM pulse. Both boards log IMU, magnetometer, and timestamps (Active also logs ToF distance) to CSV files on SD cards.

**Tech Stack:** Arduino Nano 33 BLE Sense Rev 2 (nRF52840), `Arduino_BMI270_BMM150`, `Adafruit_VL53L4CD`, `Servo`, `SD`+`SPI`, `Wire`

---

## File Map

| File | Action | Responsibility |
|---|---|---|
| `active.cpp` | Rewrite | Active Flyer: state machine, bang-bang controller, EPM, sensor logging |
| `passive.cpp` | Rewrite | Passive Flyer: sensor logging only |

---

## Background: Key Library APIs

Read this before implementing. These are the exact APIs used throughout all tasks.

### Arduino_BMI270_BMM150
```cpp
#include "Arduino_BMI270_BMM150.h"
// IMU uses onboard Wire1 internally — no Wire.begin() needed for IMU
IMU.begin();                           // returns true on success
IMU.readAcceleration(ax, ay, az);      // float, units: g
IMU.readGyroscope(gx, gy, gz);         // float, units: degrees/s
IMU.readMagneticField(mx, my, mz);     // float, units: µT
IMU.accelerationAvailable();           // bool
IMU.gyroscopeAvailable();              // bool
IMU.magneticFieldAvailable();          // bool
```

### Adafruit_VL53L4CD
```cpp
#include "Adafruit_VL53L4CD.h"
// Uses external Wire (A4=SDA, A5=SCL)
Wire.begin();
Adafruit_VL53L4CD vl53;
vl53.begin();                          // returns true on success
vl53.startRanging();
vl53.dataReady();                      // bool — true when new reading available
VL53L4CD_Result_t result;
vl53.getRangingData(&result);
vl53.clearInterrupt();
result.distance_mm;                    // uint16_t, mm
result.range_status;                   // 0 = valid reading
```

### Servo (RCPWM for EPM)
```cpp
#include <Servo.h>
Servo epm;
epm.attach(pin);
epm.writeMicroseconds(us);             // send RCPWM pulse
epm.detach();                          // float the pin — EPM holds state
```

### SD Card
```cpp
#include <SD.h>
#include <SPI.h>
SD.begin(CS_pin);                      // returns true on success
File f = SD.open("name.csv", FILE_WRITE);
f.println("header");
f.print(value); f.print(",");
f.println(lastValue);                  // newline at end of row
f.flush();                             // persist without closing
```

---

## Task 1: Active Flyer — Scaffolding

**Files:**
- Rewrite: `active.cpp`

Set up the complete file skeleton: all includes, all constants, state enum, and global variables. No function bodies yet — just declarations and globals. This locks in the structure before any logic is written.

- [ ] **Step 1: Replace the entire contents of `active.cpp` with the scaffolding below**

```cpp
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Servo.h>
#include "Arduino_BMI270_BMM150.h"
#include "Adafruit_VL53L4CD.h"

// ─── Pin Definitions ─────────────────────────────────────────────────────────
const int EM_PINS[]   = {3, 6, 9, 10};
const int EPM_PIN     = 5;
const int SD_CS       = 8;

// ─── Tunable Constants ────────────────────────────────────────────────────────
const float    TARGET_CLOSURE_RATE = 1.0f;   // mm/s — desired approach speed
const uint16_t DETECT_RANGE        = 30;     // mm — EMs activate below this
const uint16_t DOCK_THRESHOLD      = 5;      // mm — EPM fires at or below this
const int      MAX_PWM             = 255;    // full EM drive
const int      EPM_ON_PULSE        = 1800;   // µs — latch
const int      EPM_OFF_PULSE       = 1000;   // µs — release
const int      EPM_FORCE_PULSE     = 2300;   // µs — force on

// ─── State Machine ────────────────────────────────────────────────────────────
enum State { IDLE, APPROACH, LATCHED };
State currentState = IDLE;

// ─── Hardware Objects ─────────────────────────────────────────────────────────
Adafruit_VL53L4CD vl53;
Servo epm;
File logFile;

// ─── Loop State ───────────────────────────────────────────────────────────────
uint32_t prevTime     = 0;
uint16_t prevDistance = 0;
float    closureRate  = 0.0f;
int      emPWM        = 0;

// ─── Function Declarations ────────────────────────────────────────────────────
void     initPins();
void     initEPM();
void     initSD();
void     initIMU();
void     initToF();
void     epmOff();
void     epmOn();
bool     readToF(uint16_t &distOut);
void     setEMs(int pwm);
void     logRow(uint16_t dist, const char* stateName);
const char* stateName(State s);
```

- [ ] **Step 2: Verify it compiles (no logic yet — should compile clean)**

In Arduino IDE: click **Verify**. In arduino-cli:
```
arduino-cli compile --fqbn arduino:mbed_nano:nano33ble .
```
Expected: 0 errors. Warnings about unused functions are fine.

- [ ] **Step 3: Commit**

```bash
git add active.cpp
git commit -m "feat: active flyer scaffolding — pins, constants, state enum, globals"
```

---

## Task 2: Active Flyer — Hardware Initialization

**Files:**
- Modify: `active.cpp` — add `setup()` and all `init*` helper bodies

- [ ] **Step 1: Add `initPins()` after the declarations**

```cpp
void initPins() {
    for (int i = 0; i < 4; i++) {
        pinMode(EM_PINS[i], OUTPUT);
        analogWrite(EM_PINS[i], 0);
    }
}
```

- [ ] **Step 2: Add `initEPM()` — sends an explicit OFF pulse so EPM starts in a known state**

```cpp
void initEPM() {
    epm.attach(EPM_PIN);
    epm.writeMicroseconds(EPM_OFF_PULSE);
    delay(200);   // hold for ~10 RCPWM cycles at 50 Hz
    epm.detach(); // float pin — EPM holds OFF state
}
```

- [ ] **Step 3: Add `initSD()` — opens file once and writes CSV header**

```cpp
void initSD() {
    if (!SD.begin(SD_CS)) {
        Serial.println("ERROR: SD init failed");
        while (true); // halt — no logging = mission data loss
    }
    logFile = SD.open("active_log.csv", FILE_WRITE);
    if (!logFile) {
        Serial.println("ERROR: could not open active_log.csv");
        while (true);
    }
    logFile.println(
        "timestamp_ms,accel_x,accel_y,accel_z,"
        "gyro_x,gyro_y,gyro_z,"
        "mag_x,mag_y,mag_z,"
        "distance_mm,closure_rate_mms,em_pwm,state"
    );
    logFile.flush();
}
```

- [ ] **Step 4: Add `initIMU()`**

```cpp
void initIMU() {
    if (!IMU.begin()) {
        Serial.println("ERROR: IMU init failed");
        while (true);
    }
}
```

- [ ] **Step 5: Add `initToF()`**

```cpp
void initToF() {
    Wire.begin();
    if (!vl53.begin()) {
        Serial.println("ERROR: VL53L4CD not found");
        while (true);
    }
    vl53.startRanging();
}
```

- [ ] **Step 6: Add `setup()`**

```cpp
void setup() {
    Serial.begin(115200);
    initPins();
    initEPM();
    initIMU();
    initToF();
    initSD();
    prevTime = millis();
    Serial.println("Active Flyer ready.");
}
```

- [ ] **Step 7: Add an empty `loop()` so the sketch compiles**

```cpp
void loop() {}
```

- [ ] **Step 8: Compile and verify**

Click **Verify** (Arduino IDE) or `arduino-cli compile --fqbn arduino:mbed_nano:nano33ble .`

Expected: 0 errors.

- [ ] **Step 9: Upload to the Active Flyer board and check Serial monitor at 115200 baud**

Expected output:
```
Active Flyer ready.
```
If you see an `ERROR:` line, check the wiring for that peripheral.

- [ ] **Step 10: Commit**

```bash
git add active.cpp
git commit -m "feat: active flyer hardware initialization — pins, EPM, IMU, ToF, SD"
```

---

## Task 3: Active Flyer — EPM Control Functions

**Files:**
- Modify: `active.cpp` — add `epmOff()` and `epmOn()` bodies

These functions re-attach the Servo, send a single pulse for enough cycles to register (~200 ms at 50 Hz = ~10 cycles), then detach so the EPM holds state passively.

- [ ] **Step 1: Add `epmOff()`**

```cpp
void epmOff() {
    epm.attach(EPM_PIN);
    epm.writeMicroseconds(EPM_OFF_PULSE);
    delay(200);
    epm.detach();
}
```

- [ ] **Step 2: Add `epmOn()`**

```cpp
void epmOn() {
    epm.attach(EPM_PIN);
    epm.writeMicroseconds(EPM_ON_PULSE);
    delay(200);
    epm.detach();
}
```

- [ ] **Step 3: Smoke-test via Serial — temporarily call `epmOn()` then `epmOff()` in `setup()` after `initSD()`**

```cpp
// Temporary test — add after initSD() in setup():
Serial.println("Testing EPM ON...");
epmOn();
delay(1000);
Serial.println("Testing EPM OFF...");
epmOff();
Serial.println("EPM test done.");
```

Expected behavior: EPM latches for 1 second, then releases. Confirm physically that the magnet activates and deactivates.

- [ ] **Step 4: Remove the temporary test lines from `setup()` once verified**

- [ ] **Step 5: Compile and verify — 0 errors**

- [ ] **Step 6: Commit**

```bash
git add active.cpp
git commit -m "feat: active flyer EPM control functions — epmOn/epmOff via RCPWM"
```

---

## Task 4: Active Flyer — Sensor Reading and SD Logging

**Files:**
- Modify: `active.cpp` — add `readToF()`, `setEMs()`, `stateName()`, `logRow()`

- [ ] **Step 1: Add `readToF()` — non-blocking, returns false if no data ready or invalid status**

```cpp
bool readToF(uint16_t &distOut) {
    if (!vl53.dataReady()) return false;
    VL53L4CD_Result_t result;
    vl53.getRangingData(&result);
    vl53.clearInterrupt();
    if (result.range_status != 0) return false; // invalid reading
    distOut = result.distance_mm;
    return true;
}
```

- [ ] **Step 2: Add `setEMs()`**

```cpp
void setEMs(int pwm) {
    for (int i = 0; i < 4; i++) {
        analogWrite(EM_PINS[i], pwm);
    }
}
```

- [ ] **Step 3: Add `stateName()` — maps enum to CSV-safe string**

```cpp
const char* stateName(State s) {
    switch (s) {
        case IDLE:     return "IDLE";
        case APPROACH: return "APPROACH";
        case LATCHED:  return "LATCHED";
        default:       return "UNKNOWN";
    }
}
```

- [ ] **Step 4: Add `logRow()` — reads all sensors and writes one CSV row**

IMU reads are best-effort: if data isn't available yet, writes 0.0 for that sensor.

```cpp
void logRow(uint16_t dist, const char* state) {
    float ax = 0, ay = 0, az = 0;
    float gx = 0, gy = 0, gz = 0;
    float mx = 0, my = 0, mz = 0;

    if (IMU.accelerationAvailable())  IMU.readAcceleration(ax, ay, az);
    if (IMU.gyroscopeAvailable())     IMU.readGyroscope(gx, gy, gz);
    if (IMU.magneticFieldAvailable()) IMU.readMagneticField(mx, my, mz);

    logFile.print(millis());      logFile.print(",");
    logFile.print(ax, 4);         logFile.print(",");
    logFile.print(ay, 4);         logFile.print(",");
    logFile.print(az, 4);         logFile.print(",");
    logFile.print(gx, 4);         logFile.print(",");
    logFile.print(gy, 4);         logFile.print(",");
    logFile.print(gz, 4);         logFile.print(",");
    logFile.print(mx, 4);         logFile.print(",");
    logFile.print(my, 4);         logFile.print(",");
    logFile.print(mz, 4);         logFile.print(",");
    logFile.print(dist);          logFile.print(",");
    logFile.print(closureRate, 4); logFile.print(",");
    logFile.print(emPWM);         logFile.print(",");
    logFile.println(state);
    logFile.flush();
}
```

- [ ] **Step 5: Smoke-test logging — temporarily put this in `loop()` and run for 5 seconds**

```cpp
void loop() {
    uint16_t dist = 0;
    readToF(dist);
    logRow(dist, "TEST");
    delay(20);
}
```

Upload, let run for 5 seconds, power off, read SD card on a computer. Open `active_log.csv` and confirm:
- Header row is present
- Rows have 14 comma-separated values
- Timestamps are incrementing
- IMU values are non-zero

- [ ] **Step 6: Remove the temporary `loop()` body (leave `void loop() {}`)**

- [ ] **Step 7: Compile — 0 errors**

- [ ] **Step 8: Commit**

```bash
git add active.cpp
git commit -m "feat: active flyer sensor reading and CSV logging"
```

---

## Task 5: Active Flyer — Bang-Bang Controller and State Machine

**Files:**
- Modify: `active.cpp` — implement `loop()`

This is the core control logic. The state machine lives entirely in `loop()`.

- [ ] **Step 1: Replace `void loop() {}` with the full implementation**

```cpp
void loop() {
    uint32_t now = millis();
    float dt = (now - prevTime) / 1000.0f; // seconds
    if (dt <= 0) dt = 0.001f;              // guard against zero dt on first tick

    // ── Read ToF ──────────────────────────────────────────────────────────────
    uint16_t dist = prevDistance;          // hold last known value if no new data
    uint16_t freshDist;
    bool gotReading = readToF(freshDist);
    if (gotReading) {
        closureRate = (prevDistance == 0)
            ? 0.0f
            : (float)(prevDistance - freshDist) / dt; // positive = closing
        prevDistance = freshDist;
        prevTime     = now;
        dist         = freshDist;
    }

    // ── State Machine ─────────────────────────────────────────────────────────
    switch (currentState) {

        case IDLE:
            emPWM = 0;
            setEMs(0);
            if (dist > 0 && dist < DETECT_RANGE) {
                currentState = APPROACH;
                Serial.println("STATE: APPROACH");
            }
            break;

        case APPROACH:
            if (dist <= DOCK_THRESHOLD) {
                // Transition to LATCHED
                setEMs(0);
                emPWM = 0;
                epmOn();
                currentState = LATCHED;
                Serial.println("STATE: LATCHED — EPM fired");
            } else {
                // Bang-bang: full on if closing too slow, fully off if fast enough
                if (closureRate < TARGET_CLOSURE_RATE) {
                    emPWM = MAX_PWM;
                } else {
                    emPWM = 0;
                }
                setEMs(emPWM);
            }
            break;

        case LATCHED:
            // EMs already off, EPM already latched — logging only
            emPWM = 0;
            break;
    }

    // ── Log every iteration ───────────────────────────────────────────────────
    logRow(dist, stateName(currentState));

    delay(20); // ~50 Hz baseline
}
```

- [ ] **Step 2: Compile — 0 errors**

- [ ] **Step 3: Bench test — upload and run with the ToF sensor uncovered (pointing at a surface ~20 cm away)**

Open Serial monitor at 115200. Expected output: nothing (IDLE, surface is >30 mm away but sensor reads fine). Move a test object to within 30 mm — expected: `STATE: APPROACH` printed. Move to within 5 mm — expected: `STATE: LATCHED — EPM fired` and EPM activates.

- [ ] **Step 4: Verify SD log after bench test**

Read `active_log.csv`. Confirm:
- State column transitions from `IDLE` → `APPROACH` → `LATCHED`
- `closure_rate_mms` is non-zero during APPROACH
- `em_pwm` alternates between 0 and 255 during APPROACH (bang-bang behavior)
- `distance_mm` counts down toward 0

- [ ] **Step 5: Commit**

```bash
git add active.cpp
git commit -m "feat: active flyer bang-bang controller and state machine complete"
```

---

## Task 6: Passive Flyer — Complete Implementation

**Files:**
- Rewrite: `passive.cpp`

The Passive Flyer has no control logic — only sensor logging. It shares the same IMU/SD pattern as the Active Flyer but without ToF. Rewrite the existing file entirely.

- [ ] **Step 1: Replace the entire contents of `passive.cpp`**

```cpp
#include <SPI.h>
#include <SD.h>
#include "Arduino_BMI270_BMM150.h"

// ─── Pin Definitions ─────────────────────────────────────────────────────────
const int SD_CS = 8;

// ─── Objects ─────────────────────────────────────────────────────────────────
File logFile;

// ─── Setup ───────────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);

    // IMU + Magnetometer
    if (!IMU.begin()) {
        Serial.println("ERROR: IMU init failed");
        while (true);
    }

    // SD Card
    if (!SD.begin(SD_CS)) {
        Serial.println("ERROR: SD init failed");
        while (true);
    }
    logFile = SD.open("passive_log.csv", FILE_WRITE);
    if (!logFile) {
        Serial.println("ERROR: could not open passive_log.csv");
        while (true);
    }
    logFile.println(
        "timestamp_ms,accel_x,accel_y,accel_z,"
        "gyro_x,gyro_y,gyro_z,"
        "mag_x,mag_y,mag_z"
    );
    logFile.flush();

    Serial.println("Passive Flyer ready.");
}

// ─── Loop ────────────────────────────────────────────────────────────────────
void loop() {
    float ax = 0, ay = 0, az = 0;
    float gx = 0, gy = 0, gz = 0;
    float mx = 0, my = 0, mz = 0;

    if (IMU.accelerationAvailable())  IMU.readAcceleration(ax, ay, az);
    if (IMU.gyroscopeAvailable())     IMU.readGyroscope(gx, gy, gz);
    if (IMU.magneticFieldAvailable()) IMU.readMagneticField(mx, my, mz);

    logFile.print(millis());  logFile.print(",");
    logFile.print(ax, 4);     logFile.print(",");
    logFile.print(ay, 4);     logFile.print(",");
    logFile.print(az, 4);     logFile.print(",");
    logFile.print(gx, 4);     logFile.print(",");
    logFile.print(gy, 4);     logFile.print(",");
    logFile.print(gz, 4);     logFile.print(",");
    logFile.print(mx, 4);     logFile.print(",");
    logFile.print(my, 4);     logFile.print(",");
    logFile.println(mz, 4);
    logFile.flush();

    delay(20); // 50 Hz
}
```

- [ ] **Step 2: Compile — 0 errors**

- [ ] **Step 3: Upload to Passive Flyer board, check Serial monitor at 115200 baud**

Expected: `Passive Flyer ready.`

- [ ] **Step 4: Let run for 10 seconds, power off, read SD card**

Open `passive_log.csv`. Confirm:
- Header row present with 10 columns
- Rows have 10 comma-separated values
- Timestamps increment
- IMU values change slightly (sensor noise in static conditions is normal and expected)

- [ ] **Step 5: Commit**

```bash
git add passive.cpp
git commit -m "feat: passive flyer complete — IMU + magnetometer CSV logging at 50 Hz"
```

---

## Self-Review Checklist

**Spec coverage:**
- [x] Active Flyer: 4 EMs on D3/D6/D9/D10 — Task 1
- [x] EPM on D5 via RCPWM — Tasks 1, 3
- [x] SD CS on D8 — Tasks 1, 6
- [x] VL53L4CD on A4/A5 — Tasks 1, 2
- [x] IMU + magnetometer (BMI270/BMM150) — Tasks 2, 4
- [x] IDLE → APPROACH → LATCHED state machine — Task 5
- [x] Bang-bang closure rate controller at 1 mm/s — Task 5
- [x] EPM OFF on power-up (known state) — Task 2
- [x] EPM ON (1800 µs) at DOCK_THRESHOLD — Task 5
- [x] All constants as named tunable values — Task 1
- [x] CSV logging with header, all specified columns — Tasks 4, 6
- [x] File kept open (flush per write) — Tasks 2, 6
- [x] dt measured from millis() — Task 5
- [x] Passive Flyer: IMU + magnetometer + timestamps, no ToF — Task 6
- [x] Passive Flyer: SD CS on D8 — Task 6
- [x] Correct library for Rev 2: Arduino_BMI270_BMM150 — all tasks
- [x] Correct ToF library: Adafruit_VL53L4CD — Tasks 1, 2, 4
