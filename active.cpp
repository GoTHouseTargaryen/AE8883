#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Servo.h>
#include "Arduino_BMI270_BMM150.h"
#include <vl53l4cd_class.h>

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
VL53L4CD vl53(&Wire, -1);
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
void     logRow(uint16_t dist, const char* state);
const char* stateName(State s);

// ─── Function Bodies ──────────────────────────────────────────────────────────

void initPins() {
    for (int i = 0; i < (int)(sizeof(EM_PINS) / sizeof(EM_PINS[0])); i++) {
        pinMode(EM_PINS[i], OUTPUT);
        analogWrite(EM_PINS[i], 0);
    }
}

void initEPM() {
    epm.attach(EPM_PIN);
    epm.writeMicroseconds(EPM_OFF_PULSE);
    delay(200);   // hold for ~10 RCPWM cycles at 50 Hz
    epm.detach(); // float pin — EPM holds OFF state
}

void initSD() {
    if (!SD.begin(SD_CS)) {
        Serial.println("ERROR: SD init failed");
        while (true); // halt — no logging = mission data loss
    }
    (void)SD.remove("active_log.csv"); // fresh log each power cycle — intentional for single-mission use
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

void initIMU() {
    if (!IMU.begin()) {
        Serial.println("ERROR: IMU init failed");
        while (true);
    }
}

void initToF() {
    Wire.begin();
    vl53.begin();
    vl53.VL53L4CD_Off();
    if (vl53.InitSensor() != 0) {
        Serial.println("ERROR: VL53L4CD not found");
        while (true);
    }
    vl53.VL53L4CD_SetRangeTiming(200, 0);
    vl53.VL53L4CD_StartRanging();
}

bool readToF(uint16_t &distOut) {
    uint8_t isReady = 0;
    vl53.VL53L4CD_CheckForDataReady(&isReady);
    if (!isReady) return false;
    VL53L4CD_Result_t result;
    vl53.VL53L4CD_GetResult(&result);
    vl53.VL53L4CD_ClearInterrupt();
    if (result.range_status != 0) return false; // invalid reading
    distOut = result.distance_mm;
    return true;
}

void setEMs(int pwm) {
    for (int i = 0; i < (int)(sizeof(EM_PINS) / sizeof(EM_PINS[0])); i++) {
        analogWrite(EM_PINS[i], pwm);
    }
}

const char* stateName(State s) {
    switch (s) {
        case IDLE:     return "IDLE";
        case APPROACH: return "APPROACH";
        case LATCHED:  return "LATCHED";
        default:       return "UNKNOWN";
    }
}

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

void epmOff() {
    epm.attach(EPM_PIN);
    epm.writeMicroseconds(EPM_OFF_PULSE);
    delay(200);
    epm.detach();
}

void epmOn() {
    epm.attach(EPM_PIN);
    epm.writeMicroseconds(EPM_ON_PULSE);
    delay(200);
    epm.detach();
}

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

void loop() {
    uint32_t now = millis();
    float dt = (now - prevTime) / 1000.0f; // seconds
    if (dt <= 0) dt = 0.001f;              // guard against zero dt on first tick
    prevTime = now;                         // always advance — dt must reflect one loop cycle

    // ── Read ToF ──────────────────────────────────────────────────────────────
    uint16_t dist = prevDistance;          // hold last known value if no new data
    uint16_t freshDist;
    bool gotReading = readToF(freshDist);
    if (gotReading) {
        closureRate = (prevDistance == 0)
            ? 0.0f
            : (float)(prevDistance - freshDist) / dt; // positive = closing
        prevDistance = freshDist;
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
