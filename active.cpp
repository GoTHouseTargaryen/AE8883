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
