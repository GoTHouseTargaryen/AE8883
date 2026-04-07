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
    (void)SD.remove("passive_log.csv"); // fresh log each power cycle — intentional for single-mission use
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
