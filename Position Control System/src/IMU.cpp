#include <FreeSixIMU.h>
#include <DFRobot_BMP280.h>
#include <DFRobot_QMC5883.h>

#include "IMU.h"

IMU::IMU(uint8_t _interval)
    : interval(_interval),
    bmp280(&Wire, DFRobot_BMP280_IIC::eSdoLow) // May need to change to eSdoHigh, depending on I2C address of bmp280 chip
{
    sixDOF = FreeSixIMU();
    //interval = _interval;
    last_read = 0;  
}

void IMU::init() {
    Serial.println("IMU init called");
    delay(5);
    Wire.begin(); //gemini said to add this and works way better now (ACC was all zeroes beforehand)
    delay(5);
    sixDOF.init(); // Initialize accelerometer
    delay(5);
    Serial.println("Six DOF initialized");

    if (!bmp280.begin()) {
        Serial.println("Could not find a valid BMP280 sensor");
        while (1); // Infinite Loop
    }
}

void IMU::read_angles(float * angles) {
    // If the interval has elapsed, then read the sensor again
    if (last_read + interval < millis()) {
        //Serial.println("Reading Euler angles");
        sixDOF.getEuler(angles);
        last_read = millis();
    }
}

void IMU::read_raw_angles(int * angles) {
    if (last_read + interval < millis()) {
        //Serial.println("Reading Euler angles");
        sixDOF.getRawValues(angles);
        last_read = millis();
    }
}

void IMU::printYawPitchRoll(float * angles) {
    // sixDOF.getYawPitchRoll(angles); //Luke added this out of curiosity
    Serial.print("Yaw:");
    //sprintf(buffer, "%05d", angles[0]);
    Serial.print(angles[0], 5);
    Serial.print(" | Pitch: ");
    Serial.print(angles[1], 5);
    Serial.print(" | Roll: ");
    Serial.println(angles[2], 5);

}

void IMU::printRawValues(int * angles) {
    Serial.printf(
    "ACC: %d %d %d | GYRO: %d %d %d\n",
        (int) angles[0], (int) angles[1], (int) angles[2],
        (int) angles[3], (int) angles[4], (int) angles[5]
    );
}

float IMU::readTemperature() {
    return bmp280.getTemperature();
}

int IMU::readPressure() {
    return bmp280.getPressure();
}
