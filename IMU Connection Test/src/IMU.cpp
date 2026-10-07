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
        sixDOF.getEuler(angles);
        last_read = millis();
    }
}

void IMU::printYawPitchRoll(float * angles) {
    Serial.print(angles[0]);
    Serial.print(" | ");
    Serial.print(angles[1]);
    Serial.print(" | ");
    Serial.println(angles[2]);
}

float IMU::readTemperature() {
    return bmp280.getTemperature();
}

int IMU::readPressure() {
    return bmp280.getPressure();
}
