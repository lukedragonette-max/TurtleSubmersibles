#include <Arduino.h>
#include <FreeSixIMU.h>
#include <FIMU_ADXL345.h>
#include <FIMU_ITG3200.h>

#include <Wire.h>

#include "IMU.h"

// Do not need to define the SCL pin as GPIO 21 and SDA as GPIO 22
// because these are the default SCL and SDA pins for ESP32

float angles [3]; // yaw pitch roll

// put function declarations here:
int myFunction(int, int);

IMU imu = IMU(10); // Create IMU object, read every 10 ms

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  Wire.begin();
  imu.init();
}

void loop() {
  // put your main code here, to run repeatedly:
  imu.read_angles(angles); // Updates the values of angles
  imu.printYawPitchRoll(angles); // Prints the values of angles
}



// put function definitions here:
int myFunction(int x, int y) {
  return x + y;
}