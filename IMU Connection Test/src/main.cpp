#include <Arduino.h>
#include <FreeSixIMU.h>
#include <FIMU_ADXL345.h>
#include <FIMU_ITG3200.h>

#include <Wire.h>

#include "IMU.h"

// Do not need to define the SCL pin as GPIO 21 and SDA as GPIO 22
// because these are the default SCL and SDA pins for ESP32

float angles [3]; // yaw pitch roll
int raw_angles [6];

unsigned long lastRead = 0;

// put function declarations here:
int myFunction(int, int);
void scanI2C();

IMU imu = IMU(10); // Create IMU object, read every 10 ms

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  Serial.println("Setting up");
  Wire.begin();
  Serial.println("Wire begun");

  scanI2C();

  imu.init();
  Serial.println("IMU initialized");
}

void loop() {
  // put your main code here, to run repeatedly:
  
  imu.read_angles(angles); // Updates the values of angles
  

  imu.read_raw_angles(raw_angles);
  if (lastRead + 500 < millis()) {
    imu.printYawPitchRoll(angles); // Prints the values of angles
    imu.printRawValues(raw_angles);

    lastRead = millis();
  }
}


void scanI2C() {
  for (uint8_t address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    uint8_t error = Wire.endTransmission();

    if (error == 0) {
      Serial.printf("I2C device found at 0x%02X\n", address);
    }
  }
}



// put function definitions here:
int myFunction(int x, int y) {
  return x + y;
}