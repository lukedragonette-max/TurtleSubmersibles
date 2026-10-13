#include <Arduino.h>

#include "Motor.h"
#include "DistanceSensor.h"
#include "IMU.h"




// Make Distance Sensor Objects
//DistanceSensor sensor1 = DistanceSensor(16, 18, 1) // Not hooked up yet, need to cannibalize one more
const int numSensors = 3;
DistanceSensor sensor2(16, 4, 2);
DistanceSensor sensor3(16, 5, 3);
uint16_t distance_mm[numSensors] = {0, 0, 0};

// Make motor objects
Motor motor1 = Motor(13, 12, 14, 1);
Motor motor2 = Motor(25, 26, 27, 2); // White wire is having trobule carrying signal for this motor
Motor motor3 = Motor(23, 32, 33, 3);
Motor motor4 = Motor(0, 2, 15, 4);  // Going to need to flip some pins around so that this motor does not start spinning every time we upload code

// Make IMU Object
IMU imu(100);
float angles[3];



// put function declarations here:



int myFunction(int, int);

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  int result = myFunction(2, 3);
  imu.init();
}

void loop() {
  // put your main code here, to run repeatedly:
  imu.read_angles(angles);
  if (sensor2.readSensor(distance_mm[1], 100)) {
    Serial.print("Sensor 2 Distance: ");
    Serial.print(distance_mm[1]);
  }
  if (sensor3.readSensor(distance_mm[2], 100)) {
    Serial.print(" Sensor 3 Distance: ");
    Serial.print(distance_mm[2]);
    Serial.print(" Yaw: ");
    Serial.print(angles[0]);
    Serial.print(" Pitch: ");
    Serial.print(angles[1]);
    Serial.print(" Roll: ");
    Serial.println(angles[2]);
  }

  
  
  
  

  
  /*motor4.forward(255);
  delay(1000);
  motor4.stop();
  delay(1000);
  motor4.backward(255);
  delay(1000);
  motor4.stop();
  delay(1000);*/
}

// put function definitions here:
int myFunction(int x, int y) {
  return x + y;
}

