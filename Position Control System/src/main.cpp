#include <Arduino.h>

#include "Motor.h"
#include "DistanceSensor.h"
#include "IMU.h"

// Define error thresholds where the sub will stop moving once its close enough
#define X_threshold 4 // Within +/-4 mm of desired position
#define Y_threshold 4 
#define Z_threshold 4

#define yaw_threshold 3 // Within +/- 3 degrees of desired position
#define roll_threshold 3
#define pitch_threshold 3
// Make Distance Sensor Objects

// Define stages of objective
#define maintain_position 1
#define find_loop 2
#define find_testudo 3
uint8_t stage = 1;
uint8_t start = 1;

// Make Distance Sensor Objects
const int numSensors = 3;
DistanceSensor sensor1(16, 0, 1);  // Not hooked up yet, need to cannibalize one more
DistanceSensor sensor2(16, 4, 2);  
DistanceSensor sensor3(16, 15, 3); 
uint16_t distance_mm[numSensors] = {0, 0, 0};

// Make motor objects
Motor motor1 = Motor(13, 12, 14, 1);
Motor motor2 = Motor(25, 26, 27, 2); // White wire is having trobule carrying signal for this motor
Motor motor3 = Motor(23, 32, 33, 3);
Motor motor4 = Motor(19, 18, 5, 4);  // Going to need to flip some pins around so that this motor does not start spinning every time we upload code

// Make IMU Object
IMU imu(100);
float angles[3];

// Global Control Variables
// Actual position
uint16_t X, Y, Z = 0;
float yaw, pitch, roll = 0.0;
// Desired position
uint16_t setX, setY, setZ = 0;
float setYaw, setPitch, setRoll = 0.0; // setPitch and setRoll may be unecessary, they should stay at 0 the whole time

// Error variables
int16_t errorX, errorY, errorZ = 0;
float errorYaw, errorPitch, errorRoll = 0;

// PID coefficients

float closeEnoughForIntegral = 10.0; //set really high to disable

// PID coefficients
float kp = 3; // Guesses for now, will have to update these with testing
float ki = 0.3; 
float kd = 0.4; 



// put function declarations here:

void printInfo();

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  imu.init();
}

void loop() {
  // put your main code here, to run repeatedly:
  // First, check for commands from the raspberry pi serial interface
  // TODO: Implement raspberry pi serial interface
  // Second, read all the sensors to get the current state
  imu.read_angles(angles);
  sensor1.readSensor(distance_mm[0], 50);
  if (sensor2.readSensor(distance_mm[1], 50) &&  sensor3.readSensor(distance_mm[2], 50))
  {
    printInfo();
  }
  
  yaw = angles[0];
  pitch = angles[1];
  roll = angles[2];
  X = distance_mm[0];
  Y = distance_mm[1];
  Z = distance_mm[2];

  // Compute the errors
  errorX = setX - X;
  errorY = setY - Y;
  errorZ = setZ - Z;
  errorYaw = setYaw - yaw;
  errorPitch = setPitch - pitch;
  errorRoll = setRoll - roll;


  
  // Third, use the PID controller to determine how to actuate the motors
  // to move closer to desired state
  double zintegral = 0;
  if (start == 1){
    zintegral = 0;
    start = 0;
  }
  double zspeed = 0;
  // if (stage == 1){
    zspeed = calculatePI(errorZ, &zintegral, 0,0,1.0);
    Serial.print(zspeed);
  // }
  
  // Third, use the PID controller to determine how to actuate the motors
  // to move closer to desired state
  
  
  
  if (errorZ < 0) {
    // Move down
    motor1.forward((int) abs(errorZ*kp));
    motor2.forward((int) abs(errorZ*kp));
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


void printInfo() {
  Serial.print("Sensor 2 Distance: ");
  Serial.print(distance_mm[1]);
  Serial.print(" Sensor 3 Distance: ");
  Serial.print(distance_mm[2]);
  Serial.print(" Yaw: ");
  Serial.print(angles[0]);
  Serial.print(" Pitch: ");
  Serial.print(angles[1]);
  Serial.print(" Roll: ");
  Serial.print(angles[2]);
  Serial.print(" Error Z: ");
  Serial.println((int) abs(errorZ*kp));


  Serial.println(angles[2]);
}

double calculatePI(double error, double *integral, double setpoint, double pv, double dt) { //pv = measured value, just set dt for 1 in all calls 
    // Controller Gains
    double kp = 0.5;  //needs revision
    double ki = 0.3; //needs revision
    // double kd = 0.1; // Derivative parts disabled

    // Static variables preserve their values between function calls
    // static double integral = 0.0;
    // static double previous_error = 0.0; // Derivative parts disabled

    // 1. Calculate the current error
    // double error = setpoint - pv;

    // 2. Calculate the integral term
    if (error < closeEnoughForIntegral){
      *integral += error * dt;
    }

    // 3. Calculate the derivative term (Disabled)
    // double derivative = (error - previous_error) / dt;

    // 4. Calculate total control output
    double control_output = (kp * error) + (ki * *integral); // Derivative parts disabled

    // 5. Save current error for the next cycle (Disabled)
    // previous_error = error;

    return control_output;
}

