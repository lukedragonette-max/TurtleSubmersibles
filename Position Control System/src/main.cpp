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
// Positions are tenative for now, can be changed later as necessary. This enables us to make the functions to actually move the sub
// Right vertical motor
Motor motor1 = Motor(13, 12, 14, 1);
// Left vertical motor
Motor motor2 = Motor(25, 26, 27, 2); // White wire is having trobule carrying signal for this motor
// Right horizontal motor
Motor motor3 = Motor(23, 32, 33, 3);
// Left horizontal motor
Motor motor4 = Motor(19, 18, 5, 4);  



// Make IMU Object
IMU imu(100);
float angles[3];

// Global Control Variables
// Actual position
uint16_t X, Y, Z = 0;
float yaw, pitch, roll = 0.0;
// Desired position
uint16_t setX, setY, setZ = 100;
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

float zintegral = 0;
float zspeed = 0;

float yintegral = 0;
float yspeed = 0;

float xintegral = 0;
float xspeed = 0;

// put function declarations here:

void printInfo();
float calculatePI(float error, float *integral, float setpoint, float pv, float dt); // Cannot use doubles on ESP32 because they are not natively supported.

void sub_forward(uint8_t speed);
void sub_backward(uint8_t speed);
void sub_turn_left(uint8_t speed);
void sub_turn_right(uint8_t speed);
void sub_up(uint8_t speed);
void sub_down(uint8_t speed);
// Not implemented for now, but can in future if necessary
//void sub_roll_right(uint8_t speed); // Shouldn't need to use this, but technically can correct this if necessary
//void sub_roll_left(uint8_t speed); // Same as above
void sub_stop();

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  imu.init();
}

void loop(){
  // put your main code here, to run repeatedly:
  // First, check for commands from the raspberry pi serial interface
  // TODO: Implement raspberry pi serial interface
  // Second, read all the sensors to get the current state

  while(1){ // replace with some sort of on thresholds being met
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
    
    if (start == 1){
      zintegral = 0;
      start = 0;
    }
    
    // if (stage == 1){
      zspeed = calculatePI(errorZ, &zintegral, 0,0,1.0);
      Serial.print(zspeed);
    // } 
      //Serial.print(zspeed);
    // }
    
    // Third, use the PID controller to determine how to actuate the motors
    // to move closer to desired state
    
    
    
    if (errorZ < 0) {
      // Move down
      int pwm = (int) abs(errorZ*kp);
      if (pwm > 255) {
        pwm = 255;
      }
      motor1.forward(pwm);
      motor2.forward(pwm);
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


  //Serial.println(angles[2]);
}

float calculatePI(float error, float *integral, float setpoint, float pv, float dt) { //pv = measured value, just set dt for 1 in all calls 
    // Controller Gains
    float kp = 0.5;  //needs revision
    float ki = 0.3; //needs revision
    float kd = 0.1; // Derivative parts disabled

    // Static variables preserve their values between function calls
    // static float integral = 0.0;
    // static float previous_error = 0.0; // Derivative parts disabled

    // 1. Calculate the current error
    // float error = setpoint - pv;

    // 2. Calculate the integral term
    if (error < closeEnoughForIntegral){
      *integral += error * dt;
    }

    // 3. Calculate the derivative term (Disabled)
    // float derivative = (error - previous_error) / dt;

    // 4. Calculate total control output
    float control_output = (kp * error) + (ki * *integral); // Derivative parts disabled

    // 5. Save current error for the next cycle (Disabled)
    // previous_error = error;

    return control_output;
}

void sub_forward(uint8_t speed) {
  // Move the sub forward. Speed is a variable between 0 and 100, which maps to the pwm values between 155 and 255.
  if (speed > 100) {
    speed = 100;
    motor3.forward(speed + MIN_PWM_THRESHOLD);
    motor4.forward(speed + MIN_PWM_THRESHOLD);
  } else if (speed == 0) {
    // If speed is 0, stop the motors rather than setting the pwm so low they do not spin.
    motor3.stop();
    motor4.stop();
  }
}

void sub_backward(uint8_t speed) {
  // Move the sub backward. Speed is a variable between 0 and 100, which maps to the pwm values between 155 and 255.
  if (speed > 100) {
    speed = 100;
    motor3.backward(speed + MIN_PWM_THRESHOLD);
    motor4.backward(speed + MIN_PWM_THRESHOLD);
  } else if (speed == 0) {
    // If speed is 0, stop the motors rather than setting the pwm so low they do not spin.
    motor3.stop();
    motor4.stop();
  }
}

void sub_turn_left(uint8_t speed) {
  // Turn the sub to the left in place by spinning the motors in opposite directions at the same speed.
  // Once in the water, may need to add an offset value because the motors are more powerful forwards than backwards.
  if (speed > 100) {
    speed = 100;
    motor3.forward(speed + MIN_PWM_THRESHOLD); // Right motor goes forwards
    motor4.backward(speed + MIN_PWM_THRESHOLD); // Left motor goes backwards
  } else if (speed == 0) {
    // If speed is 0, stop the motors rather than setting the pwm so low they do not spin.
    motor3.stop();
    motor4.stop();
  }
}

void sub_turn_right(uint8_t speed) {
  // Turn the sub to the left in place by spinning the motors in opposite directions at the same speed.
  // Once in the water, may need to add an offset value because the motors are more powerful forwards than backwards.
  if (speed > 100) {
    speed = 100;
    motor3.backward(speed + MIN_PWM_THRESHOLD); // Right motor goes backwards
    motor4.forward(speed + MIN_PWM_THRESHOLD); // Left motor goes forwards
  } else if (speed == 0) {
    // If speed is 0, stop the motors rather than setting the pwm so low they do not spin.
    motor3.stop();
    motor4.stop();
  }
}

void sub_up(uint8_t speed) {
  if (speed > 100) {
    speed = 100;
    motor1.backward(speed + MIN_PWM_THRESHOLD); 
    motor2.backward(speed + MIN_PWM_THRESHOLD); 
  } else if (speed == 0) {
    // If speed is 0, stop the motors rather than setting the pwm so low they do not spin.
    motor1.stop();
    motor2.stop();
  }
}

void sub_down(uint8_t speed) {
  if (speed > 100) {
    speed = 100;
    motor1.forward(speed + MIN_PWM_THRESHOLD); 
    motor2.forward(speed + MIN_PWM_THRESHOLD);
  } else if (speed == 0) {
    // If speed is 0, stop the motors rather than setting the pwm so low they do not spin.
    motor1.stop();
    motor2.stop();
  }
}

void sub_translate_right(uint8_t speed){ // in case have to directly oppose a change in y. Likely to be very weak
  if (speed > 100){
    speed = 100;
    motor1.forward(speed);
    motor2.backward(speed);
  }
  else if (speed <= 0){
    motor1.stop();
    motor2.stop();
  }
}

void sub_shimmy_right(uint8_t speed){ //general way to go right by turning right, going forward, turning left

}

void sub_translate_left (uint8_t speed){ //in case have to directly oppose change in y. Likely to be very weak.
  if (speed > 100){
    speed = 100;
    motor1.backward(speed);
    motor2.forward(speed);
  }
  else if (speed <= 0){
    motor1.stop();
    motor2.stop();
  }
}

void sub_shimmy_left (uint8_t speed){ //general way to go left by turning left, going forward, turning right

}

void sub_stop() {
  motor1.stop();
  motor2.stop();
  motor3.stop();
  motor4.stop();
}