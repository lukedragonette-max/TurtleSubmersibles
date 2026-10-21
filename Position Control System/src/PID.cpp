
#include "PID.h"

PID::PID(float kp, float ki, float kd, float setPoint) 
    : kp(kp), ki(ki), kd(kd), setPoint(setPoint)    
{
    integral = 0;
    lastComputed = 0;
    closeEnoughForIntegral = __FLT32_MAX__;
    lastError = 0;
}

void PID::set(float setPoint) {
    this->setPoint = setPoint;
    integral = 0;
    lastComputed = micros();
    lastError = 0;
}

int8_t PID::output(float error) {
    unsigned long interval = micros() - lastComputed;
    float dt = interval * 10e-6; // Get the time difference in seconds
    
    float dE = (error - lastError) / dt; 

    if(error < closeEnoughForIntegral) // TODO If close enough for integral, added in the future
    integral += error * dt;

    float control_output = (kp * error) + (ki * integral) + (kd * dE);
    // Map this output to a speed between 0 and 100 for sub directions
    int8_t speed = (int) control_output;
    if (speed < -100) {
        speed = -100;
    } else if (speed > 100) {
        speed = 100;
    }
    lastError = error;
    lastComputed = micros();
    return speed;
}




