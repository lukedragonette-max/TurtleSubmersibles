#ifndef PID_H
#define PID_H

#include <Arduino.h>
// Adding this class so that each direction can have its own PID weights. Z axis control should be pretty independent
// from X, Y, and yaw control, so hopefully that will be able to happen simultaneously.

class PID {
    private:
        float kp;
        float ki;
        float kd;

        float integral;
        float setPoint;
        unsigned long lastComputed;
        float lastError;
        float closeEnoughForIntegral;

       

    public:
        PID(float kp, float ki, float kd, float setPoint);
        void set(float setPoint);
        int8_t output(float error);

};

#endif