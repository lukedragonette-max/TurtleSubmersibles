// Motor.h
#ifndef Motor_H
#define Motor_H

#include <Arduino.h>



class Motor {
    private:
        uint8_t enable_pin;
        uint8_t in1;
        uint8_t in2; 
        uint8_t channel; // PWM Channel
        
    public:

        // Constructor
        Motor(uint8_t enable_pin, uint8_t in1, uint8_t in2, uint8_t channel);
        void forward(uint8_t pwm);
        void backward(uint8_t pwm);
        void stop();
        

        //int readAltitude();
        


};

#endif