// Motor.h
#ifndef Motor_H
#define Motor_H

#define DIRECTION_CHANGE_TIMEOUT 100 // Wait 100 ms before turning the motor on in the other direction
// Completely arbitrary number, probably should test what is reasonable
// Hopefully this will prevent the motors from constantly switching direction when very close to the target.
#define MIN_PWM_THRESHOLD 155 // if the pwm is not more than 160/255, then the motor will not spin.
// TODO: Should verify in the water once the motors are all on the sub.
// Also may need a forward threshold and a backward threshold 
#include <Arduino.h>



class Motor {
    private:
        uint8_t enable_pin;
        uint8_t in1;
        uint8_t in2; 
        uint8_t channel; // PWM Channel
        bool current_forward = false;
        bool current_backward = false;
        bool last_direction; // true means forward, false means backward
        unsigned long last_direction_change = 0;
        
    public:

        // Constructor
        Motor(uint8_t enable_pin, uint8_t in1, uint8_t in2, uint8_t channel);
        void begin();
        void forward(uint8_t pwm);
        void backward(uint8_t pwm);
        void stop();
        

        //int readAltitude();
        


};

#endif