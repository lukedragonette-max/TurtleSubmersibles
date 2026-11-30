// Motor.cpp

#include "Motor.h"

Motor::Motor(uint8_t enable_pin, uint8_t in1, uint8_t in2, uint8_t channel) {
    this->enable_pin = enable_pin;
    this->in1 = in1;
    this->in2 = in2;
    this->channel = channel;
    // pinMode(in1, OUTPUT);
    // pinMode(in2, OUTPUT);
    // ledcAttachChannel(enable_pin, 10000, 8, channel); // 10 kHz, 8 bits of PWM resolution
    // ledcWriteChannel(channel, 0); // Start the motor stopped.

}

void Motor::begin(){
    pinMode(in1, OUTPUT);
    pinMode(in2, OUTPUT);
    ledcAttachChannel(enable_pin, 10000, 8, channel); // 10 kHz, 8 bits of PWM resolution
    ledcWriteChannel(channel, 0); // Start the motor stopped.
    Serial.println("Beginning motor");
}

void Motor::forward(uint8_t pwm) {
    // If the motor was already spinning this direction, then update the speed.
    ledcWriteChannel(channel, pwm);
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    /*if (current_forward) {
        ledcWriteChannel(channel, pwm);
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
        // If the pwm signal is too low, then the motor will stop
        // so we need the software to know that the motor is stopped. 
        if (pwm < MIN_PWM_THRESHOLD) {
            current_forward = false;
        } else {
            last_direction = true;
            current_forward = true;
            current_backward = false; // Motor can only spin one direction at a time.
        }
        return;
    }
    // If the motor has not changed direction too recently spin the motor. 
    // Otherwise, ignore the command

    if (!last_direction && last_direction_change + DIRECTION_CHANGE_TIMEOUT < millis()) {
        ledcWriteChannel(channel, pwm);
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
        current_forward = true;
        current_backward = false;
        last_direction = true;
    }*/
    
}

void Motor::backward(uint8_t pwm) {
    ledcWriteChannel(channel, pwm);
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);

    // if (current_backward) {
    //     ledcWriteChannel(channel, pwm);
    //     digitalWrite(in1, LOW);
    //     digitalWrite(in2, HIGH);
    //     if (pwm < MIN_PWM_THRESHOLD) {
    //         current_backward = false;
    //     } else {
    //         last_direction = false;
    //         current_backward = true;
    //         current_forward = false;
    //     }
    //     return;
    // }

    // if (last_direction && last_direction_change + DIRECTION_CHANGE_TIMEOUT < millis()) {
    //     ledcWriteChannel(channel, pwm);
    //     digitalWrite(in1, HIGH);
    //     digitalWrite(in2, LOW);
    //     current_forward = false;
    //     current_backward = true;
    //     last_direction = false;
    // }
    
}

void Motor::stop() {
    ledcWriteChannel(channel, 0);
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    current_forward = false;
    current_backward = false;
}
