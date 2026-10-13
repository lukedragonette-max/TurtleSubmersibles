// Motor.cpp

#include "Motor.h"

Motor::Motor(uint8_t enable_pin, uint8_t in1, uint8_t in2, uint8_t channel) {
    this->enable_pin = enable_pin;
    this->in1 = in1;
    this->in2 = in2;
    this->channel = channel;
    pinMode(in1, OUTPUT);
    pinMode(in2, OUTPUT);
    ledcSetup(channel, 10000, 8); // 10 kHz, 8 bits of PWM resolution
    ledcAttachPin(enable_pin, channel);

}

void Motor::forward(uint8_t pwm) {
    
    ledcWrite(channel, pwm);
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
}

void Motor::backward(uint8_t pwm) {
    ledcWrite(channel, pwm);
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
}

void Motor::stop() {
    ledcWrite(channel, 0);
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
}
