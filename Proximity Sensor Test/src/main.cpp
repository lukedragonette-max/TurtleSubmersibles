#include <Arduino.h>

#define TEST_PIN 2

void setup() {
  pinMode(TEST_PIN, OUTPUT);
}

void loop() {
  digitalWrite(TEST_PIN, HIGH);
  delayMicroseconds(500);
  digitalWrite(TEST_PIN, LOW);
  delayMicroseconds(500);
}