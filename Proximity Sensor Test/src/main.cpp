#include <Arduino.h>

/*
  Single IP68 ultrasonic sensor test

  Sensor TX -> ESP32 GPIO16
  Sensor RX -> ESP32 GPIO4
  Sensor GND -> ESP32 GND

  Test only ONE sensor at a time. Do not connect multiple sensor TX lines
  together on GPIO16 unless you use a UART multiplexer.
*/

#define RXD2 16
#define TXD2 2
#define TRIGGER_BYTE 0x55

HardwareSerial SensorSerial(2);

void setup() {
  pinMode(0, OUTPUT);
  pinMode(2, OUTPUT);
  pinMode(4, OUTPUT);

  digitalWrite(0, HIGH);
  digitalWrite(2, HIGH);
  digitalWrite(4, HIGH);

  delay(500);

  pinMode(RXD2, INPUT);
  delay(100);
  Serial.begin(115200);
  delay(500);

  // No internal pull-up or pull-down
  pinMode(SENSOR_RX, INPUT);

  SensorSerial.begin(
    115200,
    SERIAL_8N1,
    SENSOR_RX,
    SENSOR_TX
  );

  delay(1000);

  // Discard startup garbage
  while (SensorSerial.available()) {
    SensorSerial.read();
  }

  Serial.println("UART initialized");
}

void loop() {
  static uint32_t lastPrint = 0;

  while (SensorSerial.available()) {
    uint8_t b = SensorSerial.read();
    Serial.printf("RX: %02X\n", b);
  }

  if (millis() - lastPrint >= 500) {
    lastPrint = millis();

    Serial.printf(
      "GPIO16 level=%d, UART bytes available=%d\n",
      digitalRead(SENSOR_RX),
      SensorSerial.available()
    );

    SensorSerial.write(0x55);
    SensorSerial.flush();
  }
}