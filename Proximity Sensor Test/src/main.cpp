#include <Arduino.h>

#define SENSOR_RX 16
#define SENSOR_TX 4

HardwareSerial SensorSerial(2);

void setup() {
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