#include <Arduino.h>
#include <SoftwareSerial.h>


/*
  Three sensors share one RX uart line and are triggered with individual tx lines
  Switch through each sensor several times per second

  IP68 Waterproof Ultrasonic Sensor (A02YYUW-style, UART, 3m range) + ESP32
  ---------------------------------------------------------------------
  Wiring:
    Sensor VCC -> 5V (check your module; some accept 3.3-5V)
    Sensor GND -> GND
    Sensor TX  -> ESP32 GPIO16 (RX2)
    Sensor RX  -> ESP32 GPIO17 (TX2)  (optional, only if triggering manually)


  The sensor free-runs at ~9600 baud, sending a 4-byte frame every ~100-300ms:
    [0] 0xFF        header
    [1] Dist_H      distance high byte (mm)
    [2] Dist_L      distance low byte (mm)
    [3] checksum    (0xFF + Dist_H + Dist_L) & 0xFF

    
*/

#define RXD2 16   // ESP32 pin receiving sensor's TX
#define TXD2 17   // ESP32 pin -> sensor's RX (not required in auto mode)

#define TRIGGER_BYTE 0x55
#define TRIGGER_INTERVAL 150
#define NUM_SENSORS 3

const int triggerPins[NUM_SENSORS] = {4, 5, 18};

HardwareSerial SensorSerial(2);  // use UART2
SoftwareSerial* triggerSerial[NUM_SENSORS];

unsigned long lastTrigger = 0;
const int triggerInterval = 100;
int currentSensor = 0;

uint8_t buf[4];
uint8_t idx = 0;
bool readSensorFrame(uint16_t &distance_mm) {
  unsigned long start = millis();
   while (SensorSerial.available() == 0 && millis() - start < 30) {
    // waiting for response
  }
  if (SensorSerial.available() == 0) return false;

  if (SensorSerial.read() != 0xFF) return false;

  uint8_t buf[4] = {0xFF, 0, 0, 0};
  int idx = 1;
  start = millis();
  while (idx < 4 && millis() - start < 20) {
    if (SensorSerial.available()) {
      buf[idx++] = SensorSerial.read();
    }
  }
  if (idx != 4) return false;

  uint8_t checksum = (buf[0] + buf[1] + buf[2]) & 0xFF;
  if (checksum != buf[3]) return false;

  distance_mm = (buf[1] << 8) | buf[2];
  return true;
}
}

void setup() {
  Serial.begin(115200);                 // USB serial monitor
  SensorSerial.begin(115200, SERIAL_8N1, RXD2, -1);
  for (int i = 0; i < NUM_SENSORS; i++) {
     // dummy RX pin (unused, pick any free GPIO or reuse -1 not allowed by lib, use a spare pin)
    triggerSerial[i] = new SoftwareSerial(34 + i, triggerPins[i]); // RX unused (input-only pins 34-36 are safe dummies)
    triggerSerial[i]->begin(115200);
  }
  Serial.println("Waterproof ultrasonic sensor reader started...");

}

void loop() {

  // Send trigger byte at a fixed interval
  if (millis() - lastTrigger >= triggerInterval) {
    lastTrigger = millis();
    SensorSerial.write(TRIGGER_BYTE);

    // Flush any stale bytes before triggering
    while (SensorSerial.available()) SensorSerial.read();

    // Trigger only the current sensor
    triggerSerial[currentSensor]->write(TRIGGER_BYTE);

    delay(4);  // brief wait for sensor to start responding

    uint16_t distance_mm;
    if (readSensorFrame(distance_mm)) {
      if (distance_mm == 0 || distance_mm > 3000) {
        Serial.printf("Sensor %d: Out of range / no echo\n", currentSensor + 1);
      } else {
        float distance_cm = distance_mm / 10.0;
        float distance_m  = distance_mm / 1000.0;
        Serial.printf("Sensor %d -> Distance: %u mm (%.1f cm / %.2f m)\n",
                      currentSensor + 1, distance_mm, distance_cm, distance_m);
      }
    } else {
      Serial.printf("Sensor %d: No valid frame (timeout/checksum fail)\n", currentSensor + 1);
    }

    // Move to next sensor for the next cycle
    currentSensor = (currentSensor + 1) % NUM_SENSORS;
  }
}
