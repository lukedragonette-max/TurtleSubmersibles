#include <Arduino.h>


/*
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

HardwareSerial SensorSerial(2);  // use UART2

unsigned long lastTrigger = 0;
const int triggerInterval = 100;

uint8_t buf[4];
uint8_t idx = 0;

void setup() {
  Serial.begin(115200);                 // USB serial monitor
  SensorSerial.begin(115200, SERIAL_8N1, RXD2, TXD2);
  Serial.println("Waterproof ultrasonic sensor reader started...");
}

void loop() {

  // Send trigger byte at a fixed interval
  if (millis() - lastTrigger >= triggerInterval) {
    lastTrigger = millis();
    SensorSerial.write(TRIGGER_BYTE);

    delay(4);  // brief wait for sensor to start responding (matches reference timing)

    if (SensorSerial.available() > 0) {
      if (SensorSerial.read() == 0xFF) {
        uint8_t buf[4] = {0xFF, 0, 0, 0};

        // Wait briefly for remaining 3 bytes if not yet arrived
        unsigned long start = millis();
        int idx = 1;
        while (idx < 4 && millis() - start < 20) {
          if (SensorSerial.available()) {
            buf[idx++] = SensorSerial.read();
          }
        }

        if (idx == 4) {
          uint8_t checksum = (buf[0] + buf[1] + buf[2]) & 0xFF;

          if (checksum == buf[3]) {
            uint16_t distance_mm = (buf[1] << 8) | buf[2];

            if (distance_mm == 0 || distance_mm > 3000) {
              Serial.println("Out of range / no echo");
            } else {
              float distance_cm = distance_mm / 10.0;
              float distance_m  = distance_mm / 1000.0;
              Serial.printf("Distance: %u mm  (%.1f cm / %.2f m)\n",
                            distance_mm, distance_cm, distance_m);
            }
          } else {
            Serial.println("Checksum mismatch - discarding frame");
          }
        } else {
          Serial.println("Incomplete frame - timeout waiting for bytes");
        }
      }
    }
  }
}
