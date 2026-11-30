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
<<<<<<< HEAD
#define TXD2 2
=======
#define TXD2 0
>>>>>>> ded3aad (Fixed sensor reading)
#define TRIGGER_BYTE 0x55

HardwareSerial SensorSerial(2);

const unsigned long triggerInterval = 150;
const unsigned long printInterval = 250;

unsigned long lastTrigger = 0;
unsigned long lastPrint = 0;

uint8_t buf[4] = {0, 0, 0, 0};
uint8_t idx = 0;

unsigned long totalBytes = 0;
unsigned long validFrames = 0;
unsigned long badFrames = 0;
unsigned long incompleteResponses = 0;

uint8_t lastByte = 0;
uint8_t lastFrame[4] = {0, 0, 0, 0};
uint16_t lastDistanceMm = 0;
bool haveValidDistance = false;
bool responsePending = false;

void resetFrameParser() {
  idx = 0;
}

void processByte(uint8_t value) {
  totalBytes++;
  lastByte = value;

  if (idx == 0) {
    if (value == 0xFF) {
      buf[0] = value;
      idx = 1;
    }
    return;
  }

  buf[idx++] = value;

  if (idx < 4) {
    return;
  }

  uint8_t expectedChecksum =
      (uint8_t)(buf[0] + buf[1] + buf[2]);

  if (buf[3] == expectedChecksum) {
    memcpy(lastFrame, buf, sizeof(lastFrame));

    lastDistanceMm =
        ((uint16_t)buf[1] << 8) | buf[2];

    haveValidDistance = true;
    validFrames++;
    responsePending = false;
    resetFrameParser();
    return;
  }

  badFrames++;

  // Preserve a possible 0xFF inside the failed candidate.
  idx = 0;
  for (uint8_t i = 1; i < 4; i++) {
    if (buf[i] == 0xFF) {
      buf[0] = 0xFF;
      idx = 1;
      break;
    }
  }
}

void printStatus() {
  Serial.printf(
      "RX=%lu | Last=0x%02X | Frame=%02X %02X %02X %02X | "
      "Valid=%lu | Bad=%lu | Incomplete=%lu | ",
      totalBytes,
      lastByte,
      lastFrame[0],
      lastFrame[1],
      lastFrame[2],
      lastFrame[3],
      validFrames,
      badFrames,
      incompleteResponses);

  if (haveValidDistance) {
    Serial.printf(
        "Distance=%u mm (%.1f cm)\n",
        lastDistanceMm,
        lastDistanceMm / 10.0f);
  } else {
    Serial.println("Distance=none yet");
  }
}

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


  // Hardware UART2: RX on GPIO16, TX on GPIO4.
  SensorSerial.begin(115200, SERIAL_8N1, RXD2, TXD2);

  

  Serial.println();
  Serial.println("Single ultrasonic sensor UART test");
  Serial.println("Sensor TX -> GPIO16, Sensor RX -> GPIO4");
}

void loop() {
  unsigned long now = millis();

  // Always drain the UART first so incoming bytes are not lost.
  while (SensorSerial.available() > 0) {
    processByte((uint8_t)SensorSerial.read());
  }

  // Send one trigger at a time.
  if (now - lastTrigger >= triggerInterval) {
    lastTrigger = now;

    SensorSerial.write(TRIGGER_BYTE);
    SensorSerial.flush();
    responsePending = true;
  }

  // If a partial frame remains too long, discard it and resynchronize.
  static unsigned long partialFrameStarted = 0;

  if (idx != 0 && partialFrameStarted == 0) {
    partialFrameStarted = now;
  }

  if (idx == 0) {
    partialFrameStarted = 0;
  } else if (now - partialFrameStarted > 30) {
    incompleteResponses++;
    resetFrameParser();
    partialFrameStarted = 0;
  }

  if (now - lastPrint >= printInterval) {
    lastPrint = now;
    printStatus();
  }
}
