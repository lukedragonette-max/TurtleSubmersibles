
#include "DistanceSensor.h"

#include <SoftwareSerial.h>

#define TRIGGER_BYTE 0x55

DistanceSensor::DistanceSensor(uint8_t rx_pin, uint8_t tx_pin, uint8_t id_num) 
    :   sensorSerial(rx_pin, 16),
        triggerSerial(2),
        rx_pin(rx_pin),
        tx_pin(tx_pin),
        id_num(id_num)
{
    pinMode(tx_pin, OUTPUT);
    pinMode(rx_pin, INPUT);
    last_read = 0;
    sensorSerial.begin(115200);
    triggerSerial.begin(115200, SERIAL_8N1, -1, tx_pin);   
}


bool DistanceSensor::readSensor(uint16_t &distance_mm, uint16_t interval) {
    //Serial.println("readSensor called");
    if (last_read + interval < millis()) {
        //Serial.println("Sending trigger byte");
        // Send trigger byte
        triggerSerial.write(TRIGGER_BYTE);
        unsigned long start = millis();
        while (sensorSerial.available() == 0 && millis() - start < 30) {
            // waiting for response
        }

        if (sensorSerial.available() == 0) {
            //Serial.println("Sensor timeout");
            return false;
        }
        Serial.println("Serial available");
        if (sensorSerial.read() != 0xFF) return false;
        Serial.println("Found 0xFF");
        uint8_t buf[4] = {0xFF, 0, 0, 0};
        int idx = 1;
        start = millis();
        while (idx < 4 && millis() - start < 20) {
            if (sensorSerial.available()) {
            buf[idx++] = sensorSerial.read();
            }
        }
        if (idx != 4) return false;

        uint8_t checksum = (buf[0] + buf[1] + buf[2]) & 0xFF;
        if (checksum != buf[3]) return false;

        distance_mm = (buf[1] << 8) | buf[2];
        last_read = millis();
        return true;
    }
    return false;
}
