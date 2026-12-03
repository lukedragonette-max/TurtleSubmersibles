
#include "DistanceSensor.h"

#define TRIGGER_BYTE 0x55

// One real UART shared by every sensor; its TX pin gets remapped per-read.
HardwareSerial DistanceSensor::sensorSerial(2);
uint8_t DistanceSensor::active_tx_pin = 255; // sentinel: not yet linked
uint8_t DistanceSensor::active_rx_pin = 255;

DistanceSensor::DistanceSensor(uint8_t rx_pin, uint8_t tx_pin, uint8_t id_num)
    :   rx_pin(rx_pin),
        tx_pin(tx_pin),
        id_num(id_num)
{
    last_read = 0;
}

void DistanceSensor::selectLink() {
    if (active_tx_pin == tx_pin && active_rx_pin == rx_pin) {
        return; // UART is already pointed at this sensor's pins
    }

    // Re-begin the shared hardware UART, remapping TX (and RX, in case it
    // ever differs) to this sensor's pins via the GPIO matrix.
    sensorSerial.end();
    sensorSerial.begin(115200, SERIAL_8N1, rx_pin, tx_pin);

    active_tx_pin = tx_pin;
    active_rx_pin = rx_pin;
}

bool DistanceSensor::readSensor(uint16_t &distance_mm, uint16_t interval) {
    if (last_read + interval < millis()) {
        selectLink();

        // Send trigger byte
        sensorSerial.write(TRIGGER_BYTE);
        unsigned long start = millis();
        while (sensorSerial.available() == 0 && millis() - start < 30) {
            // waiting for response
        }

        if (sensorSerial.available() == 0) return false;
        //Serial.println("Serial available");
        if (sensorSerial.read() != 0xFF) return false;
        //Serial.println("Found 0xFF");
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
