#pragma once

#include <Arduino.h>
#include <HardwareSerial.h>

class DistanceSensor {
public:
    DistanceSensor(uint8_t rx_pin, uint8_t tx_pin, uint8_t id_num);
    bool readSensor(uint16_t &distance_mm, uint16_t interval = 0);

private:
    // Single shared hardware UART used by every DistanceSensor instance.
    // Its TX pin is remapped (via the ESP32 GPIO matrix) to whichever
    // sensor is being triggered; RX stays on the shared bus (pin 16).
    static HardwareSerial sensorSerial;
    static uint8_t active_tx_pin;
    static uint8_t active_rx_pin;

    uint8_t rx_pin;
    uint8_t tx_pin;
    uint8_t id_num;
    unsigned long last_read;

    // Re-points the shared UART at this sensor's rx/tx pins if it isn't
    // already there. No-op (and no re-init cost) on repeated reads of
    // the same sensor.
    void selectLink();
};
