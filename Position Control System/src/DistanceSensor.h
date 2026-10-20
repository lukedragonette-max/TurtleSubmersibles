#ifndef DistanceSensor_H
#define DistanceSensor_H

#include <Arduino.h>
#include <SoftwareSerial.h>



class DistanceSensor {
    private:
        uint8_t rx_pin;
        uint8_t tx_pin;
        uint8_t id_num;
        HardwareSerial sensorSerial;
        SoftwareSerial triggerSerial;
        
        unsigned long last_read;
        
    public:

        // Constructor
        DistanceSensor(uint8_t rx_pin, uint8_t tx_pin, uint8_t id_num);
        bool readSensor(uint16_t &distance_mm, uint16_t interval);
        
        
};



#endif