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

class DistanceSensorFilter { //ping "size" times before using
    private:
        uint8_t size;
        uint16_t readings[5]; // Added missing semicolon
        uint8_t curr = 0;

    public:
        DistanceSensorFilter(uint8_t size) : size(std::min((uint8_t)5, size)) {
            for (int x = 0; x < this->size; x++) {
                readings[x] = 100;
            }
        }

        int addReadingGetAverage(uint16_t reading) {
            readings[curr] = reading; 
            curr = (curr + 1) % size; 
            
            int avg = 0;
            
            for (int x = 0; x < size; x++) {
                avg += readings[x];
            }
            return avg / size;
        }
    }; 

#endif