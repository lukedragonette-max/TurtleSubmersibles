#ifndef DistanceSensorFilter_H
#define DistanceSensorFilter_H

#include <Arduino.h>


class DistanceSensorFilter { //ping "size" times before using
    private:
        uint8_t size;
        uint16_t readings[5]; // Added missing semicolon
        uint8_t curr = 0;

    public:
        DistanceSensorFilter(uint8_t size);
        int addReadingGetAverage(uint16_t reading);
    }; 
#endif