#ifndef DistanceSensorFilter_H
#define DistanceSensorFilter_H

#include <Arduino.h>


class DistanceSensorFilter { //ping "size" times before using
    private:
        uint8_t size;
        uint16_t readings[5];
        uint8_t curr = 0;

    public:
        DistanceSensorFilter(uint8_t size);
        void addReading(uint16_t reading);
        float getAverage();
    }; 
#endif