#include "DistanceSensorFilter.h"

DistanceSensorFilter::DistanceSensorFilter(uint8_t size) 
    : size(std::min((uint8_t) 5, size)) 
{
    for (int x = 0; x < this->size; x++) {
        readings[x] = 0; // Fill the array with dummy values of 0
    }
}

void DistanceSensorFilter::addReading(uint16_t reading) {
    readings[curr] = reading; 
    curr = (curr + 1) % size; 
}

float DistanceSensorFilter::getAverage(){
    int avg = 0;
    
    for (int x = 0; x < size; x++) {
        avg += readings[x];
    }
    return ((float) avg) / size;
}