#ifndef IMU_H 
#define IMU_H

#include <Arduino.h>
#include <FreeSixIMU.h>
#include <DFRobot_BMP280.h>
#include <DFRobot_QMC5883.h>


class IMU {
    private:
        FreeSixIMU sixDOF;
        DFRobot_BMP280_IIC bmp280;
        uint8_t interval;
        unsigned long last_read;
        
    public:

        // Constructor
        IMU(uint8_t interval);
        void init();
        void read_angles(float * angles);
        void printYawPitchRoll(float * angles);
        void printRawValues(int * angles);
        void read_raw_angles(int * angles);
        float readTemperature();
        int readPressure();
        //int readAltitude();
        


};

#endif