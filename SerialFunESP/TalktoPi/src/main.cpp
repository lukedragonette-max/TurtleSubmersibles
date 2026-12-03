#include <Arduino.h>
#include "../../../Position Control System/src/Motor.h"
#include "../../../Position Control System/src/IMU.h"
#include "../../../Position Control System/lib/FreeSixIMU/FreeSixIMU.h"
#include "DistanceSensor.h"
#include "../../../Position Control System/src/DistanceSensorFilter.h"
#include "../../../Position Control System/src/PID.h"
#include "SoftwareSerial.h"
// #include 
#include <string>
// #include "../../../Position Control System/src/Motor.cpp"

// void moveZ(u_int16_t target);

// Built-in LED pin for visual confirmation (usually GPIO 2 on most ESP32s)
const int LED_PIN = 2; 

// Make motor objects
// Positions are tenative for now, can be changed later as necessary. This enables us to make the functions to actually move the sub
// Right vertical motor
Motor motor1 = Motor(13, 12, 14, 1);
// Left vertical motor
Motor motor2 = Motor(25, 26, 27, 2); // White wire is having trobule carrying signal for this motor
// Right horizontal motor
Motor motor3 = Motor(23, 32, 33, 3);
// Left horizontal motor
Motor motor4 = Motor(19, 18, 5, 4);    

IMU imu(20);
float angles[3];
float yawFilter[8];
int rawAngles[3];

int imuFilterIndex = 0;

const int numSensors = 3;
DistanceSensor sensor1(16, 0, 1);  // Not hooked up yet, need to cannibalize one more // side sensors
DistanceSensor sensor2(16, 4, 2);  
DistanceSensor sensor3(16, 2, 3); 
uint16_t distance_mm[numSensors] = {0, 0, 0};
DistanceSensorFilter dsfilter1(5);
DistanceSensorFilter dsfilter2(5);
DistanceSensorFilter dsfilter3(5);

float ZcloseEnough = 15.0; //arbitrary point to stop moving

void setup() {
    // Open the primary USB Serial port at 115200 baud
    Serial.begin(115200);

    motor1.begin();
    motor2.begin();
    motor3.begin();
    motor4.begin();
    imu.init();
    
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    
    // Tiny delay to let the hardware stabilize
    delay(500); 
    Serial.println("--- ESP32 Ready. Waiting for Pi Data... ---");
}

void loop() {
    // motor4.forward(250);
    // motor1.stop();
    // Check if the Raspberry Pi sent something over USB
    if (Serial.available() > 0) {
        // Read the incoming string until it hits a newline character
        String dataFromPi = Serial.readStringUntil('\n');
        dataFromPi.trim(); // Clean up accidental whitespace

        // Turn on the LED to show data was received
        digitalWrite(LED_PIN, HIGH);

        // Echo the data right back to the Pi with a prefix
        Serial.print("ESP32 Echo: ");
        Serial.print(dataFromPi);

        int intdata = 0;
        u_int16_t dist1 = 0;
        u_int16_t dist2 = 0;
        u_int16_t dist3 = 0;

        // if (dataFromPi.toInt()){
        //     intdata = dataFromPi.toInt();
        // }
        // int intdata = dataFromPi.toInt();
        // Serial.print(" hehehe");

        // if (dataFromPi.equals("Motor1 forward")){
        //     motor1.forward(240);
        // }
        // else{
        //     motor3.forward(240);
        // }
        // if ((intdata >= 1000 + MIN_PWM_THRESHOLD) && (intdata <= 1255)){
        //     motor1.forward(intdata % 1000);
        // }

        // if (dataFromPi.equals("1")){
        //     motor1.forward(250);
        // }
        if (dataFromPi.equals("allon")){
            motor1.forward(255);
            motor2.forward(255);
            motor3.forward(255);
            motor4.forward(255);
        }

        // if(dataFromPi.substring(5).equals("moveZ")){ //to run moveZ, sendmoveZ###
        //     delay(10000); //give us a chance to submerge the dang thing
        //     moveZ(dataFromPi.substring(5).toInt()); //first 5 letters are the moveZ command, anything after that better be numbers
        // }

        if(dataFromPi.equals("l")){//I think 2 is front left, 4 is front right
            motor2.forward(250);
            motor4.backward(250);
        }
        if(dataFromPi.equals("r")){//turn right
            motor2.backward(250);
            motor4.forward(250);
        }
        if (dataFromPi.equals("f")){//go forward
            motor2.forward(250);
            motor4.forward(250);
        }
        if (dataFromPi.equals("b")){
            motor2.backward(250);
            motor4.backward(250);
        }
        if (dataFromPi.equals("u")){
            motor1.forward(250);
            motor3.forward(250);
        }
        if (dataFromPi.equals("d")){
            motor1.backward(250);
            motor3.backward(250);
        }
        // delay(5000);

        if (dataFromPi.equals("1")){
            motor1.forward(250);
        }

        if (dataFromPi.equals("2")){
            motor2.forward(250);
            // Serial.print("adding to line");
        }
        
        if (dataFromPi.equals("3")){
            motor3.forward(250);
        }

        if (dataFromPi.equals("4")){
            motor4.forward(250);
        }

        if (dataFromPi.equals("s")){//stop
            motor1.stop();
            motor2.stop();
            motor3.stop();
            motor4.stop();
            // delay(5000);
        }

        if (dataFromPi.equals("ds1")){
            Serial.print("testing ds 1 ");
            for (int i = 0; i<100; i++){
                bool s = sensor1.readSensor(dist1, 0);
                if (s){
                    Serial.print(dist1);
                }
                else{
                    Serial.print(" read failed");
                }
                delay(10);
            }
        }

        if (dataFromPi.equals("ds2")){
            Serial.print("testing ds2 ");
            for (int i = 0; i<100; i++){
                bool s = sensor1.readSensor(dist2, 0);
                if (s){
                    sensor1.readSensor(dist2, 0);
                    Serial.print(dist2);
                }
                else{
                    Serial.print("read failed");
                }
                delay(10);
            }            
        }

        if (dataFromPi.equals("ds3")){
            Serial.print("testing ds 3");
            for (int i = 0; i<100; i++){
                bool s = sensor1.readSensor(dist3, 0);
                if (s){
                    sensor1.readSensor(dist3, 0);
                    Serial.print(dist3);
                }
                else{
                    Serial.print("read failed");
                }
                delay(10);
            }
        }

        // if (dataFromPi.equals("pingimu")){
            // unsigned long start = millis();
            // imu.read_angles(angles);
            // while(millis() - start < 1000000){
                // imu.read_angles(angles);
                // yawFilter[imuFilterIndex] = angles[0]; // put yaw in it's spot 
                // imuFilterIndex = (imuFilterIndex + 1) % 8;
                // angles[0] = (yawFilter[0] + yawFilter[1] + yawFilter[2] + yawFilter[3] + yawFilter[4] + yawFilter[5] + yawFilter[6] + yawFilter[7])/8.0;
                // imu.printYawPitchRoll(angles); //arrays are pointers by default in cpp
                //angles = average of yawFilter values
            // }

            // imu.read_raw_angles(rawAngles);
            // imu.printRawValues(rawAngles);
        // }

        // if (dataFromPi.equals("rawimu")){
        //     unsigned long start = millis();
        //     while(millis() - start < 100000){
        //         imu.read_raw_angles(rawAngles);
        //         imu.printRawValues(rawAngles); //arrays are pointers by default in cpp
        //         delay(50);
        //     }
        // }

        // Turn off the LED after a brief moment
        // delay(100);
        // digitalWrite(LED_PIN, LOW);
        // delay(2000);
        // motor1.forward(0);
        // motor2.forward(0);
        // motor3.forward(0);
        // // motor4.forward(0);

        Serial.print("\n");
    }
}

// void moveZ(u_int16_t target){
//     bool success = 0;
//     while(!success){
//         //keep Imu fresh because why not
//         imu.read_raw_angles(rawAngles);

//         //read dist sensor several times
//         float avgReading = 0;
//         int goodReadings = 0;
//         u_int16_t reading = 0;
//         while (goodReadings < 5){
//             //print(" good reading ");
//             // bool notBogusReading = 1; //filter out infinites and zeros
//             if (sensor1.readSensor(reading, 0)){//which sensor is it idek. Interval set to 0 because idk what to put
//                 goodReadings++;
//                 dsfilter1.addReading(reading);
//             } 
//         }
//         avgReading = dsfilter1.getAverage();

//         //calculate distance - split by positive and negative
//         float error = target - avgReading;
//         if (std::abs(error) <= ZcloseEnough) {
//             motor1.stop();
//             motor3.stop();
//             success = 1;
//             break;
//         }

//         //in each case, set speed to a Proportional amount of the error for a brief period of time
//         if (error < 0){ //we are above target
//             motor1.forward(170 + 0); //add some amount based on error
//             motor3.forward(170 + 0); //add some amount based on error
//         }
//         else{
//             motor1.backward(170 + 0); // add some amount based on error
//             motor3.backward(170 + 0); // add some amount based on error
//         }
//         delay(10);
//     }
// }