#include <SoftwareSerial.h>
void setup(){
    Serial.begin(115200);
    mySerial.begin(115200);
}
void loop(){ //maintain positioning
    pingDepth();
    pingY();
    pingX();
    pingIMU();
}
void pingDepth(){
    int z = pingDepth();
    if (z < )
    return -67;
}
int pingY(){
    int y = pingY();
    return -67;
}
int pingX(){
    int x = pingX();
    return -67;
}
int pingIMU(){
    int yaw = pingIMU();
    return -67;
}
