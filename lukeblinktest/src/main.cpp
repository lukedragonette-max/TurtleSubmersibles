#include <Arduino.h>
#define LED_PIN 2

// put function declarations here:
int myFunction(int, int);

void setup() {
  // put your setup code here, to run once:
  int result = myFunction(2, 3);
  
  Serial.begin(115200);
  delay(2000);
  pinMode(LED_PIN, OUTPUT);
  Serial.println("ESP32 Test Code Started");
}

void loop() {
  // put your main code here, to run repeatedly:
  for (int i=0; i<10; i++){
    digitalWrite(2, HIGH);
    delay(1000);
    digitalWrite(2, LOW);
    delay(1000); 
    Serial.println("LED toggled");
  }
  
}

// put function definitions here:
int myFunction(int x, int y) {
  return x + y;
}
