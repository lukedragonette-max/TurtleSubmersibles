#include <Arduino.h>

// Built-in LED pin for visual confirmation (usually GPIO 2 on most ESP32s)
const int LED_PIN = 2; 

void setup() {
    // Open the primary USB Serial port at 115200 baud
    Serial.begin(115200);
    
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    
    // Tiny delay to let the hardware stabilize
    delay(500); 
    Serial.println("--- ESP32 Ready. Waiting for Pi Data... ---");
}

void loop() {
    // Check if the Raspberry Pi sent something over USB
    if (Serial.available() > 0) {
        // Read the incoming string until it hits a newline character
        String dataFromPi = Serial.readStringUntil('\n');
        dataFromPi.trim(); // Clean up accidental whitespace

        // Turn on the LED to show data was received
        digitalWrite(LED_PIN, HIGH);

        // Echo the data right back to the Pi with a prefix
        Serial.print("ESP32 Echo: ");
        Serial.println(dataFromPi);

        // Turn off the LED after a brief moment
        delay(100);
        digitalWrite(LED_PIN, LOW);
    }
}