import time
import serial
import sys

POSSIBLE_PORTS = ['/dev/ttyUSB0', '/dev/ttyACM0', '/dev/ttyUSB1']
BAUD_RATE = 115200
ser = None

# Find the ESP32 port
for port in POSSIBLE_PORTS:
    try:
        ser = serial.Serial(port, BAUD_RATE, timeout=1)
        print(f"Connected successfully to ESP32 on port: {port}")
        break
    except (serial.SerialException, FileNotFoundError):
        continue

if not ser:
    print("Error: Could not find the ESP32.")
    sys.exit(1)

time.sleep(2)
ser.reset_input_buffer()

print("\n=== Interactive Serial Test ===")
print("Type a message or hit a key, then press ENTER to send.")
print("Type 'exit' to quit.\n")

try:
    while True:
        # Prompt the user for input
        user_input = input("You type: ")
        
        if user_input.strip().lower() == 'exit':
            break
            
        if not user_input:
            continue

        # Append a newline character so the ESP32 knows the line ended
        payload = user_input + "\n"
        
        # Send data to ESP32
        ser.write(payload.encode('utf-8'))
        
        # Give the ESP32 a brief moment to process and reply
        time.sleep(0.05)
        
        # Read the echo response back from the ESP32
        if ser.in_waiting > 0:
            # while(True):
            # while(ser.in_waiting > 0):
                response = ser.readline().decode('utf-8', errors='replace').strip()
                print(f"Pi Received: {response}")
        else:
            print("Pi Received: No response back from ESP32.")
            
        print("-" * 30)

except KeyboardInterrupt:
    pass
finally:
    if ser:
        ser.close()
        print("\nSerial port closed cleanly.")
