import time
import serial
import sys

# Standard USB serial port targets for an ESP32 connected to a Pi
# We will check both common names automatically
POSSIBLE_PORTS = ['/dev/ttyUSB0', '/dev/ttyACM0', '/dev/ttyUSB1']
BAUD_RATE = 115200

ser = None

# Automatically find which port the ESP32 grabbed
for port in POSSIBLE_PORTS:
    try:
        ser = serial.Serial(port, BAUD_RATE, timeout=2)
        print(f"Connected successfully to ESP32 on port: {port}")
        break
    except (serial.SerialException, FileNotFoundError):
        continue

if not ser:
    print("Error: Could not find the ESP32 on any expected USB port.")
    print("Check your physical connection or run 'ls /dev/tty*' to find it.")
    sys.exit(1)

# Allow the ESP32 a moment to boot/reset after the connection opens
time.sleep(2)
ser.reset_input_buffer()

print("Starting transmission loop. Press Ctrl+C to stop.\n")

counter = 0
try:
    while True:
        # Construct a simple payload string
        payload = f"Ping {counter}\n"
        print(f"Pi Sending: {payload.strip()}")
        
        # Send to ESP32 (must be encoded to bytes)
        ser.write(payload.encode('utf-8'))
        
        # Wait a brief moment for the ESP32 to compute and respond
        time.sleep(0.1)
        
        # Read the echo response back from the ESP32
        if ser.in_waiting > 0:
            response = ser.readline().decode('utf-8').strip()
            print(f"Pi Received: {response}")
        else:
            print("Pi Received: No response back from ESP32.")
            
        print("-" * 30)
        counter += 1
        time.sleep(2) # Send a ping every 2 seconds

except KeyboardInterrupt:
    print("\nStopping script...")
finally:
    if ser:
        ser.close()
        print("Serial port closed cleanly.")