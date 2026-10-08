from picamera2 import Picamera2
from libcamera import controls
import time

# Initialize the camera
picam2 = Picamera2()

# Start preview window and enable continuous autofocus
picam2.start(show_preview=True)
picam2.set_controls({"AfMode": controls.AfModeEnum.Continuous})

print("Camera feed started. Press Ctrl+C to stop.")

try:
    while True:
        time.sleep(1)
except KeyboardInterrupt:
    picam2.stop()
    print("Camera stopped.")