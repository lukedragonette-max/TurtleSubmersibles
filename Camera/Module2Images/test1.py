import time
from pathlib import Path
from picamera2 import Picamera2  # Fixed: Imported correct library name

# OUT = Path("dataset/waydownwego")
OUT = Path("dataset/underwater1105")
OUT.mkdir(parents=True, exist_ok=True)

N = 30           # total pictures
INTERVAL = 3     # seconds between pictures

cam = Picamera2()  # Initializes correctly now
config = cam.create_still_configuration(main={"size": (1920, 1080)})
cam.configure(config)
cam.start()
time.sleep(2)    # let auto exposure / white balance settle

for i in range(200, 200 + N):
    path = OUT / f"img_{i:03d}.jpg"
    cam.capture_file(str(path))
    print(f"Captured {i - 199}/{N} -> Saved to {path}") # Adjusted printout calculation to keep it simple
    time.sleep(INTERVAL)

cam.stop()
