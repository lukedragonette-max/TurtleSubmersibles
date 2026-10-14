import time
from pathlib import Path
from picamera2 import Picamera2

OUT = Path("dataset/throughglassfirstbatch")
OUT.mkdir(parents=True, exist_ok=True)

N = 100          # total pictures
INTERVAL = 3     # seconds between pictures

cam = Picamera2()
config = cam.create_still_configuration(main={"size": (1920, 1080)})
cam.configure(config)
cam.start()
time.sleep(2)    # let auto exposure / white balance settle

for i in range(N):
    path = OUT / f"img_{i+100:03d}.jpg"
    cam.capture_file(str(path))
    print(f"{i + 1}/{N} saved {path}")
    time.sleep(INTERVAL)

cam.stop()