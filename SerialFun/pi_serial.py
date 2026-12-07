# import time
# import serial
# import sys

# POSSIBLE_PORTS = ['/dev/ttyUSB0', '/dev/ttyACM0', '/dev/ttyUSB1']
# BAUD_RATE = 115200
# ser = None

# # Find the ESP32 port
# for port in POSSIBLE_PORTS:
#     try:
#         ser = serial.Serial(port, BAUD_RATE, timeout=1)
#         print(f"Connected successfully to ESP32 on port: {port}")
#         break
#     except (serial.SerialException, FileNotFoundError):
#         continue

# if not ser:
#     print("Error: Could not find the ESP32.")
#     sys.exit(1)

# time.sleep(2)
# ser.reset_input_buffer()

# print("\n=== Interactive Serial Test ===")
# print("Type a message or hit a key, then press ENTER to send.")
# print("Type 'exit' to quit.\n")

# try:
#     while True:
#         # Prompt the user for input
#         user_input = input("You type: ")
        
#         if user_input.strip().lower() == 'exit':
#             break
            
#         if not user_input:
#             continue

#         # Append a newline character so the ESP32 knows the line ended
#         payload = user_input + "\n"
        
#         # Send data to ESP32
#         ser.write(payload.encode('utf-8'))
        
#         # Give the ESP32 a brief moment to process and reply
#         time.sleep(0.05)
        
#         # Read the echo response back from the ESP32
#         if ser.in_waiting > 0:
#             # while(True):
#             # while(ser.in_waiting > 0):
#                 response = ser.readline().decode('utf-8', errors='replace').strip()
#                 print(f"Pi Received: {response}")
#         else:
#             print("Pi Received: No response back from ESP32.")
            
#         print("-" * 30)

# except KeyboardInterrupt:
#     pass
# finally:
#     if ser:
#         ser.close()
#         print("\nSerial port closed cleanly.")

#!/usr/bin/env python3
"""
Headless Pi <-> ESP32 controller. No stdin needed, so it survives nohup / logout.

Run:   nohup python3 pi_serial.py > /dev/null 2>&1 &
Watch: tail -f ~/sub_logs/run_*.log      (newest log)
Stop:  pkill -TERM -f pi_serial.py       (sends 'stop' to the ESP before exiting)

Edit MISSION below, or write your own autonomous() routine.
"""
import collections
import glob
import logging
import os
import signal
import sys
import threading
import time

import serial

BAUD = 115200
PORTS = ["/dev/ttyUSB0", "/dev/ttyUSB1", "/dev/ttyACM0"]
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(SCRIPT_DIR, "sub_logs")

# ---------------------------------------------------------------------------
# What to do after start. Step types:
#   ("send", "cmd")                      fire and forget
#   ("expect", "cmd", "substr", secs)    send, wait for a reply line containing substr
#   ("wait", secs)                       sleep (still logging ESP output)
#   ("auto", secs)                       run autonomous() for secs seconds
# ESP motor commands self-stop after 10 s, so long motions must be re-sent.
# 'dance' blocks the ESP for ~19 s (it uses delay()), so wait that long after it.
# ---------------------------------------------------------------------------
MISSION = [
    # ("expect", "ping", "OK ping", 3),
    # ("send", "imu"),
    # ("wait", 2),
    # ("send", "imu off"),
    # ("send", "sensors"),
    # ("wait", 2),
    # ("send", "sensors off"),
    # ("send", "dance"),
    # ("wait", 25),
    # ("auto", 60),
    ("send", "dance"),
    ("wait", 25),
]


def autonomous(link, duration):
    """Example closed loop using the latest sensor data. Replace with real logic."""
    link.send("sensors")
    end = time.time() + duration
    while time.time() < end and not link.stop_event.is_set():
        d = link.latest.get("sensor1")  # distance_mm from distance sensor 1
        if d is not None:
            log.info("autonomous: sensor1=%s mm", d)
            # e.g. if d < 300: link.send("move up 150")
        time.sleep(0.25)
    link.send("sensors off")


log = logging.getLogger("pi")


class EspLink:
    def __init__(self):
        self.ser = None
        self.stop_event = threading.Event()
        self.cond = threading.Condition()
        self.lines = collections.deque(maxlen=2000)  # (seq, text)
        self.seq = 0
        self.latest = {}  # newest parsed values, e.g. "sensor1" -> mm, "imu" -> dict

    # ---- connection ----
    def connect(self, retries=30):
        for attempt in range(retries):
            for port in PORTS + sorted(glob.glob("/dev/ttyUSB*")):
                try:
                    s = serial.Serial()
                    s.port, s.baudrate, s.timeout = port, BAUD, 0.2
                    s.dtr = False  # avoid resetting the ESP32 on open
                    s.rts = False
                    s.open()
                    self.ser = s
                    log.info("connected on %s", port)
                    return
                except (serial.SerialException, OSError):
                    continue
            log.warning("no ESP found, retry %d/%d", attempt + 1, retries)
            time.sleep(2)
        raise RuntimeError("could not connect to ESP32")

    def start_reader(self):
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        buf = b""
        while not self.stop_event.is_set():
            try:
                chunk = self.ser.read(256)
            except (serial.SerialException, OSError) as e:
                log.error("serial read failed: %s (reconnecting)", e)
                try:
                    self.connect()
                except RuntimeError:
                    self.stop_event.set()
                    return
                continue
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                text = raw.decode("utf-8", errors="replace").strip()
                if text:
                    self._handle(text)

    def _handle(self, text):
        log.info("ESP> %s", text)
        self._parse(text)
        with self.cond:
            self.seq += 1
            self.lines.append((self.seq, text))
            self.cond.notify_all()

    def _parse(self, text):
        # DATA lines are "DATA <kind> key=value ..."
        if not text.startswith("DATA "):
            return
        parts = text.split()
        kv = dict(p.split("=", 1) for p in parts[2:] if "=" in p)
        try:
            if parts[1] == "sensor":
                self.latest["sensor" + kv["number"]] = int(kv["distance_mm"])
            elif parts[1] == "imu":
                self.latest["imu"] = {k: float(v) for k, v in kv.items()}
        except (KeyError, ValueError):
            pass

    # ---- sending ----
    def send(self, cmd):
        log.info("PI > %s", cmd)
        self.ser.write((cmd.strip() + "\n").encode())
        self.ser.flush()

    def send_expect(self, cmd, substr, timeout):
        with self.cond:
            mark = self.seq
        self.send(cmd)
        return self.wait_for(substr, timeout, mark)

    def wait_for(self, substr, timeout, mark=None):
        end = time.time() + timeout
        with self.cond:
            mark = self.seq if mark is None else mark
            while True:
                for seq, text in self.lines:
                    if seq > mark and substr in text:
                        return text
                left = end - time.time()
                if left <= 0 or self.stop_event.is_set():
                    return None
                self.cond.wait(left)

    def close(self):
        try:
            if self.ser and self.ser.is_open:
                self.send("stop")  # motors + streams off
                time.sleep(0.3)
        except Exception:
            pass
        self.stop_event.set()
        try:
            self.ser.close()
        except Exception:
            pass


def run_mission(link):
    for step in MISSION:
        if link.stop_event.is_set():
            return
        kind = step[0]
        if kind == "send":
            link.send(step[1])
        elif kind == "expect":
            _, cmd, substr, secs = step
            if link.send_expect(cmd, substr, secs) is None:
                log.warning("no reply containing %r to %r", substr, cmd)
        elif kind == "wait":
            link.stop_event.wait(step[1])
        elif kind == "auto":
            autonomous(link, step[1])
    log.info("mission complete")


def main():
    os.makedirs(LOG_DIR, exist_ok=True)
    logfile = os.path.join(LOG_DIR, time.strftime("run_%Y%m%d_%H%M%S.log"))
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(message)s",
        handlers=[logging.FileHandler(logfile)],  # FileHandler flushes every line
    )

    link = EspLink()

    def on_signal(signum, _frame):
        log.info("signal %s, shutting down", signum)
        link.stop_event.set()

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)

    try:
        link.connect()
        link.start_reader()
        link.wait_for("INFO ready", 5)  # opening the port may reboot the ESP
        run_mission(link)
    except Exception:
        log.exception("fatal error")
    finally:
        link.close()
        log.info("done")


if __name__ == "__main__":
    sys.exit(main())
