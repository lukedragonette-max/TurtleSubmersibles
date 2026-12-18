#!/usr/bin/env python3

import collections
import glob
import logging
import os
import signal
import sys
import threading
import time

import serial
from serial.tools import list_ports

##Camera/spear stuff
import cv2
from picamera2 import Picamera2


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(SCRIPT_DIR, "sub_logs")

# Reuse the detector from the Camera folder
sys.path.insert(0, os.path.join(SCRIPT_DIR, "..", "Camera"))
import claudeCV as cvdet

SPEAR_IMG_DIR = os.path.join(LOG_DIR, "spear_images")
SPEAR_SPEED = 180        # PWM for horizontal motors
SPEAR_DRIVE_S = 5.0      # charge duration once Testudo is seen
SPEAR_TURN_S = 4.0       # length of each search turn pulse
SPEAR_SETTLE_S = 1.0     # let the water/camera settle after a turn
SPEAR_MAX_TRIES = 3000     # give up after this many looks (~full spin or more)
SPEAR_MAX_MISSES = 3000       # consecutive looks with no Testudo before giving up
SPEAR_MAX_CHARGES = 20      # safety cap on total charges
SPEAR_DONE_FRAC = 0.85      # stop when the cube's box covers this much of the frame
                            # (set to None to loop until Ctrl-C / caps instead)


BAUD = 115200
PORTS = ["/dev/ttyUSB0", "/dev/ttyUSB1", "/dev/ttyACM0"]



MISSION = [
    # ("send", "imu", "on"),
    #("send", "autodepth 300"),
    # ("wait", 10),
    ("send", "move down 180"),
    # ("wait", 10),
    # ("send", "move left 180"),
    # ("wait", 10),
    # ("send", "move left 180"),
    # ("wait", 10),
    # ("send", "move left 180"),
    #("send", "stop"),
    #("record",),
    #("send", "b"),
    #("wait", 25),
    #("send", "r"),

    #spear:
    
    # ("spear",),
    ("record",),

]


log = logging.getLogger("pi")


class EspLink:
    def __init__(self):
        self.ser = None
        self.serial_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.cond = threading.Condition()

        self.lines = collections.deque(maxlen=2000)
        self.seq = 0
        self.latest = {}

    def candidate_ports(self):
        known = list(PORTS)
        detected = [p.device for p in list_ports.comports()]

        result = []
        for port in known + detected + sorted(glob.glob("/dev/ttyUSB*")):
            if port not in result:
                result.append(port)

        return result

    def connect(self, retries=30):
        for attempt in range(1, retries + 1):
            for port in self.candidate_ports():
                try:
                    self.close_serial_only()

                    ser = serial.Serial(
                        port=port,
                        baudrate=BAUD,
                        timeout=0.2,
                        write_timeout=1,
                        dsrdtr=False,
                        rtscts=False,
                    )

                    # Avoid ESP32 reset through DTR/RTS where supported.
                    ser.dtr = False
                    ser.rts = False

                    self.ser = ser
                    log.info("connected to ESP32 on %s", port)

                    # Opening the port can reset the ESP32.
                    time.sleep(2)
                    return

                except (serial.SerialException, OSError) as exc:
                    log.debug("cannot open %s: %s", port, exc)

            log.warning(
                "ESP32 not found; retry %d/%d",
                attempt,
                retries,
            )
            time.sleep(2)

        raise RuntimeError("could not connect to ESP32")

    def close_serial_only(self):
        with self.serial_lock:
            if self.ser is not None:
                try:
                    if self.ser.is_open:
                        self.ser.close()
                except Exception:
                    pass
                self.ser = None

    def start_reader(self):
        thread = threading.Thread(
            target=self._reader,
            name="esp-reader",
            daemon=True,
        )
        thread.start()

    def _reader(self):
        buffer = b""

        while not self.stop_event.is_set():
            if self.ser is None:
                time.sleep(0.1)
                continue

            try:
                with self.serial_lock:
                    waiting = self.ser.in_waiting
                    chunk = self.ser.read(waiting) if waiting else b""
                # with self.serial_lock:
                #     chunk = self.ser.read(256)

            except (serial.SerialException, OSError) as exc:
                log.error("serial read failed: %s", exc)

                if self.stop_event.is_set():
                    return

                self.close_serial_only()

                try:
                    self.connect()
                except RuntimeError as reconnect_error:
                    log.error("reconnect failed: %s", reconnect_error)
                    self.stop_event.set()
                    return

                buffer = b""
                continue

            if not chunk:
                time.sleep(0.01)
                continue

            buffer += chunk

            while b"\n" in buffer:
                raw, buffer = buffer.split(b"\n", 1)
                text = raw.decode("utf-8", errors="replace").strip()

                if text:
                    self._handle(text)

    def _handle(self, text):
        log.info("ESP > %s", text)
        self._parse(text)

        with self.cond:
            self.seq += 1
            self.lines.append((self.seq, text))
            self.cond.notify_all()

    def _parse(self, text):
        if not text.startswith("DATA "):
            return

        parts = text.split()
        if len(parts) < 2:
            return

        values = {}
        for item in parts[2:]:
            if "=" not in item:
                continue

            key, value = item.split("=", 1)
            values[key] = value

        try:
            if parts[1] == "sensor":
                number = values["number"]
                distance = int(values["distance_mm"])
                self.latest[f"sensor{number}"] = distance

            elif parts[1] == "imu":
                self.latest["imu"] = {
                    key: float(value)
                    for key, value in values.items()
                }

        except (KeyError, ValueError):
            log.warning("could not parse ESP data: %s", text)

    def send(self, command):
        if self.ser is None or not self.ser.is_open:
            raise RuntimeError("serial port is not connected")

        payload = (command.strip() + "\n").encode("utf-8")
        # log.info("PI  > %s", command)

        with self.serial_lock:
            # with self.serial_lock:
            self.ser.write(payload)
            self.ser.flush()
        log.info("PI  > %s", command)
            # self.ser.write(payload)
            # self.ser.flush()

    def wait_for(self, substring, timeout):
        deadline = time.monotonic() + timeout

        with self.cond:
            while not self.stop_event.is_set():
                for _, text in self.lines:
                    if substring in text:
                        return text

                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None

                self.cond.wait(timeout=remaining)

        return None

    def send_expect(self, command, substring, timeout):
        self.send(command)

        response = self.wait_for(substring, timeout)
        if response is None:
            log.warning(
                "timed out waiting for %r after command %r",
                substring,
                command,
            )

        return response

    def close(self):
        self.stop_event.set()

        try:
            if self.ser is not None and self.ser.is_open:
                self.send("stop")
                time.sleep(0.3)
        except Exception as exc:
            log.warning("could not send stop: %s", exc)

        self.close_serial_only()

class SpearCamera:
    def __init__(self):
        self.cam = None

    def start(self):
        if self.cam is not None:
            return
        self.cam = Picamera2()
        # RGB888 in Picamera2 gives a BGR-ordered array, which is what OpenCV wants
        config = self.cam.create_still_configuration(
            main={"size": (1920, 1080), "format": "RGB888"})
        self.cam.configure(config)
        self.cam.start()
        time.sleep(2)  # auto exposure / white balance settle

    def grab(self):
        return self.cam.capture_array()

    def stop(self):
        if self.cam is not None:
            self.cam.stop()
            self.cam.close()
            self.cam = None


spear_cam = SpearCamera()


def find_testudo(frame):
    """Return (cube, annotated_frame). cube is None if not found."""
    cube = None
    # Try white-balanced first, then raw (gray-world can shift hues underwater)
    for img in (cvdet.gray_world(frame), frame):
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        cube, _mask = cvdet.find_orange_cube(hsv)
        if cube is not None:
            break

    annotated = frame.copy()
    if cube is not None:
        x, y, w, h, box = cube
        cv2.drawContours(annotated, [box], 0, (0, 140, 255), 3)
        cv2.putText(annotated, "cube", (x, max(15, y - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 140, 255), 2)
    return cube, annotated


"""def horizontal_stop(link):
    link.send("motor 2 stop")
    time.sleep(0.1)
    link.send("motor 4 stop")"""


"""def charge(link):
    try:
        link.send(f"motor 2 forward {SPEAR_SPEED}")
        time.sleep(0.1)
        link.send(f"motor 4 forward {SPEAR_SPEED}")
        link.stop_event.wait(SPEAR_DRIVE_S)
    finally:
        horizontal_stop(link)"""


"""def turn_a_little(link):
    try:
        link.send(f"motor 2 forward {SPEAR_SPEED}")
        time.sleep(0.1)
        link.send(f"motor 4 forward {SPEAR_SPEED}")
        time.sleep(0.1)
        link.stop_event.wait(SPEAR_TURN_S)
    finally:
        horizontal_stop(link)
    link.stop_event.wait(SPEAR_SETTLE_S)"""


def spear1(link):
    
    """Look -> if Testudo seen, charge SPEAR_DRIVE_S and look again.
    If not seen, turn a little and look again. Ends when Testudo fills enough
    of the frame, a cap is hit, or Ctrl-C."""
    """ os.makedirs(SPEAR_IMG_DIR, exist_ok=True)
    spear_cam.start()

    misses = 0
    charges = 0
    look = 0

    while not link.stop_event.is_set():
        look += 1
        frame = spear_cam.grab()
        cube, annotated = find_testudo(frame)
        stamp = time.strftime("%H%M%S")
        cv2.imwrite(os.path.join(SPEAR_IMG_DIR, f"{stamp}_look{look:03d}.jpg"),
                    annotated)

        if cube is None:
            misses += 1
            if misses > SPEAR_MAX_MISSES:
                log.warning("spear: gave up after %d consecutive misses", misses - 1)
                return False
            log.info("spear: no Testudo (miss %d/%d); turning",
                     misses, SPEAR_MAX_MISSES)
            turn_a_little(link)
            continue

        misses = 0
        x, y, w, h, _box = cube
        frac = (w * h) / float(frame.shape[0] * frame.shape[1])
        log.info("spear: Testudo seen (bbox=%s, frame_frac=%.2f)", (x, y, w, h), frac)

        if SPEAR_DONE_FRAC is not None and frac >= SPEAR_DONE_FRAC:
            log.info("spear: close enough; done")
            return True

        if charges >= SPEAR_MAX_CHARGES:
            log.warning("spear: hit charge cap (%d); stopping", SPEAR_MAX_CHARGES)
            return False

        charges += 1
        log.info("spear: charge %d/%d", charges, SPEAR_MAX_CHARGES)
        charge(link)
        link.stop_event.wait(SPEAR_SETTLE_S)   # let the picture settle before looking
    
    return False """
    pass

# --- new/changed constants ---------------------------------------------
SPEAR_MIN_FORWARD_MM = 2   # abort a charge if sensor2 sees an obstacle closer than this
SPEAR_SENSOR_POLL_S = 0.1   # how often to check sensor2 during a charge


def horizontal_stop(link):
    """Stop both horizontal motors, tolerating a failed send on either one."""
    for cmd in ("motor 2 stop", "motor 4 stop"):
        try:
            link.send(cmd)
        except Exception:
            log.exception("horizontal_stop: failed to send %r", cmd)
        link.stop_event.wait(0.05)


def charge(link):
    """Drive forward for up to SPEAR_DRIVE_S, bailing early if the forward
    sensor (sensor2) reports an obstacle, a bad read, or the run is stopped.
    Returns True if the full drive duration completed, False if it was cut
    short (obstacle, stop request, or error)."""
    link.send("sensor 2")          # start forward-distance stream
    link.stop_event.wait(0.1)

    try:
        link.send_expect(f"motor 2 forward {SPEAR_SPEED}", "OK command=motor", 1)
        link.stop_event.wait(0.1)
        link.send_expect(f"motor 4 forward {SPEAR_SPEED}", "OK command=motor", 1)

        deadline = time.monotonic() + SPEAR_DRIVE_S
        while time.monotonic() < deadline:
            if link.stop_event.is_set():
                log.info("charge: stop requested; aborting")
                return False

            distance = link.latest.get("sensor2")
            if distance is not None and 0 < distance < SPEAR_MIN_FORWARD_MM:
                log.warning("charge: forward obstacle at %d mm; aborting", distance)
                return False

            link.stop_event.wait(SPEAR_SENSOR_POLL_S)

        return True

    except Exception:
        log.exception("charge: error while driving forward")
        return False

    finally:
        horizontal_stop(link)
        try:
            link.send("sensor off")
        except Exception:
            log.exception("charge: failed to stop sensor stream")


def turn_a_little(link):
    try:
        link.send_expect(f"motor 2 forward {SPEAR_SPEED}", "OK command=motor", 1)
        link.stop_event.wait(1.0)
        link.send_expect(f"motor 4 backward {SPEAR_SPEED}", "OK command=motor", 1)
        link.stop_event.wait(1.0)
        link.stop_event.wait(SPEAR_TURN_S)
    except Exception:
        log.exception("turn_a_little: error while turning")
    finally:
        horizontal_stop(link)
    link.stop_event.wait(SPEAR_SETTLE_S)


def spear(link):
    """Look -> if Testudo seen, charge; otherwise turn a little and look again.
    Ends when Testudo fills enough of the frame, a cap is hit, the camera
    fails, or Ctrl-C. Always leaves the horizontal motors stopped."""
    os.makedirs(SPEAR_IMG_DIR, exist_ok=True)

    try:
        spear_cam.start()
    except Exception:
        log.exception("spear: failed to start camera; aborting")
        return False

    # Sanity check: warn (but don't block) if autodepth isn't holding.
    try:
        status = link.send_expect("status", "DATA status", 2)
        if status and "autodepth=holding" not in status:
            log.warning("spear: autodepth is not in 'holding' state (status=%r)", status)
    except Exception:
        log.exception("spear: could not query status before spearing")

    misses = 0
    charges = 0
    look = 0

    try:
        while not link.stop_event.is_set():
            look += 1

            if look > SPEAR_MAX_TRIES:
                log.warning("spear: hit max tries (%d); stopping", SPEAR_MAX_TRIES)
                return False

            try:
                frame = spear_cam.grab()
            except Exception:
                log.exception("spear: camera grab failed; stopping")
                return False

            try:
                cube, annotated = find_testudo(frame)
                stamp = time.strftime("%H%M%S")
                cv2.imwrite(
                    os.path.join(SPEAR_IMG_DIR, f"{stamp}_look{look:03d}.jpg"),
                    annotated,
                )
            except Exception:
                log.exception("spear: detection/save failed on look %d; skipping", look)
                cube = None

            if cube is None:
                misses += 1
                if misses > SPEAR_MAX_MISSES:
                    log.warning("spear: gave up after %d consecutive misses", misses - 1)
                    return False
                log.info("spear: no Testudo (miss %d/%d); turning",
                          misses, SPEAR_MAX_MISSES)
                turn_a_little(link)
                continue

            misses = 0
            x, y, w, h, _box = cube
            frac = (w * h) / float(frame.shape[0] * frame.shape[1])
            log.info("spear: Testudo seen (bbox=%s, frame_frac=%.2f)",
                      (x, y, w, h), frac)

            if SPEAR_DONE_FRAC is not None and frac >= SPEAR_DONE_FRAC:
                log.info("spear: close enough; done")
                return True

            if charges >= SPEAR_MAX_CHARGES:
                log.warning("spear: hit charge cap (%d); stopping", SPEAR_MAX_CHARGES)
                return False

            charges += 1
            log.info("spear: charge %d/%d", charges, SPEAR_MAX_CHARGES)

            if not charge(link):
                log.warning("spear: charge %d aborted early (obstacle/stop)", charges)

            link.stop_event.wait(SPEAR_SETTLE_S)  # let the picture settle before looking

        return False

    finally:
        horizontal_stop(link)


def run_mission(link):
    for step_number, step in enumerate(MISSION, start=1):
        if link.stop_event.is_set():
            return

        kind = step[0]
        log.info("mission step %d: %s", step_number, step)

        if kind == "send":
            link.send(step[1])

        elif kind == "expect":
            _, command, expected, timeout = step
            link.send_expect(command, expected, timeout)

        elif kind == "wait":
            link.stop_event.wait(step[1])

        elif kind == "auto":
            autonomous(link, step[1])

        elif kind == "record":
            log.info("recording ESP32 output; press Ctrl-C to stop")
            link.stop_event.wait()
            return

        elif kind == "spear":
            spear(link)

        else:
            log.error("unknown mission step: %r", step)

    log.info("mission complete")


def autonomous(link, duration):
    link.send("sensors")

    deadline = time.monotonic() + duration

    while time.monotonic() < deadline:
        if link.stop_event.is_set():
            break

        distance = link.latest.get("sensor1")
        if distance is not None:
            log.info("autonomous sensor1=%s mm", distance)

        time.sleep(0.25)

    link.send("sensors off")


def main():
    os.makedirs(LOG_DIR, exist_ok=True)

    logfile = os.path.join(
        LOG_DIR,
        time.strftime("run_%Y%m%d_%H%M%S.log"),
    )

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(message)s",
        handlers=[
            logging.FileHandler(logfile),
            logging.StreamHandler(sys.stdout),
        ],
    )

    link = EspLink()

    def shutdown(signum, _frame):
        log.info("received signal %s; shutting down", signum)
        link.stop_event.set()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)

    try:
        link.connect()
        link.start_reader()

        # Do not make startup dependent on receiving this exact line.
        startup = link.wait_for("INFO ready", timeout=5)
        if startup:
            log.info("ESP32 startup confirmed")
        else:
            log.warning("did not receive INFO ready; continuing anyway")

        run_mission(link)
        

    except Exception:
        log.exception("fatal error")

    finally:
        spear_cam.stop()
        link.close()
        log.info("done")


if __name__ == "__main__":
    main()