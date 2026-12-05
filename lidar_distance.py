"""...........................................................
-- Engineer: Andres Flores
-- Description: script interfaces with a TF-Luna LiDAR sensor 
-- to measure distances by reading data via a serial connection.
-- A background thread decodes the sensor stream and keeps a short
-- median filter; the flight code asks check_obstacle().
--
-- The LiDAR is OFF unless features.lidar_obstacle_detection is true
-- in config.json. When it is off, nothing here opens a port or starts
-- a thread, and check_obstacle() returns DISABLED.
--
-- A single-beam LiDAR only detects obstacles in the direction it
-- points; it is not collision avoidance.
................................................................"""
import logging
import statistics
import threading
import time
from collections import deque

import serial

from config import get_config

# check_obstacle() results
DISABLED = "DISABLED"    # feature off / not started: no obstacle information at all
CLEAR = "CLEAR"          # fresh data, nothing closer than the safe distance
OBSTACLE = "OBSTACLE"    # fresh data, something closer than the safe distance
INVALID = "INVALID"      # enabled but no fresh, valid data (unplugged, stale, corrupt)

FRAME_LEN = 9
SATURATED = 0xFFFF


def parse_frames(buf, min_strength, min_valid_m, max_valid_m):
    """Consume complete TF-Luna frames from bytearray buf and return distances in metres.

    Frame: 59 59 DistL DistH AmpL AmpH TempL TempH Checksum (sum of first 8 bytes & 0xFF).
    Frames with a bad checksum are skipped. A good frame with weak signal means the
    sensor is alive but sees no target in range, reported as max_valid_m (clear).
    Saturated signal means a very close/reflective target, reported as min_valid_m.
    """
    out = []
    while True:
        i = buf.find(b"\x59\x59")
        if i < 0:
            keep = 1 if buf and buf[-1] == 0x59 else 0
            del buf[:len(buf) - keep]
            break
        if i > 0:
            del buf[:i]
        if len(buf) < FRAME_LEN:
            break
        if (sum(buf[:8]) & 0xFF) != buf[8]:
            del buf[0]
            continue
        dist_cm = buf[2] | (buf[3] << 8)
        strength = buf[4] | (buf[5] << 8)
        del buf[:FRAME_LEN]
        if strength == SATURATED:
            out.append(min_valid_m)
        elif strength < min_strength or dist_cm == 0:
            out.append(max_valid_m)
        else:
            out.append(min(max(dist_cm / 100.0, min_valid_m), max_valid_m))
    return out


def sample_rate_command(rate_hz):
    """TF-Luna output frame-rate frame: 5A 06 03 LL HH SU."""
    frame = bytearray([0x5A, 0x06, 0x03, rate_hz & 0xFF, (rate_hz >> 8) & 0xFF])
    frame.append(sum(frame) & 0xFF)
    return bytes(frame)


def _open_serial(port, baud, timeout):
    """Open a real serial port, or a pyserial URL such as socket://127.0.0.1:5000 (simulated sensor)."""
    return serial.serial_for_url(port, baudrate=baud, timeout=timeout)


class TFLuna:
    def __init__(self, lidar_cfg, serial_factory=None):
        self.cfg = lidar_cfg
        self._serial_factory = serial_factory or _open_serial
        self._ser = None
        self._lock = threading.Lock()
        self._readings = deque(maxlen=lidar_cfg["median_window"])  # (timestamp, metres)
        self._stop = threading.Event()
        self._thread = None
        self._error = False

    def _open(self):
        self._ser = self._serial_factory(self.cfg["port"], self.cfg["baud"], timeout=0.1)
        if self.cfg["set_sample_rate_on_start"]:
            self._ser.write(sample_rate_command(self.cfg["sample_rate_hz"]))

    def start(self):
        self._open()  # raises if the sensor port is unavailable
        self._thread = threading.Thread(target=self._run, name="lidar", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)
        try:
            if self._ser:
                self._ser.close()
        except Exception:
            pass

    def _run(self):
        buf = bytearray()
        while not self._stop.is_set():
            try:
                data = self._ser.read(max(1, self._ser.in_waiting))
                if data:
                    buf.extend(data)
                    now = time.time()
                    for dist in parse_frames(buf, self.cfg["min_signal_strength"],
                                             self.cfg["min_valid_m"], self.cfg["max_valid_m"]):
                        with self._lock:
                            self._readings.append((now, dist))
            except (serial.SerialException, OSError) as exc:
                # Readings go stale on their own, so consumers see INVALID while we retry.
                logging.error("LiDAR serial error: %s", exc)
                self._error = True
                try:
                    self._ser.close()
                except Exception:
                    pass
                while not self._stop.is_set():
                    time.sleep(1)
                    try:
                        self._open()
                        buf.clear()
                        self._error = False
                        logging.info("LiDAR serial reopened")
                        break
                    except (serial.SerialException, OSError):
                        pass

    def distance(self):
        """Median distance (m) of readings newer than stale_after_s, or None."""
        cutoff = time.time() - self.cfg["stale_after_s"]
        with self._lock:
            fresh = [d for t, d in self._readings if t >= cutoff]
        if not fresh:
            return None
        if not self.cfg.get("filter_enabled", True):
            return round(fresh[-1], 2)
        return round(statistics.median(fresh), 2)

    def info(self):
        """Distance (None if stale/missing), age of the newest good frame in seconds, serial error flag."""
        with self._lock:
            newest = self._readings[-1][0] if self._readings else None
        age = None if newest is None else max(0.0, time.time() - newest)
        return {"distance": self.distance(), "age_s": age, "error": self._error}


_sensor = None


def start_lidar():
    """Start the LiDAR thread if the feature is enabled. Returns True if running.

    Raises serial.SerialException/OSError if it is enabled but cannot be opened,
    so the caller can refuse to fly with an obstacle sensor that is not working.
    """
    global _sensor
    cfg = get_config()
    if not cfg["features"]["lidar_obstacle_detection"]:
        logging.info("LiDAR obstacle detection disabled in config")
        return False
    if _sensor is None:
        sensor = TFLuna(cfg["lidar"])
        sensor.start()
        _sensor = sensor
    return True


def stop_lidar():
    global _sensor
    if _sensor is not None:
        _sensor.stop()
        _sensor = None


def get_current_distance():
    """Fresh filtered distance in metres, or None (disabled, invalid or stale)."""
    if _sensor is None:
        return None
    return _sensor.distance()


def sensor_info():
    """info() of the running sensor, or None if the LiDAR is not running."""
    if _sensor is None:
        return None
    return _sensor.info()


def check_obstacle(safe_distance_m):
    if _sensor is None:
        return DISABLED
    distance = _sensor.distance()
    if distance is None:
        return INVALID
    return OBSTACLE if distance < safe_distance_m else CLEAR


if __name__ == "__main__":
    try:
        if not start_lidar():
            print("LiDAR is disabled: set features.lidar_obstacle_detection to true in config.json")
        else:
            while True:
                print("Distance:", get_current_distance(), "m")
                time.sleep(0.5)
    except KeyboardInterrupt:
        print("Program interrupted by user.")
    finally:
        stop_lidar()
