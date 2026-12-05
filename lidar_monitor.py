"""...........................................................
-- Description: central LiDAR safety monitor.
-- One place decides whether the LiDAR data can be trusted and whether
-- an obstacle is in front of the drone, whatever flight mode or
-- command is active. Flight code (set_movment.py), Follow mode and the
-- status reports to the ground station all read the same snapshot.
--
--   health:   OFF (LiDAR disabled) | OK | STALE (no fresh data yet)
--             | ERROR (no data for lidar.fail_after_s, or serial error)
--   obstacle: OFF (disabled / avoidance off) | CLEAR | OBSTACLE
--             | UNKNOWN (health is not OK, so nothing can be assumed)
--
-- The obstacle state uses hysteresis (obstacle.hysteresis_m and
-- obstacle.clear_samples) so it does not flicker around the threshold.
--
-- Coverage: a single LiDAR sees one narrow beam in the direction it is
-- mounted. It says nothing about the sides, back, above or below.
-- The monitor never changes flight mode and never commands the
-- autopilot; it only reports. It never turns itself off silently:
-- a failing sensor is reported as ERROR/UNKNOWN, not as "clear".
................................................................"""
import logging
import threading
import time

import lidar_distance
from config import get_config
from LoRa_Commands import notify_async

OFF = "OFF"
OK = "OK"
STALE = "STALE"
ERROR = "ERROR"

CLEAR = "CLEAR"
OBSTACLE = "OBSTACLE"
UNKNOWN = "UNKNOWN"

WARN_INTERVAL_S = 5.0


class LidarMonitor:
    def __init__(self, sensor=lidar_distance, clock=time.time, notifier=notify_async, vehicle_provider=None):
        self._sensor = sensor
        self._clock = clock
        self._notify = notifier
        # () -> (armed, mode) used to say whether the Pi is guarding the current flight mode
        self._vehicle = vehicle_provider
        self._lock = threading.RLock()
        self._bad_since = None
        self._obstacle = CLEAR
        self._clear_count = 0
        self._snapshot = {"enabled": False, "avoidance": False, "health": OFF, "distance": None,
                          "age_s": None, "obstacle": OFF, "time": 0.0}
        self._last_warning = {}
        self._thread = None
        self._stop = threading.Event()

    def set_vehicle_provider(self, provider):
        self._vehicle = provider

    def _warn(self, key, text):
        now = self._clock()
        if now - self._last_warning.get(key, -1e9) >= WARN_INTERVAL_S:
            self._last_warning[key] = now
            logging.warning(text)
            self._notify(text)

    def _compute(self):
        cfg = get_config()
        now = self._clock()
        enabled = cfg["features"]["lidar_obstacle_detection"]
        avoidance = enabled and cfg["features"]["obstacle_avoidance"]
        info = self._sensor.sensor_info() if enabled else None
        previous = self._snapshot

        if not enabled or info is None:
            self._bad_since = None
            self._obstacle = CLEAR
            self._clear_count = 0
            # Enabled but no running sensor is a failure, never "clear".
            snap = {"enabled": enabled, "avoidance": avoidance, "health": OFF if not enabled else ERROR,
                    "distance": None, "age_s": None, "obstacle": OFF if not enabled else UNKNOWN, "time": now}
            self._snapshot = snap
            if enabled and previous["health"] != ERROR:
                self._warn("lidar_error", "ERROR:LiDAR enabled but not running")
            return snap

        distance = info["distance"]
        if distance is not None and not info["error"]:
            self._bad_since = None
            health = OK
        else:
            if self._bad_since is None:
                self._bad_since = now
            fail_after = cfg["lidar"]["fail_after_s"]
            health = ERROR if (info["error"] or now - self._bad_since >= fail_after) else STALE
            distance = None

        if not avoidance:
            obstacle = OFF
        elif health != OK:
            obstacle = UNKNOWN
            self._clear_count = 0
        else:
            safe = cfg["obstacle"]["safe_distance_m"]
            if distance < safe:
                self._obstacle = OBSTACLE
                self._clear_count = 0
            elif self._obstacle == OBSTACLE:
                if distance >= safe + cfg["obstacle"]["hysteresis_m"]:
                    self._clear_count += 1
                    if self._clear_count >= cfg["obstacle"]["clear_samples"]:
                        self._obstacle = CLEAR
                else:
                    self._clear_count = 0
            obstacle = self._obstacle

        snap = {"enabled": enabled, "avoidance": avoidance, "health": health, "distance": distance,
                "age_s": info["age_s"], "obstacle": obstacle, "time": now}
        self._snapshot = snap
        self._announce(previous, snap)
        return snap

    def _announce(self, previous, snap):
        if snap["health"] == ERROR and previous["health"] != ERROR:
            self._warn("lidar_error", "ERROR:LiDAR sensor not responding")
        elif snap["health"] == OK and previous["health"] == ERROR:
            logging.info("LiDAR sensor recovered")
            self._notify("INFO:LiDAR sensor recovered")
        if snap["obstacle"] == OBSTACLE and previous["obstacle"] != OBSTACLE and self._vehicle is not None:
            armed, mode = self._vehicle()
            # In GUIDED the flight code stops the drone and reports it itself.
            if armed and mode != "GUIDED":
                self._warn("obstacle", "WARN:Obstacle %.1f m ahead; mode %s is not guarded by the Pi"
                           % (snap["distance"], mode))

    def current(self, max_age_s=None):
        """Latest snapshot, recomputed if older than max_age_s (default: half an update period)."""
        with self._lock:
            if max_age_s is None:
                max_age_s = 0.5 / get_config()["lidar"]["update_rate_hz"]
            if self._clock() - self._snapshot["time"] > max_age_s:
                self._compute()
            return dict(self._snapshot)

    def avoidance_status(self):
        """ACTIVE, DEGRADED (enabled but not trustworthy) or OFF, for the ground station."""
        snap = self.current()
        if not snap["enabled"] or not snap["avoidance"]:
            return "OFF"
        return "ACTIVE" if snap["health"] == OK else "DEGRADED"

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="lidar-monitor", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2)
            self._thread = None

    def _run(self):
        while not self._stop.is_set():
            try:
                with self._lock:
                    self._compute()
            except Exception:
                logging.exception("LiDAR monitor update failed")
            self._stop.wait(1.0 / get_config()["lidar"]["update_rate_hz"])


_monitor = None
_monitor_lock = threading.Lock()


def get_monitor():
    global _monitor
    with _monitor_lock:
        if _monitor is None:
            _monitor = LidarMonitor()
        return _monitor


def reset_monitor():
    """Drop the shared monitor (used by tests)."""
    global _monitor
    with _monitor_lock:
        if _monitor is not None:
            _monitor.stop()
        _monitor = None
