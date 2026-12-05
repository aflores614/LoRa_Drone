"""...........................................................
-- Description: FOLLOW flight mode logic (range-keeping follow).
--
-- WHAT THIS IS: the drone keeps a set distance (follow.lock_distance_m)
-- from whatever the forward-pointing LiDAR sees, moving only forward
-- or back along the LiDAR axis at limited speed. The operator confirms
-- visually that the object in front is the intended target, then sends
-- LOCK.
--
-- WHAT THIS IS NOT: target identification or tracking. A single-point
-- LiDAR measures distance, not identity. It cannot tell a person from
-- a wall and cannot follow sideways motion; a target that leaves the
-- beam is "lost" and the drone holds. Real person following needs a
-- camera with a detector or a scanning LiDAR.
--
-- States
--   IDLE       not following
--   ACQUIRING  waiting for a stable target within the acquisition range,
--              then for the operator's LOCK
--   LOCKED     tracking and keeping the distance
--   HOLD       locked but not moving (target lost, LiDAR fault, lost
--              ground-station contact, or no vehicle data). Resuming
--              needs a stable target again AND a new LOCK command.
--
-- The only normal way out of ACQUIRING/LOCKED/HOLD is the operator's
-- UNLOCK. Safety overrides end it at once and the Pi then sends no mode
-- change of its own (the autopilot or pilot is in charge): disarmed,
-- flight mode no longer GUIDED (pilot takeover or autopilot failsafe),
-- low battery, or ground-station silence longer than follow.comm_exit_s.
--
-- This module is pure logic (no I/O) so it can be tested with a fake clock.
................................................................"""
import statistics
import threading
from collections import deque

from config import get_config

IDLE = "IDLE"
ACQUIRING = "ACQUIRING"
LOCKED = "LOCKED"
HOLD = "HOLD"

# Why the drone is holding
TARGET_LOST = "TARGET_LOST"
SENSOR_FAULT = "SENSOR_FAULT"
COMM_LOSS = "COMM_LOSS"
VEHICLE_DATA = "VEHICLE_DATA"

# Exit reasons
EXIT_UNLOCK = "UNLOCK"
EXIT_DISARMED = "DISARMED"
EXIT_FC_MODE = "FC_MODE"
EXIT_LOW_BATTERY = "LOW_BATTERY"
EXIT_COMM_LOSS = "COMM_LOSS"
EXIT_ACQUIRE_TIMEOUT = "ACQUIRE_TIMEOUT"

VEHICLE_STALE_S = 5.0
HOLD_REFRESH_S = 2.0
EVENT_INTERVAL_S = 5.0


class Action:
    """What the control loop should do after one step."""

    def __init__(self):
        self.velocity = None     # forward m/s to command (0.0 = stop); None = send nothing
        self.hold = False        # send a hold-position command
        self.exit_reason = None  # leave Follow with this reason
        self.events = []         # messages for the ground station


def preflight(cfg, veh, mon, busy=False, link_lost=False):
    """Return None if Follow may start, otherwise a short reason code."""
    follow = cfg["follow"]
    if not cfg["features"]["follow_mode"]:
        return "FOLLOW_DISABLED"
    if not cfg["features"]["lidar_obstacle_detection"]:
        return "LIDAR_DISABLED"
    if mon["health"] != "OK":
        return "LIDAR_NOT_READY"
    if not veh["connected"]:
        return "NO_VEHICLE"
    if busy:
        return "BUSY"
    if link_lost:
        return "LINK_LOST"
    if veh["armed"] is not True:
        return "NOT_ARMED"
    if veh["mode"] != "GUIDED":
        return "NOT_GUIDED"
    alt = veh["rel_alt"]
    if alt is None:
        return "ALTITUDE_UNKNOWN"
    if alt < follow["min_altitude_m"]:
        return "ALTITUDE_LOW"
    if alt > cfg["flight"]["max_altitude_m"]:
        return "ALTITUDE_HIGH"
    if (veh["fix_type"] is None or veh["fix_type"] < cfg["flight"]["gps_min_fix_type"]
            or veh["satellites"] is None or veh["satellites"] < cfg["flight"]["gps_min_satellites"]):
        return "GPS"
    if veh["ekf_ok"] is not True:
        return "EKF"
    if veh["battery_pct"] is not None and veh["battery_pct"] < follow["min_battery_percent"]:
        return "LOW_BATTERY"
    return None


class FollowController:
    def __init__(self, cfg_fn=get_config):
        self._cfg = cfg_fn
        self._lock = threading.RLock()
        self.state = IDLE
        self.hold_reason = None
        self._reset()

    def _reset(self):
        self._samples = deque()
        self._lock_ref = None
        self._tracked = None
        self._last_good = None
        self._invalid_since = None
        self._invalid_reason = None
        self._v = 0.0
        self._last_step = None
        self._acquire_started = None
        self._lock_req = False
        self._unlock_req = False
        self._last_hold = None
        self._events = {}

    # ---- requests (any thread) -------------------------------------------------
    def begin(self, now):
        with self._lock:
            self._reset()
            self.state = ACQUIRING
            self.hold_reason = None
            self._acquire_started = now

    def request_unlock(self):
        with self._lock:
            if self.state == IDLE:
                return False
            self._unlock_req = True
            return True

    def candidate_ready(self):
        """A stable target is inside the acquisition range."""
        with self._lock:
            need = self._cfg()["follow"]["acquire_samples"]
            if len(self._samples) < need:
                return False
            return max(self._samples) - min(self._samples) <= self._cfg()["follow"]["acquire_tolerance_m"]

    def request_lock(self):
        """Operator LOCK. Returns (accepted, code)."""
        with self._lock:
            if self.state == IDLE:
                return False, "NOT_ACTIVE"
            if self.state == LOCKED:
                return True, "ALREADY_LOCKED"
            if not self.candidate_ready():
                return False, "NO_TARGET"
            self._lock_req = True
            return True, "LOCKING"

    def finish(self):
        """Clear the lock and every tracking variable (after leaving Follow)."""
        with self._lock:
            self._reset()
            self.state = IDLE
            self.hold_reason = None

    # ---- status ----------------------------------------------------------------
    def status(self):
        with self._lock:
            return {"state": self.state, "hold_reason": self.hold_reason,
                    "locked": self.state in (LOCKED, HOLD) and self._lock_ref is not None,
                    "lock_ref": self._lock_ref, "tracked": self._tracked}

    # ---- control loop ----------------------------------------------------------
    def _event(self, act, key, text, now):
        if now - self._events.get(key, -1e9) >= EVENT_INTERVAL_S:
            self._events[key] = now
            act.events.append(text)

    def _enter_hold(self, act, reason, now, text):
        self.state = HOLD
        self.hold_reason = reason
        self._v = 0.0
        self._samples.clear()
        self._last_hold = now
        act.hold = True
        act.events.append(text)

    def _acquisition_sample(self, act, mon, now):
        """Maintain the window of stable readings inside the acquisition range."""
        cfg = self._cfg()
        follow = cfg["follow"]
        d = mon["distance"] if mon["health"] == "OK" else None
        if d is None or d >= cfg["lidar"]["max_valid_m"] - 0.05:
            self._samples.clear()
            return
        if d < follow["min_safe_distance_m"]:
            self._samples.clear()
            self._event(act, "close", "WARN:Target too close (%.2f m)" % d, now)
        elif d > follow["lock_distance_m"]:
            self._samples.clear()
        else:
            self._samples.append(d)
            while len(self._samples) > follow["acquire_samples"]:
                self._samples.popleft()

    def _lock_now(self, now):
        self._lock_ref = statistics.median(self._samples)
        self._tracked = self._lock_ref
        self._last_good = now
        self._invalid_since = None
        self._v = 0.0
        self.state = LOCKED
        self.hold_reason = None

    def step(self, now, mon, veh, comm_age_s):
        """One control cycle. mon: LidarMonitor snapshot, veh: VehicleState snapshot."""
        with self._lock:
            cfg = self._cfg()
            follow = cfg["follow"]
            act = Action()
            if self.state == IDLE:
                return act
            dt = (1.0 / follow["command_rate_hz"]) if self._last_step is None else min(max(now - self._last_step, 0.0), 1.0)
            self._last_step = now

            # 1. the operator's UNLOCK is the only normal exit
            if self._unlock_req:
                self._unlock_req = False
                act.exit_reason = EXIT_UNLOCK
                return act

            # 2. overrides: the autopilot / pilot / safety always win
            if veh["armed"] is False:
                act.exit_reason = EXIT_DISARMED
                return act
            if veh["mode"] is not None and veh["mode"] != "GUIDED":
                act.exit_reason = EXIT_FC_MODE + ":" + str(veh["mode"])
                return act
            battery = veh["battery_pct"]
            if battery is not None and battery < follow["min_battery_percent"]:
                act.exit_reason = EXIT_LOW_BATTERY
                return act
            if comm_age_s > follow["comm_exit_s"]:
                act.exit_reason = EXIT_COMM_LOSS
                return act
            if self.state == ACQUIRING:
                if comm_age_s > follow["comm_hold_s"]:
                    act.exit_reason = EXIT_COMM_LOSS
                    return act
                if now - self._acquire_started > follow["acquire_timeout_s"]:
                    act.exit_reason = EXIT_ACQUIRE_TIMEOUT
                    return act

            # 3. states
            if self.state == ACQUIRING:
                self._acquisition_sample(act, mon, now)
                if self._lock_req:
                    self._lock_req = False
                    if self.candidate_ready():
                        self._lock_now(now)
                        act.events.append("INFO:Target locked at %.2f m" % self._lock_ref)
                    else:
                        act.events.append("WARN:LOCK refused, no stable target")
                return act

            if self.state == HOLD:
                self._acquisition_sample(act, mon, now)
                if self._lock_req:
                    self._lock_req = False
                    if self.candidate_ready():
                        self._lock_now(now)
                        act.events.append("INFO:Target locked again at %.2f m" % self._lock_ref)
                        return act
                    act.events.append("WARN:LOCK refused, no stable target")
                if self._last_hold is None or now - self._last_hold >= HOLD_REFRESH_S:
                    self._last_hold = now
                    act.hold = True
                return act

            # LOCKED
            if comm_age_s > follow["comm_hold_s"]:
                self._enter_hold(act, COMM_LOSS, now, "WARN:Ground station silent, holding position")
                return act
            if veh["updated"] and now - veh["updated"] > VEHICLE_STALE_S:
                self._enter_hold(act, VEHICLE_DATA, now, "WARN:No autopilot data, holding position")
                return act

            healthy = mon["health"] == "OK"
            d = mon["distance"] if healthy else None
            seen = d is not None and d < cfg["lidar"]["max_valid_m"] - 0.05
            elapsed = 0.0 if self._last_good is None else now - self._last_good
            tolerance = follow["jump_m"] + follow["max_target_speed_mps"] * elapsed
            if seen and abs(d - self._tracked) <= tolerance:
                self._tracked = d
                self._last_good = now
                self._invalid_since = None
            else:
                if self._invalid_since is None:
                    self._invalid_since = now
                    self._invalid_reason = SENSOR_FAULT if not healthy else TARGET_LOST
                if now - self._invalid_since >= follow["lost_timeout_s"]:
                    reason = self._invalid_reason
                    text = ("ERROR:LiDAR fault, holding position" if reason == SENSOR_FAULT
                            else "WARN:Target lost, holding position")
                    self._enter_hold(act, reason, now, text)
                else:
                    self._v = 0.0
                    act.velocity = 0.0  # unsure: stop advancing, do not continue blindly
                return act

            error = d - follow["lock_distance_m"]
            if abs(error) <= follow["deadband_m"]:
                target_v = 0.0
            elif error > 0:
                target_v = min(follow["gain"] * (error - follow["deadband_m"]), follow["max_speed_mps"])
            elif follow["allow_retreat"]:
                target_v = max(follow["gain"] * (error + follow["deadband_m"]), -follow["max_retreat_mps"])
            else:
                target_v = 0.0
                self._event(act, "closer", "WARN:Target closer than lock distance (%.2f m)" % d, now)

            # never move forward into the minimum safe distance
            forward_cap = max((d - follow["min_safe_distance_m"]) / follow["horizon_s"], 0.0)
            target_v = min(target_v, forward_cap)
            altitude = veh["rel_alt"]
            if altitude is not None and altitude < follow["min_altitude_m"]:
                target_v = 0.0
                self._event(act, "alt", "WARN:Altitude below follow minimum, not moving", now)

            step = follow["max_accel_mps2"] * dt
            v = min(max(target_v, self._v - step), self._v + step)
            v = min(v, forward_cap)
            self._v = v
            act.velocity = v
            return act
