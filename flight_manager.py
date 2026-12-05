"""...........................................................
-- Description: ties the LiDAR monitor, the Follow state machine and the
-- signed ground-station commands together.
--
-- Threading: command packets are verified and answered on whichever
-- thread happens to be reading the LoRa port. Commands that only change
-- state or settings run right there. Anything that needs MAVLink (the
-- Follow control loop) runs on the main thread: a FOLLOW command sets
-- `pending`, which makes the menu return so run_follow() can start.
-- UNLOCK/LOCK are only flags that the Follow loop reads, so they are
-- effective immediately.
................................................................"""
import logging
import math
import threading
import time
from contextlib import contextmanager

import command_protocol as proto
import config
import flight_state
import lidar_distance
import lidar_monitor
from command_handler import CommandHandler
from follow_mode import (FollowController, preflight, IDLE,
                         EXIT_UNLOCK, EXIT_ACQUIRE_TIMEOUT, EXIT_LOW_BATTERY)
from LoRa_Commands import notify_async, poll_packets, reset_poll_buffer, set_packet_hook
from mav_utils import VehicleState, request_state_streams
from set_mode import set_mode
from set_movment import STOP_FLY, send_body_velocity

IDLE_STATUS_PERIOD_S = 10.0
VEHICLE_FRESH_S = 5.0


class FlightManager:
    def __init__(self, ser, gc_address, key=None, state_path=None):
        self.ser = ser
        self.gc = gc_address
        self.key = key
        self.master = None
        self.vehicle = VehicleState()
        self.monitor = lidar_monitor.get_monitor()
        self.monitor.set_vehicle_provider(self._armed_and_mode)
        self.follow = FollowController()
        self.pending = threading.Event()       # a ground-station command needs the main thread
        self.busy = threading.Event()          # a flight action or Follow is running
        self._follow_requested = False
        self._last_status = 0.0
        self._last_reject_notice = 0.0
        self.handler = CommandHandler(self.dispatch, self._send, key, state_path)

    # ---- setup -------------------------------------------------------------------
    def install(self):
        set_packet_hook(self.handler.on_packet)

    def attach_vehicle(self, master):
        self.master = master
        self.vehicle.set_connected(master)
        request_state_streams(master)

    def _armed_and_mode(self):
        snap = self.vehicle.snapshot()
        return snap["armed"], snap["mode"]

    def _send(self, text):
        return notify_async(text)

    @contextmanager
    def busy_ctx(self):
        """Mark a flight action as running (Follow is refused meanwhile)."""
        self.busy.set()
        try:
            yield
        finally:
            self.busy.clear()

    # ---- status ------------------------------------------------------------------
    def follow_availability(self):
        cfg = config.get_config()
        if not cfg["features"]["follow_mode"]:
            return "DISABLED"
        if self.follow.state != IDLE:
            return "ACTIVE"
        if not cfg["features"]["lidar_obstacle_detection"] or self.monitor.current()["health"] != lidar_monitor.OK:
            return "UNAVAILABLE"
        return "READY"

    def status_fields(self):
        cfg = config.get_config()
        mon = self.monitor.current()
        veh = self.vehicle.snapshot()
        fol = self.follow.status()
        distance = "-" if mon["distance"] is None else "%.2f" % mon["distance"]
        age = "-" if mon["age_s"] is None else "%.1f" % mon["age_s"]
        target = fol["tracked"] if fol["tracked"] is not None else fol["lock_ref"]
        return {
            "LE": int(cfg["features"]["lidar_obstacle_detection"]),
            "SH": mon["health"],
            "D": distance,
            "AGE": age,
            "OB": mon["obstacle"],
            "OA": self.monitor.avoidance_status(),
            "FA": self.follow_availability(),
            "FS": fol["state"],
            "FR": fol["hold_reason"] or "-",
            "TL": int(fol["locked"]),
            "TD": "-" if target is None or fol["state"] == IDLE else "%.2f" % target,
            "LD": "%.2f" % cfg["follow"]["lock_distance_m"],
            "FE": int(cfg["features"]["follow_mode"]),
            "FM": veh["mode"] or "-",
            "AR": "-" if veh["armed"] is None else int(veh["armed"]),
            "BAT": "-" if veh["battery_pct"] is None else veh["battery_pct"],
            "CW": len(config.get_warnings()),
        }

    def send_status(self):
        if self.key is None:
            return False
        self._last_status = time.time()
        return self._send(proto.build_status(self.key, self.status_fields()))

    # ---- ground-station commands (any thread) --------------------------------------
    def dispatch(self, name, arg):
        return getattr(self, "_cmd_" + name.lower())(arg)

    def _config_change_allowed(self):
        snap = self.vehicle.snapshot()
        return (not snap["connected"]) or snap["armed"] is False

    def _cmd_status(self, arg):
        self.send_status()
        return "OK", "STATUS"

    def _cmd_unlock(self, arg):
        if not self.follow.request_unlock():
            return "OK", "NOT_ACTIVE"
        return "ACCEPTED", "UNLOCKING"

    def _cmd_lock(self, arg):
        accepted, code = self.follow.request_lock()
        if not accepted:
            return "REJECT", code
        return ("OK" if code == "ALREADY_LOCKED" else "ACCEPTED"), code

    def _cmd_follow(self, arg):
        if self.follow.state != IDLE or self._follow_requested:
            return "REJECT", "ALREADY_ACTIVE"
        veh = self.vehicle.snapshot()
        if time.time() - veh["updated"] > VEHICLE_FRESH_S:
            return "REJECT", "VEHICLE_DATA"
        reason = preflight(config.get_config(), veh, self.monitor.current(),
                           busy=self.busy.is_set(), link_lost=flight_state.link_lost.is_set())
        if reason:
            return "REJECT", reason
        self._follow_requested = True
        self.pending.set()
        return "ACCEPTED", "STARTING"

    def _cmd_lidar_enable(self, arg):
        if self.follow.state != IDLE:
            return "REJECT", "FOLLOW_ACTIVE"
        if not self._config_change_allowed():
            return "REJECT", "ARMED"
        if config.get_config()["features"]["lidar_obstacle_detection"] and lidar_distance.sensor_info() is not None:
            return "OK", "ALREADY"
        try:
            config.apply_settings({("features", "lidar_obstacle_detection"): True})
            lidar_distance.start_lidar()
        except config.ConfigError:
            return "REJECT", "INVALID"
        except Exception as exc:
            logging.error("LiDAR start failed: %s", exc)
            config.apply_settings({("features", "lidar_obstacle_detection"): False})
            return "REJECT", "SENSOR_UNAVAILABLE"
        self.monitor.start()
        return "OK", "ENABLED"

    def _cmd_lidar_disable(self, arg):
        if self.follow.state != IDLE:
            return "REJECT", "FOLLOW_ACTIVE"
        if not self._config_change_allowed():
            return "REJECT", "ARMED"
        config.apply_settings({("features", "lidar_obstacle_detection"): False})
        lidar_distance.stop_lidar()
        return "OK", "DISABLED"

    def _cmd_follow_enable(self, arg):
        config.apply_settings({("features", "follow_mode"): True})
        return "OK", "ENABLED"

    def _cmd_follow_disable(self, arg):
        if self.follow.state != IDLE or self._follow_requested:
            return "REJECT", "FOLLOW_ACTIVE"
        config.apply_settings({("features", "follow_mode"): False})
        return "OK", "DISABLED"

    def _cmd_set_follow_distance(self, arg):
        if self.follow.state != IDLE or self._follow_requested:
            return "REJECT", "FOLLOW_ACTIVE"
        try:
            value = float(arg)
        except (TypeError, ValueError):
            return "REJECT", "INVALID"
        if not math.isfinite(value):
            return "REJECT", "INVALID"
        try:
            config.apply_settings({("follow", "lock_distance_m"): value})
        except config.ConfigError:
            return "REJECT", "OUT_OF_RANGE"
        return "OK", "%.2f" % value

    def _cmd_save_config(self, arg):
        try:
            config.save_settings()
        except (OSError, config.ConfigError) as exc:
            logging.error("Config save failed: %s", exc)
            return "ERR", "WRITE_FAILED"
        return "OK", "SAVED"

    # ---- main thread ----------------------------------------------------------------
    def service_idle(self):
        """Called about once a second while the main thread waits for the operator."""
        if self.master is not None:
            self.vehicle.update(self.master)
        if self.key is not None and time.time() - self._last_status >= IDLE_STATUS_PERIOD_S:
            self.send_status()

    def take_follow_request(self):
        """True (once) if a FOLLOW command was accepted and the main thread should run_follow()."""
        if self._follow_requested:
            self._follow_requested = False
            self.pending.clear()
            return True
        self.pending.clear()
        return False

    def _legacy_packet(self, packet):
        payload = packet["payload"].strip()
        if payload == "ACK" or payload.startswith("TEST:"):
            return
        if time.time() - self._last_reject_notice >= 5:
            self._last_reject_notice = time.time()
            self._send("ERROR:Follow active, send UNLOCK first")

    def run_follow(self):
        """Follow control loop (main thread). Returns the reason it ended (follow_mode.EXIT_*)."""
        follow_cfg = config.get_config()["follow"]
        period = 1.0 / follow_cfg["command_rate_hz"]
        status_period = follow_cfg["status_period_s"]
        reason = None
        saved_timeout = None
        self.busy.set()
        try:
            saved_timeout = self.ser.timeout
            self.ser.timeout = 0.05  # short reads: the loop must keep its rate
        except Exception:
            pass
        reset_poll_buffer()
        last_state = None
        try:
            self.follow.begin(time.time())
            self._send("INFO:Follow ACQUIRING: aim at the target, then LOCK")
            self.send_status()
            while True:
                started = time.time()
                self.vehicle.update(self.master)
                for packet in poll_packets(self.ser):
                    self._legacy_packet(packet)
                veh = self.vehicle.snapshot()
                comm_age = started - self.handler.last_authenticated
                action = self.follow.step(started, self.monitor.current(), veh, comm_age)
                for event in action.events:
                    self._send(event)
                if action.velocity is not None:
                    send_body_velocity(self.master, action.velocity)
                elif action.hold:
                    STOP_FLY(self.master)
                if action.exit_reason:
                    reason = action.exit_reason
                    break
                state = (self.follow.state, self.follow.hold_reason)
                if state != last_state or started - self._last_status >= status_period:
                    last_state = state
                    self.send_status()
                time.sleep(max(0.0, period - (time.time() - started)))
        finally:
            if saved_timeout is not None:
                try:
                    self.ser.timeout = saved_timeout
                except Exception:
                    pass
            reset_poll_buffer()
            self._finish(reason)
        return reason

    def _finish(self, reason):
        """Leave Follow: stop motion, clear the lock, apply the exit mode (UNLOCK only)."""
        try:
            overridden = reason is not None and (
                reason.startswith("FC_MODE") or reason == "DISARMED")
            if not overridden and self.master is not None:
                STOP_FLY(self.master)  # also when an error ended the loop (reason None)
            if reason == EXIT_UNLOCK and self.master is not None:
                exit_mode = config.get_config()["follow"]["exit_mode"]
                if exit_mode == "loiter":
                    set_mode(self.master, "LOITER")
                elif exit_mode == "rtl":
                    set_mode(self.master, "RTL")
                self.vehicle.update(self.master)
        except Exception:
            logging.exception("Error while leaving Follow")
        finally:
            self.follow.finish()
            self.busy.clear()
        mode = self.vehicle.snapshot()["mode"] or "-"
        if reason == EXIT_UNLOCK:
            self._send("INFO:Follow exited (UNLOCK), flight mode %s" % mode)
        elif reason == EXIT_ACQUIRE_TIMEOUT:
            self._send("INFO:Follow ended: no target locked in time, holding")
        elif reason == EXIT_LOW_BATTERY:
            self._send("WARN:Follow ended: low battery, holding position")
        elif reason is not None:
            self._send("WARN:Follow ended: %s" % reason)
        self.send_status()

    def shutdown(self):
        self.monitor.stop()
        lidar_distance.stop_lidar()
