import copy
import os
import sys
import time
import unittest
from types import SimpleNamespace
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import config  # noqa: E402
import flight_state  # noqa: E402
import lidar_distance  # noqa: E402
import lidar_monitor  # noqa: E402
import set_movment  # noqa: E402
from arm_drone import arm_drone  # noqa: E402
from check_pre_arm import check_pre_arm  # noqa: E402
from get_location import GPSError, get_location  # noqa: E402
from set_mode import set_mode  # noqa: E402
from pymavlink import mavutil  # noqa: E402


class FakeMaster:
    """Stands in for a pymavlink connection; replies come from a list of message objects."""
    target_system = 1
    target_component = 1

    def __init__(self, messages=()):
        self.mav = mock.Mock()
        self.messages = list(messages)

    def recv_match(self, type=None, blocking=False, timeout=None):
        types = [type] if isinstance(type, str) else (type or [])
        for i, m in enumerate(self.messages):
            if not types or m.get_type() in types:
                return self.messages.pop(i)
        time.sleep(0.02)
        return None

    def mode_mapping(self):
        return {"GUIDED": 4, "LAND": 9}

    def set_mode(self, mode_id):
        pass


def gps(lat, lon, fix=3, sats=10):
    return SimpleNamespace(get_type=lambda: "GPS_RAW_INT", lat=int(lat * 1e7), lon=int(lon * 1e7),
                           alt=100000, fix_type=fix, satellites_visible=sats)


def position(hdg_deg):
    return SimpleNamespace(get_type=lambda: "GLOBAL_POSITION_INT", hdg=int(hdg_deg * 100),
                           relative_alt=8000)


def heartbeat(armed=False, custom_mode=0):
    flag = mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0
    return SimpleNamespace(get_type=lambda: "HEARTBEAT", get_srcSystem=lambda: 1,
                           base_mode=flag, custom_mode=custom_mode)


def ack(command, result):
    return SimpleNamespace(get_type=lambda: "COMMAND_ACK", command=command, result=result)


def fast_cfg(lidar=False, **flight):
    cfg = copy.deepcopy(config.DEFAULTS)
    cfg["flight"].update(check_interval_s=0.01, **flight)
    cfg["features"]["lidar_obstacle_detection"] = lidar
    config.set_config(cfg)
    return cfg


class FlightTests(unittest.TestCase):
    def setUp(self):
        flight_state.link_lost.clear()
        lidar_distance._sensor = None
        lidar_monitor.reset_monitor()
        fast_cfg()

    def tearDown(self):
        lidar_distance._sensor = None
        lidar_monitor.reset_monitor()
        flight_state.link_lost.clear()
        config.set_config(None)

    def _sensor(self, distance, cfg):
        sensor = lidar_distance.TFLuna(cfg["lidar"], serial_factory=mock.Mock())
        if distance is not None:
            sensor._readings.append((time.time() + 60, distance))
        lidar_distance._sensor = sensor

    def test_waypoint_reached(self):
        master = FakeMaster([gps(10.0, 20.0)] * 3)
        self.assertEqual(set_movment.fly_to_waypoint(master, 10.00001, 20.0, 8), set_movment.REACHED)

    def test_waypoint_timeout_when_far(self):
        fast_cfg(waypoint_timeout_s=0.3)
        master = FakeMaster([gps(10.0, 20.0)] * 50)
        self.assertEqual(set_movment.fly_to_waypoint(master, 10.01, 20.0, 8), set_movment.TIMEOUT)

    def test_link_lost_stops_flight_but_rth_can_ignore_it(self):
        flight_state.link_lost.set()
        master = FakeMaster([gps(10.0, 20.0)] * 4)
        self.assertEqual(set_movment.fly_to_waypoint(master, 11, 20, 8), set_movment.LINK_LOST)
        self.assertEqual(set_movment.fly_to_waypoint(master, 10.00001, 20.0, 8, ignore_link_lost=True),
                         set_movment.REACHED)

    def test_obstacle_prevents_the_approaching_command(self):
        cfg = fast_cfg(lidar=True)
        self._sensor(1.0, cfg)
        master = FakeMaster([gps(10.0, 20.0)] * 3)
        self.assertEqual(set_movment.fly_to_waypoint(master, 11, 20, 8), set_movment.OBSTACLE)
        self.assertEqual(master.mav.send.call_count, 1)  # only the hold command, never the waypoint

    def test_movement_away_from_obstacle_is_allowed(self):
        cfg = fast_cfg(lidar=True, assumed_speed_mps=1000, speed_margin_s=0.05)
        self._sensor(1.0, cfg)
        self.assertEqual(set_movment.fly_movment(FakeMaster(), -2, 0), set_movment.REACHED)
        self.assertEqual(set_movment.fly_movment(FakeMaster(), 2, 0), set_movment.OBSTACLE)

    def test_waypoint_behind_the_drone_is_not_blocked_but_ahead_is(self):
        cfg = fast_cfg(lidar=True)
        self._sensor(1.0, cfg)
        # heading north; target 1 m south, inside arrival tolerance
        behind = FakeMaster([gps(10.0, 20.0)] * 3 + [position(0)])
        self.assertEqual(set_movment.fly_to_waypoint(behind, 9.99999, 20.0, 8), set_movment.REACHED)
        ahead = FakeMaster([gps(10.0, 20.0)] * 3 + [position(0)])
        self.assertEqual(set_movment.fly_to_waypoint(ahead, 10.01, 20.0, 8), set_movment.OBSTACLE)

    def test_direction_guard(self):
        self.assertTrue(set_movment.direction_is_guarded(10, 0))
        self.assertFalse(set_movment.direction_is_guarded(90, 0))
        self.assertFalse(set_movment.direction_is_guarded(180, 0))
        self.assertTrue(set_movment.direction_is_guarded(350, 10))
        self.assertTrue(set_movment.direction_is_guarded(123, None))  # unknown heading: assume guarded

    def test_invalid_lidar_is_not_clear(self):
        cfg = fast_cfg(lidar=True, waypoint_timeout_s=0.3)
        cfg["lidar"]["on_invalid"] = "hold"
        self._sensor(None, cfg)
        master = FakeMaster([gps(10.0, 20.0)] * 3)
        self.assertEqual(set_movment.fly_to_waypoint(master, 11, 20, 8), set_movment.SENSOR_FAULT)

    def test_invalid_lidar_warn_only_keeps_flying(self):
        cfg = fast_cfg(lidar=True, waypoint_timeout_s=0.3)
        self._sensor(None, cfg)
        master = FakeMaster([gps(10.0, 20.0)] * 50)
        self.assertEqual(set_movment.fly_to_waypoint(master, 11, 20, 8), set_movment.TIMEOUT)

    def test_lidar_disabled_flies_without_obstacle_check(self):
        master = FakeMaster([gps(10.0, 20.0)] * 3)
        self.assertEqual(set_movment.fly_to_waypoint(master, 10.00001, 20.0, 8), set_movment.REACHED)

    def test_no_gps_raises_instead_of_landing(self):
        with self.assertRaises(GPSError):
            get_location(FakeMaster(), timeout_s=0.2)
        self.assertEqual(set_movment.fly_to_waypoint(FakeMaster(), 1, 1, 8), set_movment.GPS_ERROR)

    def test_bad_fix_is_rejected(self):
        with self.assertRaises(GPSError):
            get_location(FakeMaster([gps(10, 20, fix=1)] * 20), timeout_s=0.3)

    def test_movement_returns_link_lost(self):
        flight_state.link_lost.set()
        self.assertEqual(set_movment.fly_movment(FakeMaster(), 5, 0), set_movment.LINK_LOST)

    def test_movement_completes_without_lidar(self):
        fast_cfg(assumed_speed_mps=1000, speed_margin_s=0.05)
        self.assertEqual(set_movment.fly_movment(FakeMaster(), 1, 1), set_movment.REACHED)


class CommandTests(unittest.TestCase):
    def setUp(self):
        fast_cfg(mode_timeout_s=0.2, arm_timeout_s=0.3, prearm_timeout_s=0.3)

    def tearDown(self):
        config.set_config(None)

    def test_set_mode_succeeds_on_ack_or_heartbeat(self):
        self.assertTrue(set_mode(FakeMaster([ack(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0)]), "GUIDED"))
        self.assertTrue(set_mode(FakeMaster([heartbeat(custom_mode=4)]), "GUIDED"))

    def test_set_mode_gives_up_instead_of_hanging(self):
        self.assertFalse(set_mode(FakeMaster(), "GUIDED"))
        self.assertFalse(set_mode(FakeMaster([ack(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 4)]), "GUIDED"))
        self.assertFalse(set_mode(FakeMaster(), "NOPE"))

    def test_arm_requires_confirmation_and_does_not_force(self):
        master = FakeMaster([heartbeat(armed=True)])
        self.assertTrue(arm_drone(master))
        self.assertEqual(master.mav.command_long_send.call_args[0][6], 0)  # param2: no force-arm magic number
        self.assertFalse(arm_drone(FakeMaster()))
        self.assertFalse(arm_drone(FakeMaster([ack(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 4)])))

    def test_pre_arm_needs_real_gps_fix(self):
        self.assertTrue(check_pre_arm(FakeMaster([gps(10, 20)])))
        self.assertFalse(check_pre_arm(FakeMaster([gps(10, 20, fix=1)] * 5)))
        self.assertFalse(check_pre_arm(FakeMaster([gps(10, 20, sats=2)] * 5)))
        self.assertFalse(check_pre_arm(FakeMaster()))


if __name__ == "__main__":
    unittest.main()
