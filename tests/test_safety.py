import copy
import json
import os
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import config  # noqa: E402
import lidar_monitor as lm  # noqa: E402


class FakeSensor:
    def __init__(self):
        self.info = {"distance": None, "age_s": None, "error": False}
        self.present = True

    def sensor_info(self):
        return dict(self.info) if self.present else None


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class MonitorTests(unittest.TestCase):
    def setUp(self):
        cfg = copy.deepcopy(config.DEFAULTS)
        cfg["features"]["lidar_obstacle_detection"] = True
        config.set_config(cfg)
        self.cfg = cfg
        self.sensor = FakeSensor()
        self.clock = Clock()
        self.sent = []
        self.vehicle = (True, "GUIDED")
        self.mon = lm.LidarMonitor(self.sensor, self.clock, self.sent.append, lambda: self.vehicle)

    def tearDown(self):
        config.set_config(None)

    def read(self, distance, error=False):
        self.clock.t += 0.2
        self.sensor.info = {"distance": distance, "age_s": 0.0 if distance is not None else None, "error": error}
        return self.mon.current(max_age_s=0)

    def test_disabled_reports_off(self):
        self.cfg["features"]["lidar_obstacle_detection"] = False
        snap = self.mon.current(max_age_s=0)
        self.assertEqual((snap["health"], snap["obstacle"]), (lm.OFF, lm.OFF))
        self.assertEqual(self.mon.avoidance_status(), "OFF")

    def test_clear_then_obstacle(self):
        self.assertEqual(self.read(5.0)["obstacle"], lm.CLEAR)
        snap = self.read(2.0)
        self.assertEqual((snap["obstacle"], snap["health"]), (lm.OBSTACLE, lm.OK))
        self.assertEqual(self.mon.avoidance_status(), "ACTIVE")

    def test_hysteresis_prevents_flicker(self):
        self.read(2.9)  # obstacle (safe distance 3.0)
        for distance in (3.1, 2.9, 3.2, 3.4):  # hovering around the threshold: stays an obstacle
            self.assertEqual(self.read(distance)["obstacle"], lm.OBSTACLE)
        states = [self.read(3.6)["obstacle"] for _ in range(3)]  # beyond 3.0 + 0.5 for clear_samples readings
        self.assertEqual(states, [lm.OBSTACLE, lm.OBSTACLE, lm.CLEAR])

    def test_a_close_reading_resets_the_clear_count(self):
        self.read(2.0)
        self.read(3.6)
        self.read(3.6)
        self.assertEqual(self.read(2.0)["obstacle"], lm.OBSTACLE)
        self.assertEqual(self.read(3.6)["obstacle"], lm.OBSTACLE)

    def test_stale_data_is_unknown_then_error_never_clear(self):
        self.read(5.0)
        snap = self.read(None)
        self.assertEqual((snap["health"], snap["obstacle"]), (lm.STALE, lm.UNKNOWN))
        self.clock.t += 3.0
        snap = self.mon.current(max_age_s=0)
        self.assertEqual((snap["health"], snap["obstacle"]), (lm.ERROR, lm.UNKNOWN))
        self.assertEqual(self.mon.avoidance_status(), "DEGRADED")
        self.assertTrue(any(m.startswith("ERROR:LiDAR sensor not responding") for m in self.sent))

    def test_serial_error_is_an_error_immediately_and_recovery_is_reported(self):
        snap = self.read(None, error=True)
        self.assertEqual(snap["health"], lm.ERROR)
        self.assertEqual(self.read(4.0)["health"], lm.OK)
        self.assertIn("INFO:LiDAR sensor recovered", self.sent)

    def test_enabled_but_not_running_is_never_clear(self):
        self.sensor.present = False
        snap = self.mon.current(max_age_s=0)
        self.assertEqual((snap["health"], snap["obstacle"]), (lm.ERROR, lm.UNKNOWN))

    def test_obstacle_avoidance_can_be_switched_off_independently(self):
        self.cfg["features"]["obstacle_avoidance"] = False
        snap = self.read(1.0)
        self.assertEqual((snap["health"], snap["obstacle"]), (lm.OK, lm.OFF))
        self.assertEqual(self.mon.avoidance_status(), "OFF")

    def test_warns_the_ground_station_when_the_mode_is_not_guarded(self):
        self.vehicle = (True, "LOITER")
        self.read(2.0)
        self.assertTrue(any("not guarded by the Pi" in m for m in self.sent))
        self.sent.clear()
        self.read(5.0)
        for _ in range(4):
            self.read(5.0)
        self.vehicle = (True, "GUIDED")
        self.clock.t += 10
        self.read(2.0)
        self.assertEqual([m for m in self.sent if m.startswith("WARN")], [])  # GUIDED: flight code reports it
        self.vehicle = (False, "STABILIZE")
        self.read(5.0)
        for _ in range(4):
            self.read(5.0)
        self.clock.t += 10
        self.read(2.0)
        self.assertEqual([m for m in self.sent if m.startswith("WARN")], [])  # disarmed: nothing to protect


class ConfigRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.tmp.name, "config.json")
        config._warnings.clear()

    def tearDown(self):
        self.tmp.cleanup()
        config.set_config(None)
        config._warnings.clear()

    def write(self, text):
        with open(self.path, "w") as f:
            f.write(text if isinstance(text, str) else json.dumps(text))

    def test_missing_file_gives_safe_defaults(self):
        cfg = config.load_config(self.path, strict=False)
        self.assertEqual(cfg, config.DEFAULTS)
        self.assertFalse(cfg["features"]["lidar_obstacle_detection"])
        self.assertTrue(config.get_warnings())

    def test_corrupt_file_gives_safe_defaults_instead_of_crashing(self):
        for text in ("{not json", "[1, 2]", "", "\x00\x01"):
            config._warnings.clear()
            self.write(text)
            self.assertEqual(config.load_config(self.path, strict=False), config.DEFAULTS, text)
            self.assertTrue(config.get_warnings())
            with self.assertRaises(config.ConfigError):
                config.load_config(self.path)

    def test_bad_value_is_replaced_by_its_default_and_the_rest_is_kept(self):
        self.write({"follow": {"lock_distance_m": 99, "max_speed_mps": 0.7},
                    "lora": {"baud": "fast", "port": "/dev/x"}, "features": {"follow_mode": "yes"}})
        cfg = config.load_config(self.path, strict=False)
        self.assertEqual(cfg["follow"]["lock_distance_m"], 3.0)
        self.assertEqual(cfg["follow"]["max_speed_mps"], 0.7)
        self.assertEqual((cfg["lora"]["baud"], cfg["lora"]["port"]), (115200, "/dev/x"))
        self.assertFalse(cfg["features"]["follow_mode"])
        self.assertEqual(len(config.get_warnings()), 3)

    def test_inconsistent_settings_fall_back_to_all_defaults(self):
        self.write({"follow": {"min_safe_distance_m": 3.5}})  # not below the 3.0 lock distance
        self.assertEqual(config.load_config(self.path, strict=False), config.DEFAULTS)

    def test_apply_settings_rules(self):
        config.set_config(copy.deepcopy(config.DEFAULTS))
        with self.assertRaises(config.ConfigError):
            config.apply_settings({("lora", "port"): "/dev/other"})  # not a runtime setting
        with self.assertRaises(config.ConfigError):
            config.apply_settings({("follow", "lock_distance_m"): 1.5})  # not above min_safe_distance
        with self.assertRaises(config.ConfigError):
            config.apply_settings({("follow", "lock_distance_m"): 7.5})  # too close to the LiDAR range limit
        self.assertEqual(config.get_config()["follow"]["lock_distance_m"], 3.0)
        config.apply_settings({("follow", "lock_distance_m"): 5.0})
        self.assertEqual(config.get_config()["follow"]["lock_distance_m"], 5.0)

    def test_save_moves_a_corrupt_file_aside_and_writes_a_valid_one(self):
        self.write("{broken")
        config.set_config(copy.deepcopy(config.DEFAULTS))
        config.save_settings(self.path)
        self.assertTrue(os.path.exists(self.path + ".corrupt"))
        self.assertEqual(config.load_config(self.path)["follow"]["lock_distance_m"], 3.0)


if __name__ == "__main__":
    unittest.main()
