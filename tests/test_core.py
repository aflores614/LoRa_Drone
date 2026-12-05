import copy
import importlib
import json
import os
import sys
import tempfile
import time
import unittest
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import config  # noqa: E402
import lidar_distance  # noqa: E402
import LoRa_Commands  # noqa: E402
from get_location import offset_position  # noqa: E402


class FakeSerial:
    def __init__(self, lines=()):
        self.lines = list(lines)
        self.written = []

    def readline(self):
        if self.lines:
            return self.lines.pop(0)
        time.sleep(0.01)
        return b""

    def write(self, data):
        self.written.append(data)

    def read_all(self):
        return b""


def frame(dist_cm, strength, temp=0):
    body = bytearray([0x59, 0x59, dist_cm & 0xFF, dist_cm >> 8, strength & 0xFF, strength >> 8,
                      temp & 0xFF, temp >> 8])
    body.append(sum(body) & 0xFF)
    return bytes(body)


class ConfigTests(unittest.TestCase):
    def test_shipped_config_matches_defaults_and_lidar_is_off(self):
        cfg = config.load_config(os.path.join(ROOT, "config.json"))
        self.assertEqual(cfg, config.DEFAULTS)
        self.assertFalse(cfg["features"]["lidar_obstacle_detection"])
        self.assertFalse(cfg["features"]["force_arm"])
        # hardware values must stay what the code used before config existed
        self.assertEqual((cfg["lora"]["port"], cfg["lora"]["baud"], cfg["lora"]["ground_address"]),
                         ("/dev/ttyUSB1", 115200, 2))
        self.assertEqual((cfg["mavlink"]["port"], cfg["mavlink"]["baud"]), ("/dev/ttyAMA0", 57600))
        self.assertEqual((cfg["lora"]["sf"], cfg["lora"]["bw"], cfg["lora"]["cr"], cfg["lora"]["preamble"]),
                         (8, 7, 1, 12))

    def _load(self, data):
        with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
            f.write(data if isinstance(data, str) else json.dumps(data))
        try:
            return config.load_config(f.name)
        finally:
            os.unlink(f.name)

    def test_partial_file_keeps_defaults_and_enables_lidar(self):
        cfg = self._load({"features": {"lidar_obstacle_detection": True}})
        self.assertTrue(cfg["features"]["lidar_obstacle_detection"])
        self.assertEqual(cfg["flight"], config.DEFAULTS["flight"])

    def test_invalid_values_are_rejected(self):
        for bad in ({"flight": {"max_altitude_m": 9999}},
                    {"features": {"force_arm": "yes"}},
                    {"lora": {"baud": "fast"}},
                    {"obstacle": {"on_detect": "explode"}},
                    {"flight": {"min_altitude_m": 50, "default_altitude_m": 60, "max_altitude_m": 40}},
                    {"flight": {"waypoint_timeout_s": float("nan")}},
                    {"lora": "oops"}):
            with self.subTest(bad=bad), self.assertRaises(config.ConfigError):
                self._load(bad)

    def test_broken_json_is_rejected(self):
        with self.assertRaises(config.ConfigError):
            self._load("{not json")


class ParserTests(unittest.TestCase):
    def setUp(self):
        config.set_config(copy.deepcopy(config.DEFAULTS))

    def test_payload_with_commas_uses_declared_length(self):
        p = LoRa_Commands.parse_rcv(b"+RCV=1,9,12.3,45.6,-50,11\r\n")
        self.assertEqual((p["payload"], p["rssi"], p["snr"], p["sender"]), ("12.3,45.6", "-50", "11", "1"))

    def test_plain_payload(self):
        p = LoRa_Commands.parse_rcv("+RCV=2,1,y,-40,9")
        self.assertEqual(p["payload"], "y")

    def test_bad_length_falls_back(self):
        p = LoRa_Commands.parse_rcv(b"+RCV=1,99,abc,-50,11")
        self.assertEqual(p["payload"], "abc")

    def test_garbage_is_ignored(self):
        for raw in (b"", b"+OK", b"+RCV=", b"+RCV=1,x", b"\xff\xfe+RCV=1,1,a,1,1"):
            self.assertIsNone(LoRa_Commands.parse_rcv(raw), raw)

    def test_non_utf8_payload_does_not_raise(self):
        p = LoRa_Commands.parse_rcv(b"+RCV=1,2,\xff\xfe,-50,11")
        self.assertIsNotNone(p)

    def test_read_command_skips_link_test_traffic(self):
        ser = FakeSerial([b"+RCV=2,3,ACK,-50,11\r\n", b"+RCV=2,7,TEST:xx,-50,11\r\n",
                          b"+OK\r\n", b"+RCV=2,2,7 ,-50,11\r\n"])
        self.assertEqual(LoRa_Commands.read_command(ser, timeout_s=3), "7")

    def test_read_command_timeout(self):
        self.assertEqual(LoRa_Commands.read_command(FakeSerial(), timeout_s=0.2), "No input")

    def test_send_command_frame_uses_byte_length(self):
        ser = FakeSerial()
        with mock.patch("LoRa_Commands.time.sleep"):
            LoRa_Commands.send_command(ser, 2, "INFO:hi")
        self.assertEqual(ser.written, [b"AT+SEND=2,7,INFO:hi\r\n"])


class LidarTests(unittest.TestCase):
    ARGS = (100, 0.2, 8.0)

    def test_decode_and_checksum(self):
        buf = bytearray(frame(250, 500))
        self.assertEqual(lidar_distance.parse_frames(buf, *self.ARGS), [2.5])
        self.assertEqual(len(buf), 0)

    def test_bad_checksum_and_resync(self):
        good = frame(300, 500)
        bad = bytearray(frame(100, 500))
        bad[8] ^= 0xFF
        buf = bytearray(b"\x00\x01" + bytes(bad) + good[:4])
        self.assertEqual(lidar_distance.parse_frames(buf, *self.ARGS), [])
        buf.extend(good[4:])
        self.assertEqual(lidar_distance.parse_frames(buf, *self.ARGS), [3.0])

    def test_weak_signal_means_no_target_in_range(self):
        self.assertEqual(lidar_distance.parse_frames(bytearray(frame(0, 10)), *self.ARGS), [8.0])

    def test_saturated_signal_is_close(self):
        self.assertEqual(lidar_distance.parse_frames(bytearray(frame(500, 0xFFFF)), *self.ARGS), [0.2])

    def test_close_reading_is_never_turned_into_clear(self):
        # original code mapped anything under 0.25 m to 8 m (clear)
        self.assertEqual(lidar_distance.parse_frames(bytearray(frame(10, 500)), *self.ARGS), [0.2])

    def test_sample_rate_frame(self):
        self.assertEqual(lidar_distance.sample_rate_command(250),
                         bytes([0x5A, 0x06, 0x03, 250, 0, (0x5A + 6 + 3 + 250) & 0xFF]))

    def test_disabled_by_default_opens_nothing(self):
        config.set_config(config.load_config(os.path.join(ROOT, "config.json")))
        with mock.patch("serial.Serial", side_effect=AssertionError("port opened")):
            self.assertFalse(lidar_distance.start_lidar())
        self.assertEqual(lidar_distance.check_obstacle(3), lidar_distance.DISABLED)
        self.assertIsNone(lidar_distance.get_current_distance())

    def test_status_clear_obstacle_invalid(self):
        cfg = copy.deepcopy(config.DEFAULTS)
        cfg["lidar"]["stale_after_s"] = 0.3
        sensor = lidar_distance.TFLuna(cfg["lidar"], serial_factory=mock.Mock())
        lidar_distance._sensor = sensor
        try:
            self.assertEqual(lidar_distance.check_obstacle(3), lidar_distance.INVALID)  # no data yet
            sensor._readings.append((time.time(), 5.0))
            self.assertEqual(lidar_distance.check_obstacle(3), lidar_distance.CLEAR)
            sensor._readings.append((time.time(), 1.0))
            sensor._readings.append((time.time(), 1.0))
            self.assertEqual(lidar_distance.check_obstacle(3), lidar_distance.OBSTACLE)
            time.sleep(0.4)
            self.assertEqual(lidar_distance.check_obstacle(3), lidar_distance.INVALID)  # stale
        finally:
            lidar_distance._sensor = None


class GeoTests(unittest.TestCase):
    def test_offset_uses_degrees(self):
        lat, lon = offset_position(10.0, 20.0, 111.32, 0)
        self.assertAlmostEqual(lat, 10.0 + 111.32 / 6378137.0 * 57.29578, places=6)
        self.assertAlmostEqual(lon, 20.0, places=6)
        lat, lon = offset_position(0.0, 0.0, 100.0, 90)
        self.assertAlmostEqual(lat, 0.0, places=6)
        self.assertGreater(lon, 0)


class ImportSafetyTests(unittest.TestCase):
    def test_importing_modules_touches_no_hardware(self):
        names = ["main", "set_movment", "get_location", "Signal_Test", "Range_Test", "drone_menu",
                 "arm_drone", "takeoff", "land", "check_pre_arm", "connect_to_vehicle", "abort_mission",
                 "log_file", "reading_pararmeters", "lidar_monitor", "follow_mode", "flight_manager",
                 "command_handler", "command_protocol", "make_key"]
        with mock.patch("serial.Serial", side_effect=AssertionError("serial opened at import")):
            for name in names:
                sys.modules.pop(name, None)
                importlib.import_module(name)


if __name__ == "__main__":
    unittest.main()
