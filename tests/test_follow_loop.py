"""Runs FlightManager.run_follow() on the main thread against a fake LoRa port and fake autopilot."""
import copy
import os
import sys
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import command_protocol as proto  # noqa: E402
import config  # noqa: E402
import flight_state  # noqa: E402
import follow_mode as fm  # noqa: E402
import lidar_distance  # noqa: E402
import lidar_monitor  # noqa: E402
import LoRa_Commands  # noqa: E402
from flight_manager import FlightManager  # noqa: E402
from pymavlink import mavutil  # noqa: E402

KEY = b"0123456789abcdef0123456789abcdef"


class FakeSer:
    timeout = 1

    def __init__(self):
        self.buf = bytearray()
        self.lock = threading.Lock()

    @property
    def in_waiting(self):
        with self.lock:
            return len(self.buf)

    def read(self, n):
        with self.lock:
            data = bytes(self.buf[:n])
            del self.buf[:n]
            return data

    def push(self, payload):
        line = f"+RCV=2,{len(payload)},{payload},-40,9\r\n".encode()
        with self.lock:
            self.buf.extend(line)


class FakeAutopilot:
    target_system = 1
    target_component = 1

    def __init__(self):
        self.mav = mock.Mock()
        self.custom_mode = 4  # GUIDED
        self.armed = True
        self.modes_set = []

    def mode_mapping(self):
        return {"GUIDED": 4, "LOITER": 5, "RTL": 6}

    def set_mode(self, mode_id):
        self.modes_set.append(mode_id)
        self.custom_mode = mode_id

    def recv_match(self, type=None, blocking=False, timeout=None):
        base = mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0
        beat = SimpleNamespace(get_type=lambda: "HEARTBEAT", get_srcSystem=lambda: 1, base_mode=base,
                               custom_mode=self.custom_mode)
        types = [type] if isinstance(type, str) else (type or [])
        if types and "HEARTBEAT" not in types:
            time.sleep(0.01)
            return None
        return beat

    def velocities(self):
        out = []
        for call in self.mav.send.call_args_list:
            msg = call[0][0]
            if msg.get_type() == "SET_POSITION_TARGET_LOCAL_NED":
                out.append(msg)
        return out


class FollowLoopTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        cfg = copy.deepcopy(config.DEFAULTS)
        cfg["features"].update(lidar_obstacle_detection=True, follow_mode=True)
        cfg["follow"].update(command_rate_hz=20, acquire_samples=2, status_period_s=0.5)
        cfg["lidar"]["update_rate_hz"] = 100
        config.set_config(cfg)
        self.cfg = cfg
        lidar_monitor.reset_monitor()
        flight_state.link_lost.clear()
        self.set_distance(2.8)
        self.sent = []
        patcher = mock.patch("flight_manager.notify_async", side_effect=self.sent.append)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.ser = FakeSer()
        self.master = FakeAutopilot()
        self.mgr = FlightManager(self.ser, 2, KEY, os.path.join(self.tmp.name, "state.json"))
        self.mgr.install()
        self.mgr.attach_vehicle(self.master)
        self.mgr.vehicle.update(self.master)
        self.seq = 100
        LoRa_Commands.reset_poll_buffer()

    def tearDown(self):
        LoRa_Commands.set_packet_hook(None)
        lidar_distance._sensor = None
        lidar_monitor.reset_monitor()
        config.set_config(None)
        self.tmp.cleanup()

    def set_distance(self, distance):
        sensor = lidar_distance.TFLuna(self.cfg["lidar"], serial_factory=mock.Mock())
        sensor._readings.append((time.time() + 600, distance))
        lidar_distance._sensor = sensor

    def command_later(self, delay, name, arg=None):
        self.seq += 1
        text = proto.build_command(KEY, self.seq, name, arg)
        timer = threading.Timer(delay, self.ser.push, args=(text,))
        timer.daemon = True
        timer.start()

    def responses(self):
        out = []
        for text in self.sent:
            body = proto.verify(KEY, text)
            if body and body.startswith("RSP:"):
                out.append(proto.parse_response(body))
        return out

    def states(self):
        out = []
        for text in self.sent:
            body = proto.verify(KEY, text)
            if body and body.startswith("STAT:"):
                out.append(proto.parse_status(body)["FS"])
        return out

    def run_loop(self):
        self.mgr.handler.last_authenticated = time.time()
        result = []
        thread = threading.Thread(target=lambda: result.append(self.mgr.run_follow()), daemon=True)
        thread.start()
        return thread, result

    def test_lock_follow_then_unlock(self):
        self.command_later(0.3, "LOCK")
        self.command_later(0.5, "STATUS")
        self.command_later(1.2, "UNLOCK")
        thread, result = self.run_loop()
        time.sleep(0.8)
        self.set_distance(4.0)  # the target moves away
        thread.join(timeout=5)
        self.assertFalse(thread.is_alive())
        self.assertEqual(result, [fm.EXIT_UNLOCK])
        replies = {(r["name"], r["result"]) for r in self.responses()}
        self.assertIn(("LOCK", "ACCEPTED"), replies)
        self.assertIn(("UNLOCK", "ACCEPTED"), replies)
        self.assertIn(("STATUS", "OK"), replies)
        self.assertIn("LOCKED", self.states())
        self.assertEqual(self.states()[-1], "IDLE")
        forward = [m.vx for m in self.master.velocities() if m.type_mask == 0b110111000111]
        self.assertTrue(any(v > 0 for v in forward), "drone moved toward the receding target")
        self.assertLessEqual(max(forward), self.cfg["follow"]["max_speed_mps"] + 1e-9)
        self.assertEqual(self.master.velocities()[-1].type_mask, 0b110111111000)  # ends with a hold command
        self.assertTrue(any("Follow exited (UNLOCK)" in s for s in self.sent))
        self.assertEqual(self.mgr.follow.status()["state"], fm.IDLE)
        self.assertFalse(self.mgr.busy.is_set())
        self.assertEqual(self.master.modes_set, [])  # exit mode guided_hold: no mode change

    def test_unlock_switches_to_configured_safe_mode(self):
        self.cfg["follow"]["exit_mode"] = "loiter"
        self.command_later(0.3, "UNLOCK")
        thread, result = self.run_loop()
        thread.join(timeout=5)
        self.assertEqual(result, [fm.EXIT_UNLOCK])
        self.assertEqual(self.master.modes_set, [5])

    def test_pilot_takeover_ends_follow_without_the_pi_touching_the_mode(self):
        thread, result = self.run_loop()
        time.sleep(0.3)
        self.master.custom_mode = 5  # pilot switches to LOITER
        thread.join(timeout=5)
        self.assertEqual(result, ["FC_MODE:LOITER"])
        self.assertEqual(self.master.modes_set, [])
        self.assertEqual(self.master.velocities(), [])  # nothing was sent to the autopilot

    def test_lock_without_target_is_refused(self):
        self.set_distance(7.95)  # nothing in range
        self.command_later(0.3, "LOCK")
        self.command_later(0.8, "UNLOCK")
        thread, result = self.run_loop()
        thread.join(timeout=5)
        locked = [r for r in self.responses() if r["name"] == "LOCK"]
        self.assertEqual((locked[0]["result"], locked[0]["code"]), ("REJECT", "NO_TARGET"))
        self.assertNotIn("LOCKED", self.states())

    def test_silent_ground_station_triggers_failsafe_exit(self):
        self.cfg["follow"].update(comm_hold_s=1.0, comm_exit_s=2.0)
        thread, result = self.run_loop()
        thread.join(timeout=6)
        self.assertEqual(result, [fm.EXIT_COMM_LOSS])

    def test_non_command_input_is_rejected_while_following(self):
        self.ser.push("5")  # a legacy menu choice
        self.command_later(0.5, "UNLOCK")
        thread, result = self.run_loop()
        thread.join(timeout=5)
        self.assertTrue(any(s.startswith("ERROR:Follow active") for s in self.sent))

    def test_disarm_ends_follow(self):
        thread, result = self.run_loop()
        time.sleep(0.3)
        self.master.armed = False
        thread.join(timeout=5)
        self.assertEqual(result, [fm.EXIT_DISARMED])


if __name__ == "__main__":
    unittest.main()
