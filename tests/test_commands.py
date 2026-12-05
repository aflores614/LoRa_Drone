import copy
import json
import os
import sys
import tempfile
import unittest
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import command_protocol as proto  # noqa: E402
import config  # noqa: E402
import flight_state  # noqa: E402
import lidar_distance  # noqa: E402
import lidar_monitor  # noqa: E402
from command_handler import CommandHandler  # noqa: E402
from flight_manager import FlightManager  # noqa: E402

KEY = b"0123456789abcdef0123456789abcdef"


def packet(text):
    return {"sender": "2", "payload": text, "rssi": "-40", "snr": "9"}


class ProtocolTests(unittest.TestCase):
    def test_sign_verify_and_tamper(self):
        signed = proto.build_command(KEY, 5, "SET_FOLLOW_DISTANCE", "4.5")
        self.assertEqual(proto.verify(KEY, signed), "CMD:5:SET_FOLLOW_DISTANCE:4.5")
        self.assertIsNone(proto.verify(KEY, signed.replace("4.5", "9.5")))
        self.assertIsNone(proto.verify(b"another key, 16+ chars", signed))
        self.assertIsNone(proto.verify(KEY, "CMD:5:UNLOCK"))
        self.assertIsNone(proto.verify(KEY, "CMD:5:UNLOCK:" + "0" * 16))

    def test_parse_command_rejects_malformed(self):
        ok = proto.parse_command("CMD:7:UNLOCK")
        self.assertEqual(ok, (7, "UNLOCK", None))
        for bad in ("CMD:x:UNLOCK", "CMD:7:FLY_AWAY", "CMD:7:UNLOCK:1", "CMD:7:SET_FOLLOW_DISTANCE",
                    "CMD:7:SET_FOLLOW_DISTANCE:3;rm", "CMD:7", "XXX:7:UNLOCK", "CMD:7:SET_FOLLOW_DISTANCE:" + "9" * 40):
            self.assertIsNone(proto.parse_command(bad), bad)

    def test_response_and_status_round_trip(self):
        rsp = proto.verify(KEY, proto.build_response(KEY, 9, "FOLLOW", "REJECT", "NOT_ARMED"))
        self.assertEqual(proto.parse_response(rsp), {"seq": 9, "name": "FOLLOW", "result": "REJECT", "code": "NOT_ARMED"})
        stat = proto.verify(KEY, proto.build_status(KEY, {"SH": "OK", "D": "2.85"}))
        self.assertEqual(proto.parse_status(stat), {"SH": "OK", "D": "2.85"})

    def test_key_file(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "k.txt")
            self.assertIsNone(proto.load_key(path))
            with open(path, "w") as f:
                f.write("short")
            self.assertIsNone(proto.load_key(path))
            with open(path, "w") as f:
                f.write(KEY.decode() + "\n")
            self.assertEqual(proto.load_key(path), KEY)

    def test_ground_station_copy_is_identical(self):
        gs = os.path.join(os.path.dirname(ROOT), "LoRa_Ground_Station", "command_protocol.py")
        if not os.path.exists(gs):
            self.skipTest("ground station folder not present")
        with open(os.path.join(ROOT, "command_protocol.py"), "rb") as a, open(gs, "rb") as b:
            self.assertEqual(a.read(), b.read())


class HandlerTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.state = os.path.join(self.tmp.name, "state.json")
        self.sent = []
        self.calls = []
        self.handler = self.make()

    def tearDown(self):
        self.tmp.cleanup()

    def dispatch(self, name, arg):
        self.calls.append((name, arg))
        if name == "BOOM":
            raise RuntimeError
        return "OK", "DONE"

    def make(self, key=KEY):
        return CommandHandler(self.dispatch, self.sent.append, key, self.state)

    def feed(self, seq, name, arg=None, handler=None):
        return (handler or self.handler).on_packet(packet(proto.build_command(KEY, seq, name, arg)))

    def last_reply(self):
        return proto.parse_response(proto.verify(KEY, self.sent[-1]))

    def test_valid_command_runs_once_and_is_acknowledged(self):
        self.assertTrue(self.feed(10, "UNLOCK"))
        self.assertEqual(self.calls, [("UNLOCK", None)])
        self.assertEqual(self.last_reply(), {"seq": 10, "name": "UNLOCK", "result": "OK", "code": "DONE"})

    def test_duplicate_is_answered_but_not_run_again(self):
        self.feed(10, "UNLOCK")
        self.feed(10, "UNLOCK")
        self.assertEqual(len(self.calls), 1)
        self.assertEqual(len(self.sent), 2)
        self.assertEqual(self.sent[0], self.sent[1])

    def test_replayed_and_delayed_commands_are_rejected(self):
        self.feed(10, "LOCK")
        self.feed(11, "STATUS")
        self.feed(9, "UNLOCK")  # delayed: older than what was already accepted
        self.assertEqual(len(self.calls), 2)
        reply = self.last_reply()
        self.assertEqual((reply["result"], reply["code"]), ("REJECT", "STALE_11"))
        self.assertEqual(self.handler.counters["stale"], 1)

    def test_forged_unsigned_and_malformed_packets_get_no_reply(self):
        self.assertTrue(self.handler.on_packet(packet("CMD:20:UNLOCK")))
        self.assertTrue(self.handler.on_packet(packet("CMD:20:UNLOCK:" + "a" * 16)))
        self.assertTrue(self.handler.on_packet(packet(proto.sign(KEY, "CMD:20:FLY_AWAY"))))
        self.assertTrue(self.handler.on_packet(packet(proto.sign(KEY, "CMD:abc"))))
        self.assertTrue(self.handler.on_packet(packet(proto.sign(b"x" * 32, "CMD:20:UNLOCK"))))
        self.assertEqual((self.calls, self.sent), ([], []))

    def test_other_packets_are_not_consumed(self):
        self.assertFalse(self.handler.on_packet(packet("y")))
        self.assertFalse(self.handler.on_packet(packet("TEST: ")))

    def test_no_key_means_no_commands(self):
        handler = self.make(key=None)
        self.assertTrue(handler.on_packet(packet(proto.build_command(KEY, 30, "UNLOCK"))))
        self.assertEqual((self.calls, self.sent), ([], []))

    def test_replay_still_fails_after_reboot(self):
        self.feed(40, "UNLOCK")
        rebooted = self.make()
        self.feed(40, "UNLOCK", handler=rebooted)
        self.feed(39, "UNLOCK", handler=rebooted)
        self.assertEqual(len(self.calls), 1)
        self.assertEqual(self.last_reply()["code"], "STALE_40")

    def test_status_keepalive_does_not_touch_the_disk(self):
        self.feed(50, "STATUS")
        self.assertFalse(os.path.exists(self.state))
        self.feed(51, "UNLOCK")
        with open(self.state) as f:
            self.assertEqual(json.load(f), {"last_seq": 51})

    def test_failing_command_returns_an_error_reply(self):
        self.handler._dispatch = self.dispatch
        self.assertTrue(self.handler.on_packet(packet(proto.sign(KEY, "CMD:60:STATUS"))))
        self.handler._dispatch = mock.Mock(side_effect=RuntimeError)
        self.feed(61, "LOCK")
        self.assertEqual((self.last_reply()["result"], self.last_reply()["code"]), ("ERR", "INTERNAL"))


class ManagerCommandTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.cfg_path = os.path.join(self.tmp.name, "config.json")
        with open(self.cfg_path, "w") as f:
            json.dump({"_help": "keep me", "lora": {"port": "/dev/custom"}}, f)
        self.patch = mock.patch.object(config, "CONFIG_PATH", self.cfg_path)
        self.patch.start()
        cfg = copy.deepcopy(config.DEFAULTS)
        cfg["lora"]["port"] = "/dev/custom"
        config.set_config(cfg)
        lidar_distance._sensor = None
        lidar_monitor.reset_monitor()
        flight_state.link_lost.clear()
        self.mgr = FlightManager(None, 2, KEY, os.path.join(self.tmp.name, "state.json"))
        self.sent = []
        self.mgr._send = self.sent.append

    def tearDown(self):
        self.patch.stop()
        lidar_distance._sensor = None
        lidar_monitor.reset_monitor()
        config.set_config(None)
        self.tmp.cleanup()

    def ready_vehicle(self, **over):
        data = {"connected": True, "armed": True, "mode": "GUIDED", "rel_alt": 6.0, "fix_type": 3,
                "satellites": 10, "battery_pct": 80, "ekf_ok": True, "updated": __import__("time").time()}
        data.update(over)
        self.mgr.vehicle._data.update(data)

    def enable_lidar_and_follow(self, distance=2.8):
        config.apply_settings({("features", "lidar_obstacle_detection"): True, ("features", "follow_mode"): True})
        sensor = lidar_distance.TFLuna(config.get_config()["lidar"], serial_factory=mock.Mock())
        sensor._readings.append((__import__("time").time() + 600, distance))
        lidar_distance._sensor = sensor

    def test_follow_is_unavailable_by_default(self):
        self.ready_vehicle()
        self.assertEqual(self.mgr.dispatch("FOLLOW", None), ("REJECT", "FOLLOW_DISABLED"))

    def test_follow_needs_lidar(self):
        config.apply_settings({("features", "follow_mode"): True})
        self.ready_vehicle()
        self.assertEqual(self.mgr.dispatch("FOLLOW", None), ("REJECT", "LIDAR_DISABLED"))
        self.assertEqual(self.mgr.follow_availability(), "UNAVAILABLE")

    def test_follow_accepted_when_everything_is_healthy(self):
        self.enable_lidar_and_follow()
        self.ready_vehicle()
        self.assertEqual(self.mgr.dispatch("FOLLOW", None), ("ACCEPTED", "STARTING"))
        self.assertTrue(self.mgr.pending.is_set())
        self.assertEqual(self.mgr.dispatch("FOLLOW", None), ("REJECT", "ALREADY_ACTIVE"))
        self.assertTrue(self.mgr.take_follow_request())
        self.assertFalse(self.mgr.take_follow_request())

    def test_follow_refused_when_not_flying_or_data_stale(self):
        self.enable_lidar_and_follow()
        self.ready_vehicle(armed=False)
        self.assertEqual(self.mgr.dispatch("FOLLOW", None), ("REJECT", "NOT_ARMED"))
        self.ready_vehicle(updated=0.0)
        self.assertEqual(self.mgr.dispatch("FOLLOW", None), ("REJECT", "VEHICLE_DATA"))
        self.ready_vehicle()
        self.mgr.busy.set()
        self.assertEqual(self.mgr.dispatch("FOLLOW", None), ("REJECT", "BUSY"))

    def test_lock_unlock_when_idle(self):
        self.assertEqual(self.mgr.dispatch("UNLOCK", None), ("OK", "NOT_ACTIVE"))
        self.assertEqual(self.mgr.dispatch("LOCK", None), ("REJECT", "NOT_ACTIVE"))

    def test_unlock_while_active_is_accepted_and_locked_state_rejects_other_changes(self):
        self.enable_lidar_and_follow()
        self.mgr.follow.begin(1.0)
        self.assertEqual(self.mgr.dispatch("UNLOCK", None), ("ACCEPTED", "UNLOCKING"))
        self.assertEqual(self.mgr.dispatch("LIDAR_DISABLE", None), ("REJECT", "FOLLOW_ACTIVE"))
        self.assertEqual(self.mgr.dispatch("FOLLOW_DISABLE", None), ("REJECT", "FOLLOW_ACTIVE"))
        self.assertEqual(self.mgr.dispatch("SET_FOLLOW_DISTANCE", "4.0"), ("REJECT", "FOLLOW_ACTIVE"))
        self.assertEqual(self.mgr.dispatch("FOLLOW", None), ("REJECT", "ALREADY_ACTIVE"))

    def test_set_follow_distance_validates(self):
        self.assertEqual(self.mgr.dispatch("SET_FOLLOW_DISTANCE", "4.5"), ("OK", "4.50"))
        self.assertEqual(config.get_config()["follow"]["lock_distance_m"], 4.5)
        for value, code in (("0.2", "OUT_OF_RANGE"), ("1.4", "OUT_OF_RANGE"), ("7.5", "OUT_OF_RANGE"),
                            ("abc", "INVALID"), ("nan", "INVALID"), ("inf", "INVALID")):
            self.assertEqual(self.mgr.dispatch("SET_FOLLOW_DISTANCE", value), ("REJECT", code), value)
        self.assertEqual(config.get_config()["follow"]["lock_distance_m"], 4.5)

    def test_lidar_cannot_be_switched_while_armed(self):
        self.ready_vehicle(armed=True)
        self.assertEqual(self.mgr.dispatch("LIDAR_ENABLE", None), ("REJECT", "ARMED"))
        self.enable_lidar_and_follow()
        self.assertEqual(self.mgr.dispatch("LIDAR_DISABLE", None), ("REJECT", "ARMED"))
        self.assertTrue(config.get_config()["features"]["lidar_obstacle_detection"])

    def test_lidar_enable_and_disable_on_the_ground(self):
        self.ready_vehicle(armed=False)
        with mock.patch.object(lidar_distance.TFLuna, "start", lambda self: None):
            self.assertEqual(self.mgr.dispatch("LIDAR_ENABLE", None), ("OK", "ENABLED"))
            self.assertTrue(config.get_config()["features"]["lidar_obstacle_detection"])
            self.assertEqual(self.mgr.dispatch("LIDAR_ENABLE", None), ("OK", "ALREADY"))
        self.mgr.monitor.stop()
        self.assertEqual(self.mgr.dispatch("LIDAR_DISABLE", None), ("OK", "DISABLED"))
        self.assertFalse(config.get_config()["features"]["lidar_obstacle_detection"])
        self.assertIsNone(lidar_distance._sensor)

    def test_lidar_enable_fails_cleanly_if_sensor_missing(self):
        self.ready_vehicle(armed=False)
        with mock.patch.object(lidar_distance.TFLuna, "_open", side_effect=OSError("no port")):
            self.assertEqual(self.mgr.dispatch("LIDAR_ENABLE", None), ("REJECT", "SENSOR_UNAVAILABLE"))
        self.assertFalse(config.get_config()["features"]["lidar_obstacle_detection"])

    def test_save_config_persists_only_the_four_settings(self):
        self.ready_vehicle(armed=False)
        self.mgr.dispatch("FOLLOW_ENABLE", None)
        self.mgr.dispatch("SET_FOLLOW_DISTANCE", "4.0")
        self.assertEqual(self.mgr.dispatch("SAVE_CONFIG", None), ("OK", "SAVED"))
        with open(self.cfg_path) as f:
            saved = json.load(f)
        self.assertEqual(saved["_help"], "keep me")
        self.assertEqual(saved["lora"], {"port": "/dev/custom"})  # unrelated settings untouched
        self.assertEqual(saved["follow"], {"lock_distance_m": 4.0})
        self.assertTrue(saved["features"]["follow_mode"])
        self.assertTrue(os.path.exists(self.cfg_path + ".bak"))
        # and they load again after a "reboot"
        reloaded = config.load_config(self.cfg_path)
        self.assertEqual((reloaded["follow"]["lock_distance_m"], reloaded["features"]["follow_mode"]), (4.0, True))

    def test_status_packet_is_signed_and_complete(self):
        self.enable_lidar_and_follow(2.85)
        self.ready_vehicle()
        self.assertEqual(self.mgr.dispatch("STATUS", None), ("OK", "STATUS"))
        fields = proto.parse_status(proto.verify(KEY, self.sent[-1]))
        self.assertEqual((fields["LE"], fields["SH"], fields["D"], fields["FA"], fields["FS"], fields["LD"]),
                         ("1", "OK", "2.85", "READY", "IDLE", "3.00"))
        self.assertLessEqual(len(self.sent[-1]), 240)


class GroundStationClientTests(unittest.TestCase):
    """The ground station's CommandClient talking to the drone's CommandHandler."""

    def setUp(self):
        gs = os.path.join(os.path.dirname(ROOT), "LoRa_Ground_Station")
        if not os.path.exists(os.path.join(gs, "lidar_controls.py")):
            self.skipTest("ground station folder not present")
        sys.path.insert(0, gs)
        import importlib
        self.lc = importlib.import_module("lidar_controls")
        self.tmp = tempfile.TemporaryDirectory()
        self.now = [5000.0]
        self.air = []            # packets on the air, ground station -> drone
        self.replies = []        # drone -> ground station
        self.executed = []
        self.drop_replies = False
        self.client = self.lc.CommandClient(KEY, os.path.join(self.tmp.name, "gs.json"), self.air.append,
                                            clock=lambda: self.now[0], retry_s=6.0, max_tries=3)
        self.handler = CommandHandler(self.dispatch, self.replies.append, KEY, os.path.join(self.tmp.name, "d.json"))
        self.results = []
        self.timeouts = []
        self.client.on_result = lambda *a: self.results.append(a)
        self.client.on_timeout = self.timeouts.append

    def tearDown(self):
        sys.path.remove(os.path.join(os.path.dirname(ROOT), "LoRa_Ground_Station"))
        self.tmp.cleanup()

    def dispatch(self, name, arg):
        self.executed.append(name)
        return "OK", "DONE"

    def deliver(self):
        """Hand the packets sent so far to the drone and its replies back."""
        while self.air:
            self.handler.on_packet(packet(self.air.pop(0)))
        while self.replies:
            reply = self.replies.pop(0)
            if self.drop_replies:
                continue
            self.client.handle_response(proto.parse_response(proto.verify(KEY, reply)))

    def test_command_round_trip(self):
        self.client.send("UNLOCK")
        self.deliver()
        self.assertEqual(self.executed, ["UNLOCK"])
        self.assertEqual(self.results, [("UNLOCK", "OK", "DONE")])
        self.assertEqual(self.client.pending, {})

    def test_lost_reply_is_repeated_and_command_runs_only_once(self):
        self.drop_replies = True
        self.client.send("UNLOCK")
        self.deliver()
        self.now[0] += 7
        self.client.tick()          # no reply yet: the same packet is sent again
        self.drop_replies = False
        self.deliver()
        self.assertEqual(self.executed, ["UNLOCK"])
        self.assertEqual(self.results, [("UNLOCK", "OK", "DONE")])

    def test_unanswered_command_times_out(self):
        self.client.send("STATUS")
        for _ in range(4):
            self.now[0] += 7
            self.client.tick()
        self.assertEqual(self.timeouts, ["STATUS"])
        self.assertEqual(len(self.air), 3)

    def test_sequence_numbers_grow_and_survive_a_restart(self):
        first = self.client.send("STATUS")
        second = self.client.send("STATUS")
        self.assertGreater(second, first)
        again = self.lc.CommandClient(KEY, os.path.join(self.tmp.name, "gs.json"), self.air.append,
                                      clock=lambda: 1.0)  # clock far in the past
        self.assertGreater(again.send("STATUS"), second)

    def test_client_resyncs_after_a_stale_rejection(self):
        self.handler._last_seq = 9_000_000_000  # the drone has seen much higher numbers
        self.client.send("UNLOCK")
        self.deliver()
        self.deliver()
        self.assertEqual(self.executed, ["UNLOCK"])
        self.assertEqual(self.results, [("UNLOCK", "OK", "DONE")])


if __name__ == "__main__":
    unittest.main()
