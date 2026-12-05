import copy
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import config  # noqa: E402
import follow_mode as fm  # noqa: E402


def mon(distance, health="OK"):
    return {"distance": distance if health == "OK" else None, "health": health}


def veh(now, **over):
    data = {"connected": True, "armed": True, "mode": "GUIDED", "rel_alt": 6.0, "fix_type": 3,
            "satellites": 10, "battery_pct": 80, "ekf_ok": True, "heading": 0.0, "updated": now}
    data.update(over)
    return data


class Sim:
    """Drives a FollowController with a fake clock at the configured command rate."""

    def __init__(self, **follow_overrides):
        self.cfg = copy.deepcopy(config.DEFAULTS)
        self.cfg["features"]["lidar_obstacle_detection"] = True
        self.cfg["features"]["follow_mode"] = True
        self.cfg["follow"].update(follow_overrides)
        self.ctl = fm.FollowController(lambda: self.cfg)
        self.t = 1000.0
        self.dt = 1.0 / self.cfg["follow"]["command_rate_hz"]
        self.last = None
        self.events = []

    def step(self, distance, health="OK", comm_age=0.5, **veh_over):
        self.t += self.dt
        self.last = self.ctl.step(self.t, mon(distance, health), veh(self.t, **veh_over), comm_age)
        self.events += self.last.events
        return self.last

    def run(self, n, distance, **kw):
        for _ in range(n):
            self.step(distance, **kw)
        return self.last

    def lock_at(self, distance=2.8):
        self.ctl.begin(self.t)
        self.run(self.cfg["follow"]["acquire_samples"], distance)
        ok, code = self.ctl.request_lock()
        assert ok, code
        self.step(distance)
        assert self.ctl.state == fm.LOCKED


class PreflightTests(unittest.TestCase):
    def setUp(self):
        self.cfg = Sim().cfg
        self.ok_mon = mon(2.0)

    def check(self, **over):
        veh_over = {k: over.pop(k) for k in list(over) if k in veh(0)}
        return fm.preflight(self.cfg, veh(0, **veh_over), over.pop("mon", self.ok_mon), **over)

    def test_ready(self):
        self.assertIsNone(self.check())

    def test_each_reason(self):
        self.assertEqual(self.check(mon=mon(None, "ERROR")), "LIDAR_NOT_READY")
        self.assertEqual(self.check(armed=False), "NOT_ARMED")
        self.assertEqual(self.check(mode="LOITER"), "NOT_GUIDED")
        self.assertEqual(self.check(rel_alt=0.5), "ALTITUDE_LOW")
        self.assertEqual(self.check(rel_alt=None), "ALTITUDE_UNKNOWN")
        self.assertEqual(self.check(fix_type=1), "GPS")
        self.assertEqual(self.check(satellites=3), "GPS")
        self.assertEqual(self.check(ekf_ok=False), "EKF")
        self.assertEqual(self.check(ekf_ok=None), "EKF")
        self.assertEqual(self.check(battery_pct=10), "LOW_BATTERY")
        self.assertEqual(self.check(connected=False), "NO_VEHICLE")
        self.assertEqual(self.check(busy=True), "BUSY")
        self.assertEqual(self.check(link_lost=True), "LINK_LOST")

    def test_lidar_or_follow_disabled(self):
        self.cfg["features"]["lidar_obstacle_detection"] = False
        self.assertEqual(self.check(), "LIDAR_DISABLED")
        self.cfg["features"]["lidar_obstacle_detection"] = True
        self.cfg["features"]["follow_mode"] = False
        self.assertEqual(self.check(), "FOLLOW_DISABLED")


class AcquisitionTests(unittest.TestCase):
    def test_stable_target_then_lock(self):
        sim = Sim()
        sim.ctl.begin(sim.t)
        sim.run(5, 2.8)
        self.assertFalse(sim.ctl.candidate_ready())
        self.assertEqual(sim.ctl.request_lock(), (False, "NO_TARGET"))
        sim.run(10, 2.8)
        self.assertTrue(sim.ctl.candidate_ready())
        self.assertEqual(sim.ctl.request_lock(), (True, "LOCKING"))
        sim.step(2.8)
        self.assertEqual(sim.ctl.state, fm.LOCKED)
        self.assertAlmostEqual(sim.ctl.status()["lock_ref"], 2.8, places=2)

    def test_no_lock_on_bad_measurements(self):
        sim = Sim()
        sim.ctl.begin(sim.t)
        for distance, health in ((None, "ERROR"), (None, "STALE"), (7.9, "OK"), (5.0, "OK"), (1.0, "OK")):
            sim.ctl._samples.clear()
            sim.run(15, distance, health=health)
            self.assertFalse(sim.ctl.candidate_ready(), (distance, health))

    def test_noisy_target_is_not_stable(self):
        sim = Sim()
        sim.ctl.begin(sim.t)
        for i in range(20):
            sim.step(2.0 if i % 2 else 2.9)
        self.assertFalse(sim.ctl.candidate_ready())

    def test_acquire_timeout(self):
        sim = Sim(acquire_timeout_s=5)
        sim.ctl.begin(sim.t)
        action = None
        for _ in range(40):
            action = sim.step(None, health="OK")
            if action.exit_reason:
                break
        self.assertEqual(action.exit_reason, fm.EXIT_ACQUIRE_TIMEOUT)


class TrackingTests(unittest.TestCase):
    def test_follows_a_receding_target_gently(self):
        sim = Sim()
        sim.lock_at(3.0)
        first = sim.step(4.0)
        self.assertGreater(first.velocity, 0)
        self.assertLessEqual(first.velocity, sim.cfg["follow"]["max_accel_mps2"] * sim.dt + 1e-9)  # no jerk
        speeds = [sim.step(4.0 + 0.01 * i).velocity for i in range(40)]
        self.assertLessEqual(max(speeds), sim.cfg["follow"]["max_speed_mps"] + 1e-9)
        for a, b in zip(speeds, speeds[1:]):
            self.assertLessEqual(abs(b - a), sim.cfg["follow"]["max_accel_mps2"] * sim.dt + 1e-9)

    def test_holds_distance_inside_deadband(self):
        sim = Sim()
        sim.lock_at(3.0)
        self.assertEqual(sim.run(10, 3.1).velocity, 0.0)

    def test_never_backs_up_by_default_when_target_is_close(self):
        sim = Sim()
        sim.lock_at(3.0)
        self.assertEqual(sim.run(10, 2.0).velocity, 0.0)
        self.assertTrue(any("closer than lock distance" in e for e in sim.events))

    def test_retreat_only_when_enabled_and_limited(self):
        sim = Sim(allow_retreat=True)
        sim.lock_at(3.0)
        speeds = [sim.step(1.8).velocity for _ in range(30)]
        self.assertLess(min(speeds), 0)
        self.assertGreaterEqual(min(speeds), -sim.cfg["follow"]["max_retreat_mps"] - 1e-9)

    def test_never_advances_into_minimum_safe_distance(self):
        # Gain and horizon chosen so the safe-distance cap is the limiting factor.
        sim = Sim(lock_distance_m=1.6, min_safe_distance_m=1.5, gain=2.0, deadband_m=0.0,
                  horizon_s=5.0, max_accel_mps2=3.0)
        sim.lock_at(1.55)
        action = sim.step(1.7)
        cap = (1.7 - 1.5) / 5.0
        self.assertGreater(action.velocity, 0.0)
        self.assertLessEqual(action.velocity, cap + 1e-9)
        self.assertLessEqual(sim.step(1.45).velocity, 0.0)  # inside the safe distance: no forward motion

    def test_stays_below_minimum_altitude(self):
        sim = Sim()
        sim.lock_at(3.0)
        self.assertEqual(sim.step(4.0, rel_alt=1.0).velocity, 0.0)

    def test_different_object_is_not_followed(self):
        sim = Sim()
        sim.lock_at(3.0)
        sim.run(3, 4.0)
        jump = sim.step(7.0)  # distance jumps 3 m in one cycle: not the tracked target
        self.assertEqual(jump.velocity, 0.0)


class LossTests(unittest.TestCase):
    def test_target_loss_stops_then_holds_and_never_exits(self):
        sim = Sim()
        sim.lock_at(3.0)
        first = sim.step(7.95)  # beam sees nothing in range
        self.assertEqual(first.velocity, 0.0)  # stops advancing at once
        reasons = []
        for _ in range(30):
            action = sim.step(7.95)
            reasons.append(action.exit_reason)
        self.assertEqual(set(reasons), {None})  # target loss never leaves Follow
        self.assertEqual(sim.ctl.state, fm.HOLD)
        self.assertEqual(sim.ctl.hold_reason, fm.TARGET_LOST)
        self.assertTrue(any("Target lost" in e for e in sim.events))
        self.assertIsNone(sim.step(7.95).velocity)  # no velocity commands while holding

    def test_relock_needs_a_stable_target_and_a_new_lock(self):
        sim = Sim()
        sim.lock_at(3.0)
        sim.run(30, 7.95)
        self.assertEqual(sim.ctl.state, fm.HOLD)
        self.assertEqual(sim.ctl.request_lock(), (False, "NO_TARGET"))
        sim.run(12, 2.5)
        self.assertEqual(sim.ctl.state, fm.HOLD)  # target is back, but nothing resumes by itself
        self.assertTrue(sim.ctl.request_lock()[0])
        sim.step(2.5)
        self.assertEqual(sim.ctl.state, fm.LOCKED)

    def test_sensor_failure_holds_and_reports(self):
        sim = Sim()
        sim.lock_at(3.0)
        for _ in range(20):
            action = sim.step(None, health="ERROR")
            self.assertIsNone(action.exit_reason)
        self.assertEqual(sim.ctl.state, fm.HOLD)
        self.assertEqual(sim.ctl.hold_reason, fm.SENSOR_FAULT)
        self.assertTrue(any("LiDAR fault" in e for e in sim.events))

    def test_short_dropout_recovers(self):
        sim = Sim(lost_timeout_s=2.0)
        sim.lock_at(3.0)
        sim.run(3, None, health="STALE")
        self.assertEqual(sim.ctl.state, fm.LOCKED)
        self.assertGreater(sim.step(3.8).velocity, -1)  # tracking resumed
        self.assertEqual(sim.ctl.state, fm.LOCKED)


class UnlockAndOverrideTests(unittest.TestCase):
    def test_unlock_exits_from_every_state_and_clears_everything(self):
        for setup in ("acquiring", "locked", "hold"):
            with self.subTest(setup):
                sim = Sim()
                if setup == "acquiring":
                    sim.ctl.begin(sim.t)
                else:
                    sim.lock_at(3.0)
                    if setup == "hold":
                        sim.run(30, 7.95)
                self.assertTrue(sim.ctl.request_unlock())
                self.assertEqual(sim.step(3.0).exit_reason, fm.EXIT_UNLOCK)
                sim.ctl.finish()
                status = sim.ctl.status()
                self.assertEqual((status["state"], status["lock_ref"], status["tracked"], status["locked"]),
                                 (fm.IDLE, None, None, False))

    def test_unlock_when_idle_is_a_no_op(self):
        self.assertFalse(Sim().ctl.request_unlock())

    def test_flight_controller_and_pilot_override_follow(self):
        sim = Sim()
        sim.lock_at(3.0)
        self.assertEqual(sim.step(3.0, mode="LOITER").exit_reason, "FC_MODE:LOITER")
        sim.lock_at(3.0)
        self.assertEqual(sim.step(3.0, armed=False).exit_reason, fm.EXIT_DISARMED)
        sim.lock_at(3.0)
        self.assertEqual(sim.step(3.0, battery_pct=10).exit_reason, fm.EXIT_LOW_BATTERY)

    def test_silent_ground_station_holds_then_fails_safe(self):
        sim = Sim()
        sim.lock_at(3.0)
        action = sim.step(3.0, comm_age=7.0)
        self.assertTrue(action.hold)
        self.assertEqual((sim.ctl.state, sim.ctl.hold_reason), (fm.HOLD, fm.COMM_LOSS))
        self.assertEqual(sim.step(3.0, comm_age=25.0).exit_reason, fm.EXIT_COMM_LOSS)

    def test_stale_vehicle_data_holds(self):
        sim = Sim()
        sim.lock_at(3.0)
        sim.t += 10
        action = sim.ctl.step(sim.t, mon(3.0), veh(sim.t - 8), 0.5)
        self.assertTrue(action.hold)
        self.assertEqual(sim.ctl.hold_reason, fm.VEHICLE_DATA)


if __name__ == "__main__":
    unittest.main()
