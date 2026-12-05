# LiDAR obstacle protection and FOLLOW mode

This describes what the software does, what it cannot do, and how to install and test it.
Read **Known limitations** before flying anything near people.

## 1. What FOLLOW is (and is not)

FOLLOW here is **range-keeping**: the drone keeps `follow.lock_distance_m` (default 3.0 m) from whatever
the forward-pointing LiDAR sees, moving only **forward or back along the LiDAR axis** at limited speed.
The operator looks at the scene, confirms the object in front of the drone is the intended target,
then sends LOCK.

- A single-point LiDAR measures distance only. It **cannot tell a person from a wall or a tree**, and it
  cannot follow sideways motion. A target that leaves the beam is "lost" and the drone holds position.
- Nothing in the software claims person identification or tracking. For real person following you need a
  camera with a person detector (for example a Raspberry Pi camera with a small detection model) or a
  scanning LiDAR / rotating-servo LiDAR (see section 10).
- Do not test around people until it has been validated on the bench, in simulation, and in a controlled
  open area with a safety pilot holding the RC transmitter.

## 2. Files

New drone files: `config.py` (extended), `lidar_monitor.py`, `follow_mode.py`, `flight_manager.py`,
`command_handler.py`, `command_protocol.py`, `make_key.py`, `fake_lidar.py`, `flight_state.py`, `mav_utils.py`
(extended), `tests/`.
Changed drone files: `config.json`, `lidar_distance.py`, `LoRa_Commands.py`, `set_movment.py`,
`Signal_Test.py`, `drone_menu.py`, `main.py`.
Ground station: `main.py` (changed), `lidar_controls.py` (new), `command_protocol.py` (new, identical copy).

The existing flat layout was kept instead of the suggested folder tree: moving modules would break the
existing imports and scripts for no functional gain. Responsibilities map as follows:

| Suggested | Here |
|---|---|
| lidar/lidar_sensor.py | `lidar_distance.py` (frame decoding, filter, thread) |
| lidar/lidar_monitor.py + obstacle_avoidance.py | `lidar_monitor.py` (health, obstacle state) + `set_movment.py` (stop/refuse) |
| flight_modes/follow_mode.py | `follow_mode.py` (state machine) |
| flight_modes/flight_manager.py | `flight_manager.py` (commands + Follow loop) |
| communication/command_handler.py | `command_handler.py`, `command_protocol.py`, `LoRa_Commands.py` |
| ground_station/lidar_controls.py | `lidar_controls.py` |

## 3. Configuration (`config.json`)

Settings are loaded when the Pi starts. A **missing or corrupt file, or an invalid value, never stops the
program**: the safe default is used for that value (all defaults if settings contradict each other) and the
ground station is warned. Unknown keys and keys starting with `_` are ignored.

| Your name | Key | Default |
|---|---|---|
| LiDAR Enabled | `features.lidar_obstacle_detection` | **false** (no LiDAR mounted yet) |
| Obstacle avoidance | `features.obstacle_avoidance` | true (only matters when LiDAR is on) |
| Follow Mode Enabled | `features.follow_mode` | false |
| Follow Lock Distance | `follow.lock_distance_m` | 3.0 (acquisition range **and** kept distance) |
| Minimum Safe Distance | `follow.min_safe_distance_m` (Follow) / `obstacle.safe_distance_m` (other flight) | 1.5 / 3.0 |
| Maximum Valid LiDAR Distance | `lidar.max_valid_m` | 8.0 |
| Sensor Update Rate | `lidar.update_rate_hz` (monitor) / `lidar.sample_rate_hz` (sensor output) | 10 / 250 |
| Distance Filtering | `lidar.filter_enabled` (median of `lidar.median_window`) | true |

The ground station can change and save four settings: LiDAR on/off, Follow on/off, obstacle avoidance
(config only), and the lock distance. A change is applied in memory at once and written to `config.json`
only by SAVE_CONFIG, which touches **only those keys**, keeps every other setting and comment, writes
atomically, and keeps the previous file as `config.json.bak`. A corrupt file is moved to `.corrupt` first.
LiDAR on/off is refused while armed or while Follow is active; the lock distance cannot change during Follow.

## 4. Follow state machine

```
                FOLLOW accepted (all checks pass)
        IDLE ───────────────────────────────────────► ACQUIRING
          ▲                                               │  stable target within lock distance
          │                                               │  + operator LOCK
          │ UNLOCK (always)                               ▼
          └──────────────── HOLD ◄──────────────────── LOCKED
                             │   target lost / LiDAR fault /      ▲
                             │   ground station silent / no       │
                             │   autopilot data                   │
                             └──── stable target again AND LOCK ──┘
```

- **FOLLOW checks** (all must pass, else refused with a reason shown in the GCS): Follow enabled; LiDAR
  enabled and healthy; autopilot connected with fresh data; armed; GUIDED mode; altitude at least
  `follow.min_altitude_m`; GPS fix and satellites; EKF healthy; battery above `follow.min_battery_percent`
  (if reported); no other flight command running; no link-loss recovery in progress.
- **ACQUIRING**: needs `acquire_samples` readings inside `[min_safe, lock_distance]` that agree within
  `acquire_tolerance_m`. Nothing moves yet. LOCK is refused without a stable target.
- **LOCKED**: a proportional controller on a forward/back velocity command in the body frame.
  Limits: `max_speed_mps`, acceleration `max_accel_mps2`, dead band, never forward into
  `min_safe_distance_m`, no motion below `follow.min_altitude_m`, no backing up unless
  `follow.allow_retreat` is true (the rear is not covered by the sensor). Altitude and sideways speed are
  commanded to zero. A reading that jumps more than `follow.jump_m` is treated as a different object, not
  followed.
- **Target lost / LiDAR fault**: the drone stops advancing at once; after `lost_timeout_s` it enters HOLD.
  It never continues in the last direction and never leaves Follow by itself. Resuming needs a new stable
  target **and** a new LOCK.
- **UNLOCK** is the only normal exit, from any state. It stops motion, clears the lock and all tracking
  variables, applies `follow.exit_mode` (`guided_hold` stay in GUIDED holding position, `loiter`, or `rtl`
  using ArduPilot's own modes) and confirms to the GCS.
- **Overrides that end Follow immediately** and are not blocked by the lock: disarmed, flight mode no
  longer GUIDED (pilot takeover or an autopilot failsafe; the Pi then sends no mode change of its own),
  low battery, and ground-station silence beyond `comm_exit_s` (the normal link-loss return home then
  runs). Silence beyond `comm_hold_s` first holds position. The Pi never disables or fights Pixhawk
  failsafes. While Follow is active the Pi rejects other flight commands ("send UNLOCK first").
- Ground station keep-alive: a signed STATUS every 2 s while Follow is active (the GCS does this
  automatically).

## 5. Global LiDAR obstacle protection

One module, `lidar_monitor.py`, decides whether the LiDAR can be trusted and whether there is an
obstacle, independent of any flight mode. It reports `health` (OFF / OK / STALE / ERROR) and `obstacle`
(OFF / CLEAR / OBSTACLE / UNKNOWN). It filters readings (median), rejects bad frames (checksum, weak
signal), detects stale data, and uses hysteresis (`obstacle.hysteresis_m`, `clear_samples`) so the state
does not flicker. **A sensor that stops working is reported as ERROR and UNKNOWN, never as "clear",
and the safety layer is never switched off silently.**

What it protects, honestly:

| Situation | Pi behaviour |
|---|---|
| GUIDED flight started from the menu (movement, waypoint, circle, return home), and Follow | Refuses a command that would approach an obstacle in the LiDAR direction, stops one in progress (hold position), allows movement away (backwards, or when the heading shows the target is outside `obstacle.relevant_half_angle_deg` of the nose), and reports to the GCS |
| Stabilize, AltHold, Loiter, PosHold, Auto, RTL, Land, Brake (pilot or autopilot in control) | **Warning only** ("obstacle X m ahead, mode not guarded by the Pi"). The Pi does not change the mode or fight the pilot. |
| LiDAR failure | ERROR reported to the GCS; Follow holds; GUIDED moves follow `lidar.on_invalid` (`warn_only` or `hold`) |

Coverage: **one narrow beam, assumed to point along the nose.** It does not see the sides, back, above or
below. It is obstacle *detection* in one direction, not collision avoidance. ArduPilot's own avoidance in
the other modes needs a proximity/rangefinder source configured on the Pixhawk, and does not exist in
Stabilize/AltHold; this software does not configure it.

## 6. Command protocol

Existing text messages (`INPUT:`, `MENU:`, `INFO:`, `ACK:`, `ERROR:`, `TEST:`) are unchanged. New
traffic uses the same `AT+SEND` text packets:

```
GCS → drone   CMD:<seq>:<NAME>[:<arg>]:<mac>
drone → GCS   RSP:<seq>:<NAME>:<OK|ACCEPTED|REJECT|ERR>:<code>:<mac>
drone → GCS   STAT:<KEY>=<value>,...:<mac>
drone → GCS   WARN:<text>            (unsigned display messages, like INFO:)
```

Commands: `FOLLOW`, `LOCK`, `UNLOCK`, `STATUS`, `LIDAR_ENABLE`, `LIDAR_DISABLE`, `SET_FOLLOW_DISTANCE:<m>`,
`SAVE_CONFIG`, plus `FOLLOW_ENABLE` / `FOLLOW_DISABLE` for the GCS Follow on/off control.

- `<mac>`: first 16 hex characters of HMAC-SHA256 (shared key, `command_key.txt`) over everything before it.
- A command with a bad or missing signature, or one that is malformed, is **dropped with no reply**.
- `<seq>` must be higher than the last accepted. A lower one gets `REJECT:STALE_<n>` (replayed or delayed);
  a repeated one is answered from the stored reply **without running again**. The last number is kept on
  disk for state-changing commands, so a replay fails even after a Pi reboot. The GCS seeds its numbers
  from the clock, keeps them on disk, repeats an unanswered command up to 3 times (6 s apart) and resyncs
  automatically after a STALE reply.
- Every accepted command gets exactly one reply. `ACCEPTED` means queued/under way (see the next STAT).
- Reject codes shown by the GCS include `NOT_ARMED`, `NOT_GUIDED`, `LIDAR_DISABLED`, `LIDAR_NOT_READY`,
  `ALTITUDE_LOW`, `GPS`, `EKF`, `LOW_BATTERY`, `BUSY`, `ALREADY_ACTIVE`, `NO_TARGET`, `FOLLOW_ACTIVE`,
  `ARMED`, `OUT_OF_RANGE`, `INVALID`, `SENSOR_UNAVAILABLE`.
- STAT fields: `LE` LiDAR enabled, `SH` sensor health, `D` distance, `AGE` seconds since last data, `OB`
  obstacle, `OA` avoidance (ACTIVE/DEGRADED/OFF), `FA` follow availability, `FS` follow state, `FR` hold
  reason, `TL` target locked, `TD` target distance, `LD` lock distance, `FE` follow enabled, `FM` flight
  mode, `AR` armed, `BAT` battery %, `CW` config warnings. Sent on STATUS, on every Follow state change,
  every 2 s in Follow and every 10 s when idle.

**Security scope:** the new commands are signed (cannot be forged or replayed) but **not encrypted**, and
the existing legacy menu replies (`y`, `1`-`8`, numbers) are still unauthenticated, as before. Anyone with
`command_key.txt` can command the drone: keep it off shared drives and do not commit it.

## 7. Installation on the Raspberry Pi

```
pip install -r requirements.txt            # pyserial, pymavlink
python3 make_key.py                        # creates command_key.txt (chmod 600)
```
1. Copy `command_key.txt` to the ground station folder (next to its `main.py`) with a USB stick.
2. Wire the TF-Luna to a USB-UART adapter, point `lidar.port` at it (prefer `/dev/serial/by-id/...`), mount it
   **pointing straight ahead along the nose**, then set `features.lidar_obstacle_detection` to true (or send
   LIDAR_ENABLE from the GCS while disarmed) and, for Follow, `features.follow_mode` to true.
3. Check `python3 lidar_distance.py` prints distances before using it with the drone.
4. Run `python3 main.py`. Start the ground station with `py main.py` (reinstall nothing new; the old
   `dist\LoRa Ground Control.exe` was built before these changes and must be rebuilt to include them).

## 8. Test plan

Run all offline tests (no hardware): `python tests/test_core.py`, `test_flight.py`, `test_follow.py`,
`test_follow_loop.py`, `test_commands.py`, `test_safety.py`.

| Test | Expected | Covered by |
|---|---|---|
| LiDAR disabled | Follow unavailable; nothing opened | `test_follow_is_unavailable_by_default`, `test_disabled_by_default_opens_nothing` |
| LiDAR enabled | Sensor initialises, health OK | `test_lidar_enable_and_disable_on_the_ground`, simulator run |
| Target within 3 m | Acquisition evaluated, LOCK needed | `AcquisitionTests` |
| Invalid target measurement | No target lock | `test_no_lock_on_bad_measurements`, `test_lock_without_target_is_refused` |
| Target temporarily lost | Stop, then HOLD, never exits | `LossTests` |
| GCS sends UNLOCK | Follow exits, lock cleared, confirmed | `test_unlock_exits_from_every_state...`, `test_lock_follow_then_unlock` |
| GCS sends invalid command | Rejected / dropped, no effect | `HandlerTests` (forged, unsigned, malformed, replay, duplicate) |
| Obstacle detected | Approaching movement prevented, away allowed | `test_obstacle_prevents_the_approaching_command`, `test_movement_away_from_obstacle_is_allowed` |
| LiDAR data stale | Warning, health STALE/ERROR, never clear | `test_stale_data_is_unknown_then_error_never_clear` |
| LoRa lost | Hold, then link-loss failsafe | `test_silent_ground_station_triggers_failsafe_exit`, `test_silent_ground_station_holds_then_fails_safe` |
| Configuration saved | Persists after reboot, other keys kept | `test_save_config_persists_only_the_four_settings` |
| Configuration corrupted | Safe defaults, no crash | `ConfigRecoveryTests` |

Stages (do not skip ahead): (1) desktop unit tests; (2) bench, **propellers removed**: real LiDAR and
LoRa radios, unplug the LiDAR, power-cycle the Pi, kill the ground station; the simulated LiDAR
(`python fake_lidar.py --mode ramp ...`, then `lidar.port` = `socket://127.0.0.1:5000`) gives repeatable
targets, dropouts and noise; (3) ArduPilot SITL (Copter) with the simulated LiDAR: verify the velocity
command is accepted in GUIDED, the stop/hold behaviour, and the failsafe exits; (4) controlled flight with a
safety pilot, a non-person target (a board on a stand), tether or large clear area; (5) only then anything
near people, and still with a safety pilot.

## 9. Known limitations

- Single-point LiDAR: no identity, no lateral tracking, one narrow forward beam. See section 1 and 5.
- Velocity commands in the body frame (`MAV_FRAME_BODY_OFFSET_NED`) and the stop/hold behaviour must be
  confirmed on your ArduPilot version in SITL before flight; this was **not** flown or simulated here.
- The Pixhawk 2.4.8 firmware build and parameters (GUIDED velocity timeout, failsafes, battery monitor) are
  not verified by this software; keep ArduPilot failsafes enabled. Without a battery monitor the battery
  checks are skipped (unknown is allowed).
- LoRa is slow and half-duplex: UNLOCK takes a second or more (airtime, 0.5 s TX gap, retries). The control
  loop does not wait for LoRa, but if the link is bad the operator may not be able to UNLOCK. Pilot RC
  takeover is the real emergency control and always overrides Follow.
- Without a ground-station keep-alive, idle link loss (in the menu) is still not detected by the Pi.
- Commands are signed, not encrypted, and legacy menu replies remain unauthenticated.

## 10. Recommended additional hardware

- To follow a person: a camera with a person detector on the Pi (or a companion computer) plus the existing
  LiDAR for range; or a scanning LiDAR / servo-swept LiDAR (`motor_servo.py` exists but is unused and not
  verified) to track bearing.
- For obstacle avoidance beyond one direction: additional rangefinders (left, right, rear, up) or a
  multi-zone / 360° proximity sensor, wired to the Pixhawk as a proximity source so ArduPilot's own
  avoidance can use it, and a downward rangefinder for altitude.
