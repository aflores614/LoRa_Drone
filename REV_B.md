# LoRa Drone: REV B

Date: 2026-12-05
Baseline: REV A = the original project as received. Record: `REV_A.md`; original source: `Lora Drone\REV_A_original_source`.
Scope: Raspberry Pi drone software (`LoRa_Drone-main`) and the Windows ground station (`LoRa_Ground_Station`).
Target aircraft: Pixhawk 2.4.8 running ArduPilot Copter, RYLR998 LoRa radios, optional TF-Luna LiDAR.

## 1. Summary of REV B

1. **Central configuration.** One `config.json` replaces hardcoded values, with validation and safe fallbacks.
2. **Safety fixes** for crashes, hangs, unsafe arming, a broken link-loss return home and a LiDAR that reported failures as "clear".
3. **Central LiDAR safety monitor** (obstacle detection, health, stale-data handling). The LiDAR is **off by default** because none is mounted.
4. **New FOLLOW mode** (range-keeping) with LOCK, UNLOCK, STATUS and safety overrides.
5. **Signed ground-station commands** with acknowledgments, duplicate and replay protection.
6. **Ground-station LiDAR and Follow panel.**
7. **Offline test suite (116 tests)** and documentation.

## 2. Changes from REV A

| Area | REV A | REV B |
|---|---|---|
| Settings | Hardcoded in each file. | `config.json` + `config.py`; REV A values are the defaults. |
| Bad or missing config | Not applicable. | Safe defaults, per-value fallback, warning sent to the ground station. |
| LiDAR | Always started; program exited if missing. | Off by default; started only when `features.lidar_obstacle_detection` is true. If enabled but missing, the drone refuses to start. |
| LiDAR data | Readings under 0.25 m and read failures became 8 m ("clear"); no staleness check; wrong sample-rate command. | Checksum and signal checks, median filter, stale detection, hysteresis; failure is ERROR/UNKNOWN, never clear. |
| Obstacle response | Stop; "back away" never moved the drone. | Approaching GUIDED moves are refused or stopped, moves away are allowed; optional back-off with a correct velocity mask. |
| Arming | Force-arm code skipped pre-arm checks; GPS check always passed (and could crash). | Force-arm off by default; real GPS/satellite check; arm confirmed by the autopilot. |
| Link-loss return home | Worked once (flag never reset); monitor and menu read the same port at once. | Restartable monitor, one reader at a time; flight loops return LINK_LOST and the main thread flies home. |
| Mode, takeoff, land | `set_mode` and `land` could wait forever; failures ignored. | Timeouts, confirmed results, disarm only after a confirmed landing. |
| `get_location` | Crashed on its first timeout; "emergency landing" never landed. | Raises an error; the caller decides (`flight.on_gps_failure`). |
| Waypoints and circle | Arrival tolerance about 1 m (usually timed out); circle angles in degrees; direction inverted. | 3 m haversine tolerance; correct angles; 1 = clockwise. |
| Altitude change | Compared the wrong values and returned at once. | Compares against the real target with a timeout. |
| Serial ports | Opened at import by several modules; `ttyUSB0` used for LiDAR and LoRa. | Opened only in `main()`; one port map in the config. |
| Operator input | No range checks; `nan`/`inf` accepted. | Range limits from the config; non-finite numbers rejected. |
| LoRa parser | Broke on commas, crashed on bad bytes. | Length-aware parser, never crashes; late `ACK`/`TEST:` ignored as operator input. |
| Ground-station commands | Unauthenticated text. | New commands are signed, numbered and acknowledged (see section 4). |
| Ground station | Menu buttons and log. | Adds LiDAR and Follow panel; fixed cut-off of packets containing commas. |
| Tests | None. | 116 offline tests, simulated LiDAR (`fake_lidar.py`). |

## 3. FOLLOW mode (new)

- Range-keeping only: forward or back along the LiDAR axis, default distance 3.0 m. It **cannot identify a person** or follow sideways motion.
- States: `IDLE → ACQUIRING → LOCKED → HOLD`. LOCK needs a stable target; UNLOCK is the only normal exit.
- Target loss or a LiDAR fault stops the drone and holds; resuming needs a stable target and a new LOCK.
- Overrides that end Follow: disarm, flight mode no longer GUIDED (pilot or autopilot), low battery, ground station silent for more than `follow.comm_exit_s`. The Pi never disables Pixhawk failsafes or fights the pilot.
- Speed, acceleration and distance limits are in the `follow` section of `config.json`.
- Details: `FOLLOW_MODE.md`.

## 4. Communication protocol

- Existing tags (`INPUT:`, `MENU:`, `INFO:`, `ACK:`, `ERROR:`, `TEST:`) are unchanged. `WARN:` is added for display messages.
- New: `CMD:<seq>:<NAME>[:<arg>]:<mac>`, `RSP:<seq>:<NAME>:<result>:<code>:<mac>`, `STAT:<fields>:<mac>`.
- Commands: `FOLLOW`, `LOCK`, `UNLOCK`, `STATUS`, `LIDAR_ENABLE`, `LIDAR_DISABLE`, `SET_FOLLOW_DISTANCE`, `SAVE_CONFIG`, plus `FOLLOW_ENABLE` and `FOLLOW_DISABLE`.
- Signed with a shared key (HMAC-SHA256). Forged or malformed packets are dropped silently; old or replayed numbers are rejected; repeats are answered without running twice.
- Not encrypted. The legacy menu replies (`y`, `1` to `8`) are still unauthenticated.

## 5. Files

New (drone): `config.py` (rewritten), `lidar_monitor.py`, `follow_mode.py`, `flight_manager.py`, `command_handler.py`, `command_protocol.py`, `make_key.py`, `fake_lidar.py`, `flight_state.py`, `mav_utils.py`, `FOLLOW_MODE.md`, `REV_B.md`, `requirements.txt`, `system_diagram.html`, `tests/`.

Changed (drone): `config.json`, `main.py`, `LoRa_Commands.py`, `lidar_distance.py`, `set_movment.py`, `get_location.py`, `Signal_Test.py`, `Range_Test.py`, `arm_drone.py`, `check_pre_arm.py`, `set_mode.py`, `takeoff.py`, `land.py`, `connect_to_vehicle.py`, `drone_menu.py`, `abort_mission.py`, `log_file.py`, `if_number.py`, `motor_servo.py`, `reading_pararmeters.py`, `README.md`.

Ground station: `main.py` (changed), `lidar_controls.py` (new), `command_protocol.py` (new, identical copy), `README.md` (updated).

Unchanged: LoRa addresses, baud rates and radio settings, MAVLink ports, menu commands 1 to 8, `disarm_drone.py`, `return_home.py`, `travel_distance.py`, `distance_sensor.py`, `Test_port.py`, `find_serial_port.py`, `read_log.py`.

## 6. Settings that differ from REV A behaviour

| Setting | REV B default | Note |
|---|---|---|
| `features.lidar_obstacle_detection` | false | No LiDAR is mounted. |
| `features.force_arm` | false | REV A always force-armed. |
| `features.follow_mode` | false | Follow must be enabled explicitly. |
| `flight.arrival_tolerance_m` | 3.0 | REV A used about 1 m. |
| `flight.max_altitude_m`, `max_distance_from_home_m` | 120, 5000 | New limits; deliberately loose. |
| `follow.allow_retreat` | false | The rear is not covered by the sensor. |

## 7. Installation

1. `pip install -r requirements.txt`
2. On the Pi: `python3 make_key.py`; copy `command_key.txt` to the ground-station folder by USB stick.
3. Mount the LiDAR pointing straight ahead, set `lidar.port`, and set `features.lidar_obstacle_detection` (and `follow_mode`) to true, or use the ground-station panel while disarmed.
4. Rebuild the ground-station exe; the packaged one predates REV B.

## 8. Verification status

- Offline tests (no hardware): 116 pass. They cover config, parsing, flight logic with a fake autopilot, the Follow state machine and loop, command security, monitor and ground-station client.
- **Not done:** bench test, ArduPilot simulator, and flight. Velocity commands in the body frame and the stop/hold behaviour must be confirmed on your ArduPilot version before flying. See the test stages in `FOLLOW_MODE.md`.

## 9. Known limitations and open items

- Single-point LiDAR: one narrow forward beam, no identity, no sideways tracking. Not collision avoidance.
- In pilot or autopilot modes (Stabilize, Loiter, Auto, RTL and others) the Pi only warns; the Pixhawk's own avoidance is not configured by this software.
- Idle link loss in the menu is not detected by the Pi.
- Commands are signed, not encrypted; legacy menu replies are unauthenticated.
- LoRa latency means UNLOCK can take a second or more. The pilot's RC takeover is the real emergency control.
- Not yet done: ArduPilot parameter audit and failsafe verification, a camera or scanning sensor for real person-following, authentication of the legacy menu.
