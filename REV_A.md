# LoRa Drone: REV A (record of the original design)

Status: **superseded by REV B** (see `REV_B.md`). This is a historical record of the project exactly as it was
received on 2026-12-05, before any changes. Nothing here describes the current software.

## 1. Where the original code is

`Lora Drone\REV_A_original_source\`
- `drone\` : all 26 Raspberry Pi files plus `drone_LoRa_log.log`
- `ground_station\` : `main.py` (original) and `requirements.txt`

**Provenance, please read.** 7 drone files and the ground-station `main.py` are untouched byte-for-byte copies.
The other 19 drone files had to be **reconstructed** from the original code as it was read at the start of the
audit, because an automatic backup made during REV B work overwrote the saved originals. Each reconstructed
file was checked against the original file size in bytes and all 26 match exactly, and all compile.
Reconstructed files use Windows line endings; the content is the same. The ground-station `README.md` is the
current one (the original is the same minus the "LiDAR and Follow panel" section). If you need proof of the
exact original, OneDrive **version history** on the `LoRa_Drone-main` files is the authoritative source.
`Lora Drone\_backup_original` is a mix of original and intermediate files and should not be used as REV A.

## 2. System as received

- Raspberry Pi 4 (Python 3.11 per the `.pyc` files), Pixhawk 2.4.8 (ArduPilot Copter), RYLR998 LoRa modules,
  optional TF-Luna LiDAR, Windows ground station (Tkinter).
- Links: ground PC to LoRa radio over USB-serial; radio to radio over LoRa (text AT commands); drone radio to
  Pi over `/dev/ttyUSB1`; Pi to Pixhawk over `/dev/ttyAMA0` at 57600 (MAVLink); LiDAR on `/dev/ttyUSB0`.
- The drone is a **prompt/response program**: it sends `INPUT:` questions and waits (up to 30 s) for the
  operator's text reply.

## 3. File inventory

| File | Purpose | Status |
|---|---|---|
| `main.py` | Runs everything at import: opens LoRa port, starts the LiDAR thread, handshake, arm, takeoff, menu 1 to 8 | Active |
| `LoRa_Commands.py` | `send_command`, `read_command`, `get_address`, `get_network`, `set_parameter` | Active |
| `connect_to_vehicle.py` | MAVLink connect, `/dev/ttyAMA0` @ 57600 | Active |
| `arm_drone.py` | Arm with parameter 21196 (force-arm), `is_armed` | Active (`is_armed` unused) |
| `disarm_drone.py` | Disarm command | Active |
| `check_pre_arm.py` | "GPS lock" check | Active |
| `takeoff.py`, `land.py`, `set_mode.py` | GUIDED takeoff, LAND, mode change | Active |
| `set_movment.py` | STOP_FLY, back-away, `fly_movment`, `fly_to_waypoint`, `increse_alt`, `fly_circle`; opens its own LoRa port | Active |
| `get_location.py` | GPS read and waypoint maths; opens its own port (`/dev/ttyUSB0`) | Active |
| `lidar_distance.py` | TF-Luna reader thread; opens `/dev/ttyUSB0` at import, exits if missing | Active |
| `Signal_Test.py` | Link-loss monitor thread (return home and land) | Active |
| `Range_Test.py` | LoRa range test flight | Active |
| `drone_menu.py`, `if_number.py`, `log_file.py` | Menu text, number checks, log file | Active |
| `return_home.py`, `abort_mission.py`, `travel_distance.py` | RTL command, abort, haversine | Unused |
| `distance_sensor.py`, `motor_servo.py` | HC-SR04 ultrasonic x4, LiDAR sweep servo | Unused |
| `reading_pararmeters.py`, `Test_port.py`, `find_serial_port.py`, `read_log.py` | Utilities | Utility |
| `README.md` | One line: `# LoRa_Drone` | |
| `__pycache__` | Also held `lora.py` and `fly_forward.py`, whose source was missing | |
| Ground station `main.py` | Tkinter GUI: COM port, menu buttons 1 to 8, y/n, cancel, log; auto-replies `ACK` to `TEST:` | Active |

## 4. Operation flow

1. Start logging, open LoRa port, start LiDAR thread, read address and network ID, set LoRa parameters (8, 7, 1, 12).
2. Ask `INPUT:Connection y/n` until the operator answers.
3. Connect to the Pixhawk; ask `INPUT:Arm Drone y/n`.
4. `check_pre_arm`, read home position, start link monitor, force-arm, GUIDED takeoff to 8 m, stop monitor.
5. Menu: 1 fly X/Y, 2 waypoint, 3 hover (altitude), 4 circle, 5 return home, 6 return home and land, 7 land, 8 LoRa range test.
6. Link monitor (only started for takeoff, fly X/Y and circle): sends `TEST: ` and waits 1 s; two misses make the thread fly home and land.

## 5. Protocol

- Wire: `AT+SEND=<address>,<length>,<payload>\r\n`; receive `+RCV=<sender>,<length>,<payload>,<rssi>,<snr>`.
- Payload tags: `INPUT:`, `MENU:`, `INFO:`, `ACK:`, `ERROR:`, `TEST:`. Addresses: ground 2, drone 1. 115200 baud.
- No authentication, sequence numbers, retries or acknowledgments beyond the text replies.

## 6. Hardcoded values (all in code, no configuration file)

| Value | Setting |
|---|---|
| LoRa port, baud | `/dev/ttyUSB1`, 115200 (some files use `/dev/ttyUSB0`) |
| Ground address | 2 |
| LoRa parameters | `AT+PARAMETER=8,7,1,12`; send pause 0.5 s; read timeout 30 s |
| MAVLink | `/dev/ttyAMA0`, 57600; target from the first heartbeat |
| Arm | parameter 21196 (force-arm), wait 5 s |
| Default altitude | 8 m (2 m and 5 m in test code) |
| Takeoff / altitude-change timeout | 10 s |
| Obstacle distance, assumed speed, margin | 3 m, 10 m/s, 0.5 s |
| Waypoint tolerance, timeout | 0.00001 degrees (about 1.1 m), 120 s |
| Link monitor | 1 s wait, 2 misses, 0.5 s period |
| LiDAR | `/dev/ttyUSB0`, 115200, 250 Hz, 100-sample average, readings under 0.25 m become 8 m |
| Circle / range test points | 8 / 5 |
| Logs | `/home/pi/Drone_Test_Logs`, `/home/pi/random_logs`; `Test_port.py` uses `COM11` |
| Ultrasonic pins | trigger/echo N 13/26, E 23/24, W 17/27, S 5/6; servo pin 26 |

## 6a. Safety mechanisms present

- Pixhawk's own failsafes (not touched by the Pi code).
- Link monitor with return home and land (limited, see below).
- LiDAR stop and "back away" when closer than 3 m.
- GPS check that lands if lat, lon or altitude read as zero.

## 7. Known problems at REV A (from the audit)

- **Arming:** force-arm skipped pre-arm checks; `check_pre_arm` always passed and had no `import time`.
- **Link loss:** the monitor's stop flag was never reset, so it worked only once; it ran only for some commands;
  the monitor and the menu read the same port; it flew home from its own thread.
- **LiDAR:** failures and readings under 0.25 m became 8 m (clear); no stale check, checksum or signal check;
  wrong sample-rate frame; unplugging the sensor exited the program; the thread never stopped, so exit hung.
- **Obstacle response:** "back away" used a position mask that ignored the velocity, so it never moved.
- **Crashes and hangs:** `get_location` crashed on its first timeout and its emergency landing never landed;
  `set_mode` and `land` could wait forever; `abort_mission` was broken; `cancel` at the altitude prompt left
  the menu and disarmed in flight.
- **Navigation:** waypoint tolerance too tight (usually timed out); circle angles in degrees and direction
  inverted; altitude change returned at once; "return home and land" landed wherever the drone stopped.
- **Serial ports:** several modules opened ports at import; `/dev/ttyUSB0` used for both LiDAR and LoRa.
- **Input and parsing:** no range limits, `nan`/`inf` accepted; `+RCV` parser broke on commas and bad bytes.
- **Security:** any radio on the same network ID could send commands; no authentication or replay protection.
- **Ground station:** auto-`ACK` replies could be read as operator answers; no abort button; packets with
  commas were cut off; no confirmation dialogs.
- **Not present:** configuration file, tests, documentation, telemetry beyond text messages, battery
  monitoring, idle link-loss detection.

## 8. Original log

`drone_LoRa_log.log` shows the handshake prompt "Connect to Drone?" repeating about every 11 s (7 times on
2024-10-01) with no "Yes", so the ground station answer was not reaching the drone in that session.
