# LoRa_Drone

Raspberry Pi drone controller (ArduPilot Copter over MAVLink) commanded from a ground station over RYLR998 LoRa.

Run on the Pi: `python3 main.py`

## Configuration (`config.json`)

Every port, baud rate, LoRa setting, limit, threshold, timeout and optional feature is in
[config.json](config.json). Any key you leave out uses the built-in default from [config.py](config.py);
a wrong value (wrong type, out of range) stops the program at startup, before anything is armed.
Use another file with the `DRONE_CONFIG` environment variable.

### Turning features on and off (`features`)

| Key | Default | Effect |
|---|---|---|
| `lidar_obstacle_detection` | **false** | `true` once a TF-Luna is mounted (port/baud in `lidar`). When false nothing opens the LiDAR port and flights run without obstacle checks. When true and the sensor is missing the drone refuses to start. |
| `obstacle_avoidance` | true | With the LiDAR on: stop/refuse GUIDED movements toward an obstacle ahead. |
| `follow_mode` | false | Allows the FOLLOW command (needs the LiDAR). See [FOLLOW_MODE.md](FOLLOW_MODE.md). |
| `link_loss_monitor` | true | LoRa link-loss check during flight movements; on loss the drone returns home (`link_monitor.action`: `rth_land` or `rth_only`). |
| `force_arm` | false | `true` bypasses the autopilot's pre-arm checks. Leave off. |
| `gps_check_on_arm` | true | Wait for a 3D fix and enough satellites before arming. |
| `fly_movement_menu`, `waypoint_menu`, `hover_menu`, `circle_menu`, `return_home_menu`, `range_test_menu` | true | `false` rejects that menu command (the menu still lists it as "(disabled)"). Land (7) is always available. |

Other useful sections: `flight` (altitude limits, max distance from home, timeouts, arrival tolerance),
`obstacle` (`safe_distance_m`, `on_detect`: `stop_and_hold` or `stop_and_back_off`),
`lidar.on_invalid` (`warn_only` or `hold` when the sensor gives no valid data; invalid data is never treated as "clear"),
`flight.on_gps_failure` (`land` or `notify`).

A single-beam LiDAR only sees straight ahead; it is obstacle detection, not collision avoidance.

## LiDAR obstacle protection and FOLLOW mode

Range-keeping FOLLOW, centralized LiDAR protection, signed ground-station commands (FOLLOW, LOCK, UNLOCK,
STATUS, LIDAR_ENABLE, LIDAR_DISABLE, SET_FOLLOW_DISTANCE, SAVE_CONFIG) and the GCS panel are described in
[FOLLOW_MODE.md](FOLLOW_MODE.md), including limitations, installation (`python3 make_key.py`) and the test plan.
A missing or corrupt `config.json` falls back to safe defaults instead of stopping the program.

## Tests (no hardware needed)

```
python tests/test_core.py
python tests/test_flight.py
python tests/test_follow.py
python tests/test_follow_loop.py
python tests/test_commands.py
python tests/test_safety.py
```

`python fake_lidar.py --mode ramp` simulates a LiDAR target for bench and simulator testing.

Bench-test with propellers removed before any flight.
