"""...........................................................
-- Description: central configuration for the drone software.
-- Values come from config.json (next to this file, or the path in
-- the DRONE_CONFIG environment variable) merged over DEFAULTS, so a
-- missing key keeps the built-in value.
--
-- get_config() (used at runtime) never fails: a missing or corrupt
-- file, or an invalid value, falls back to the safe default and is
-- listed by get_warnings() so the operator can be told.
-- load_config(strict=True) (the default) raises ConfigError instead.
--
-- A few settings may be changed from the ground station and saved:
-- see PERSISTENT_KEYS, apply_settings() and save_settings().
-- Importing this module never touches hardware.
................................................................"""
import copy
import json
import logging
import os
import threading

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.environ.get("DRONE_CONFIG", os.path.join(BASE_DIR, "config.json"))

DEFAULTS = {
    "lora": {
        "port": "/dev/ttyUSB1",
        "baud": 115200,
        "ground_address": 2,
        "set_parameters_on_start": True,
        "sf": 8,
        "bw": 7,
        "cr": 1,
        "preamble": 12,
        "read_timeout_s": 30,
        "tx_gap_s": 0.5,
    },
    "mavlink": {
        "port": "/dev/ttyAMA0",
        "baud": 57600,
        "heartbeat_timeout_s": 30,
        "require_autopilot": "ardupilot",
    },
    "features": {
        "lidar_obstacle_detection": False,
        "obstacle_avoidance": True,
        "follow_mode": False,
        "link_loss_monitor": True,
        "force_arm": False,
        "gps_check_on_arm": True,
        "fly_movement_menu": True,
        "waypoint_menu": True,
        "hover_menu": True,
        "circle_menu": True,
        "return_home_menu": True,
        "range_test_menu": True,
    },
    "lidar": {
        "port": "/dev/ttyUSB0",
        "baud": 115200,
        "set_sample_rate_on_start": True,
        "sample_rate_hz": 250,
        "update_rate_hz": 10,
        "filter_enabled": True,
        "median_window": 5,
        "min_valid_m": 0.2,
        "max_valid_m": 8.0,
        "min_signal_strength": 100,
        "stale_after_s": 1.0,
        "fail_after_s": 2.0,
        "on_invalid": "warn_only",
    },
    "obstacle": {
        "safe_distance_m": 3.0,
        "hysteresis_m": 0.5,
        "clear_samples": 3,
        "relevant_half_angle_deg": 45.0,
        "on_detect": "stop_and_hold",
        "back_off_speed_mps": 1.0,
    },
    "follow": {
        "lock_distance_m": 3.0,
        "min_safe_distance_m": 1.5,
        "acquire_samples": 10,
        "acquire_tolerance_m": 0.3,
        "acquire_timeout_s": 60.0,
        "max_speed_mps": 1.0,
        "max_retreat_mps": 0.5,
        "allow_retreat": False,
        "max_accel_mps2": 0.5,
        "gain": 0.5,
        "deadband_m": 0.3,
        "horizon_s": 1.0,
        "command_rate_hz": 5,
        "jump_m": 1.0,
        "max_target_speed_mps": 2.0,
        "lost_timeout_s": 2.0,
        "min_altitude_m": 2.0,
        "min_battery_percent": 30,
        "comm_hold_s": 6.0,
        "comm_exit_s": 20.0,
        "status_period_s": 2.0,
        "exit_mode": "guided_hold",
    },
    "security": {
        "key_file": "command_key.txt",
        "state_file": "command_state.json",
    },
    "flight": {
        "default_altitude_m": 8.0,
        "min_altitude_m": 1.0,
        "max_altitude_m": 120.0,
        "max_distance_from_home_m": 5000.0,
        "max_move_m": 1000.0,
        "assumed_speed_mps": 10.0,
        "speed_margin_s": 0.5,
        "check_interval_s": 0.1,
        "arrival_tolerance_m": 3.0,
        "waypoint_timeout_s": 120.0,
        "takeoff_timeout_s": 10.0,
        "altitude_tolerance_m": 0.3,
        "altitude_change_timeout_s": 10.0,
        "land_timeout_s": 120.0,
        "mode_timeout_s": 5.0,
        "arm_timeout_s": 10.0,
        "prearm_timeout_s": 60.0,
        "gps_timeout_s": 10.0,
        "gps_min_fix_type": 3,
        "gps_min_satellites": 6,
        "on_gps_failure": "land",
    },
    "link_monitor": {
        "period_s": 0.5,
        "rx_timeout_s": 1.0,
        "loss_count_to_rth": 2,
        "action": "rth_land",
    },
    "circle": {"waypoints": 8},
    "range_test": {
        "waypoints": 5,
        "max_distance_m": 5000.0,
        "max_missed_replies": 1,
    },
    "logging": {
        "dir": "/home/pi/Drone_Test_Logs",
        "level": "INFO",
    },
}

# Settings the ground station may change at runtime and save (see apply_settings/save_settings).
PERSISTENT_KEYS = (
    ("features", "lidar_obstacle_detection"),
    ("features", "obstacle_avoidance"),
    ("features", "follow_mode"),
    ("follow", "lock_distance_m"),
)

ENUMS = {
    ("mavlink", "require_autopilot"): ("ardupilot", "any"),
    ("lidar", "on_invalid"): ("warn_only", "hold"),
    ("obstacle", "on_detect"): ("stop_and_hold", "stop_and_back_off"),
    ("follow", "exit_mode"): ("guided_hold", "loiter", "rtl"),
    ("flight", "on_gps_failure"): ("land", "notify"),
    ("link_monitor", "action"): ("rth_land", "rth_only"),
    ("logging", "level"): ("DEBUG", "INFO", "WARNING", "ERROR"),
}

# (min, max) inclusive; None = unbounded on that side.
RANGES = {
    ("lora", "baud"): (1200, 921600),
    ("lora", "ground_address"): (0, 65535),
    ("lora", "sf"): (5, 11),
    ("lora", "bw"): (0, 9),
    ("lora", "cr"): (1, 4),
    ("lora", "preamble"): (4, 25),
    ("lora", "read_timeout_s"): (1, None),
    ("lora", "tx_gap_s"): (0, 10),
    ("mavlink", "baud"): (1200, 921600),
    ("mavlink", "heartbeat_timeout_s"): (1, None),
    ("lidar", "baud"): (1200, 921600),
    ("lidar", "sample_rate_hz"): (1, 250),
    ("lidar", "update_rate_hz"): (1, 100),
    ("lidar", "median_window"): (1, 50),
    ("lidar", "min_valid_m"): (0, None),
    ("lidar", "max_valid_m"): (0.5, 100),
    ("lidar", "min_signal_strength"): (0, 65534),
    ("lidar", "stale_after_s"): (0.05, 60),
    ("lidar", "fail_after_s"): (0.1, 600),
    ("obstacle", "safe_distance_m"): (0.1, 100),
    ("obstacle", "hysteresis_m"): (0, 20),
    ("obstacle", "clear_samples"): (1, 100),
    ("obstacle", "relevant_half_angle_deg"): (1, 180),
    ("obstacle", "back_off_speed_mps"): (0.1, 5),
    ("follow", "lock_distance_m"): (0.5, 20),
    ("follow", "min_safe_distance_m"): (0.3, 20),
    ("follow", "acquire_samples"): (2, 100),
    ("follow", "acquire_tolerance_m"): (0.05, 5),
    ("follow", "acquire_timeout_s"): (5, 600),
    ("follow", "max_speed_mps"): (0.1, 3),
    ("follow", "max_retreat_mps"): (0.1, 1),
    ("follow", "max_accel_mps2"): (0.1, 3),
    ("follow", "gain"): (0.05, 2),
    ("follow", "deadband_m"): (0, 2),
    ("follow", "horizon_s"): (0.2, 5),
    ("follow", "command_rate_hz"): (2, 20),
    ("follow", "jump_m"): (0.2, 5),
    ("follow", "max_target_speed_mps"): (0.1, 5),
    ("follow", "lost_timeout_s"): (0.5, 30),
    ("follow", "min_altitude_m"): (1, 120),
    ("follow", "min_battery_percent"): (0, 100),
    ("follow", "comm_hold_s"): (1, 120),
    ("follow", "comm_exit_s"): (2, 600),
    ("follow", "status_period_s"): (0.5, 60),
    ("flight", "default_altitude_m"): (0.5, None),
    ("flight", "min_altitude_m"): (0.5, None),
    ("flight", "max_altitude_m"): (1, 500),
    ("flight", "max_distance_from_home_m"): (1, None),
    ("flight", "max_move_m"): (1, None),
    ("flight", "assumed_speed_mps"): (0.1, 30),
    ("flight", "speed_margin_s"): (0, None),
    ("flight", "check_interval_s"): (0.01, 5),
    ("flight", "arrival_tolerance_m"): (0.5, None),
    ("flight", "waypoint_timeout_s"): (5, None),
    ("flight", "takeoff_timeout_s"): (1, None),
    ("flight", "altitude_tolerance_m"): (0.05, None),
    ("flight", "altitude_change_timeout_s"): (1, None),
    ("flight", "land_timeout_s"): (5, None),
    ("flight", "mode_timeout_s"): (1, None),
    ("flight", "arm_timeout_s"): (1, None),
    ("flight", "prearm_timeout_s"): (1, None),
    ("flight", "gps_timeout_s"): (1, None),
    ("flight", "gps_min_fix_type"): (2, 6),
    ("flight", "gps_min_satellites"): (0, 30),
    ("link_monitor", "period_s"): (0.05, 60),
    ("link_monitor", "rx_timeout_s"): (0.1, 60),
    ("link_monitor", "loss_count_to_rth"): (1, 100),
    ("circle", "waypoints"): (3, 36),
    ("range_test", "waypoints"): (1, 50),
    ("range_test", "max_distance_m"): (1, None),
    ("range_test", "max_missed_replies"): (1, 20),
}


class ConfigError(Exception):
    pass


_lock = threading.RLock()
_config = None
_warnings = []


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _merge(base, override, strict, path=""):
    for key, value in override.items():
        where = f"{path}{key}"
        if key.startswith("_"):
            continue
        if key not in base:
            logging.warning("Config: unknown key '%s' ignored", where)
            continue
        if isinstance(base[key], dict):
            if not isinstance(value, dict):
                if strict:
                    raise ConfigError(f"'{where}' must be an object")
                _warn(f"'{where}' must be an object; defaults used")
                continue
            _merge(base[key], value, strict, where + ".")
        else:
            base[key] = value


def _warn(message):
    logging.warning("Config: %s", message)
    _warnings.append(message)


def _key_problems(cfg):
    """[((section, key), message)] for every value that is not acceptable."""
    problems = []
    for section, values in DEFAULTS.items():
        for key, default in values.items():
            value = cfg[section][key]
            where = f"{section}.{key}"
            found = None
            if isinstance(default, bool):
                if not isinstance(value, bool):
                    found = f"'{where}' must be true or false"
            elif isinstance(default, str):
                if not isinstance(value, str):
                    found = f"'{where}' must be a string"
            elif _is_number(default):
                if not _is_number(value) or value != value or value in (float("inf"), float("-inf")):
                    found = f"'{where}' must be a finite number"
                elif isinstance(default, int) and not isinstance(default, bool) and value != int(value):
                    found = f"'{where}' must be a whole number"
            if found is None:
                allowed = ENUMS.get((section, key))
                if allowed and value not in allowed:
                    found = f"'{where}' must be one of {list(allowed)}"
            if found is None:
                bounds = RANGES.get((section, key))
                if bounds:
                    low, high = bounds
                    if (low is not None and value < low) or (high is not None and value > high):
                        found = f"'{where}' = {value} is outside {low}..{high}"
            if found:
                problems.append(((section, key), found))
    return problems


def _cross_problems(cfg):
    """Messages for combinations of values that are inconsistent."""
    out = []
    flight, lidar, follow = cfg["flight"], cfg["lidar"], cfg["follow"]
    if flight["min_altitude_m"] > flight["max_altitude_m"]:
        out.append("flight.min_altitude_m must not exceed flight.max_altitude_m")
    if not flight["min_altitude_m"] <= flight["default_altitude_m"] <= flight["max_altitude_m"]:
        out.append("flight.default_altitude_m must be within the min/max altitude")
    if lidar["min_valid_m"] >= lidar["max_valid_m"]:
        out.append("lidar.min_valid_m must be below lidar.max_valid_m")
    if cfg["obstacle"]["safe_distance_m"] > lidar["max_valid_m"]:
        out.append("obstacle.safe_distance_m must not exceed lidar.max_valid_m")
    if follow["min_safe_distance_m"] >= follow["lock_distance_m"]:
        out.append("follow.min_safe_distance_m must be below follow.lock_distance_m")
    if follow["lock_distance_m"] > lidar["max_valid_m"] - 1.0:
        out.append("follow.lock_distance_m must be at least 1 m below lidar.max_valid_m")
    if follow["comm_hold_s"] >= follow["comm_exit_s"]:
        out.append("follow.comm_hold_s must be below follow.comm_exit_s")
    if follow["min_altitude_m"] > flight["max_altitude_m"]:
        out.append("follow.min_altitude_m must not exceed flight.max_altitude_m")
    return out


def _validate(cfg):
    problems = [msg for _, msg in _key_problems(cfg)] + _cross_problems(cfg)
    if problems:
        raise ConfigError(problems[0])


def _sanitize(cfg):
    """Revert bad values to their defaults (listing each in the warnings); returns a valid config."""
    for (section, key), message in _key_problems(cfg):
        _warn(message + "; default used")
        cfg[section][key] = copy.deepcopy(DEFAULTS[section][key])
    cross = _cross_problems(cfg)
    if cross:
        for message in cross:
            _warn(message)
        _warn("inconsistent settings; all defaults used")
        return copy.deepcopy(DEFAULTS)
    return cfg


def load_config(path=None, strict=True):
    """Return the validated configuration.

    strict=True raises ConfigError on any problem. strict=False never raises: a missing,
    unreadable or corrupt file, or bad values, fall back to defaults (see get_warnings()).
    """
    path = path or CONFIG_PATH
    cfg = copy.deepcopy(DEFAULTS)
    if os.path.exists(path):
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
            if not isinstance(data, dict):
                raise ValueError("top level must be a JSON object")
        except (OSError, ValueError) as exc:
            if strict:
                raise ConfigError(f"Cannot read {path}: {exc}")
            _warn(f"cannot read {path} ({exc}); defaults used")
            return cfg
        _merge(cfg, data, strict)
    else:
        logging.warning("Config file %s not found; using built-in defaults", path)
        if not strict:
            _warnings.append(f"{path} not found; defaults used")
    if strict:
        _validate(cfg)
        return cfg
    return _sanitize(cfg)


def get_config():
    """Shared, lazily loaded configuration (never raises)."""
    global _config
    with _lock:
        if _config is None:
            _config = load_config(strict=False)
        return _config


def get_warnings():
    return list(_warnings)


def set_config(cfg):
    """Replace the shared configuration (used by tests)."""
    global _config
    with _lock:
        _config = cfg


def apply_settings(updates):
    """Change PERSISTENT_KEYS settings in memory. updates = {(section, key): value}.

    The new combination is validated first; raises ConfigError and changes nothing if invalid.
    """
    with _lock:
        candidate = copy.deepcopy(get_config())
        for (section, key), value in updates.items():
            if (section, key) not in PERSISTENT_KEYS:
                raise ConfigError(f"{section}.{key} cannot be changed at runtime")
            candidate[section][key] = value
        _validate(candidate)
        set_config(candidate)
        return candidate


def save_settings(path=None):
    """Write the current PERSISTENT_KEYS values into the config file.

    Only those keys are touched; every other setting and comment key in the file is kept.
    A corrupt file is moved aside (.corrupt) first. The write is atomic and the previous
    file is kept as .bak.
    """
    path = path or CONFIG_PATH
    with _lock:
        current = get_config()
        data = {}
        if os.path.exists(path):
            try:
                with open(path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                if not isinstance(data, dict):
                    raise ValueError("not an object")
            except (OSError, ValueError):
                os.replace(path, path + ".corrupt")
                data = {}
        for section, key in PERSISTENT_KEYS:
            if not isinstance(data.get(section), dict):
                data[section] = {}
            data[section][key] = current[section][key]
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2)
            f.write("\n")
            f.flush()
            os.fsync(f.fileno())
        if os.path.exists(path):
            try:
                with open(path, "rb") as src, open(path + ".bak", "wb") as dst:
                    dst.write(src.read())
            except OSError:
                pass
        os.replace(tmp, path)


def resolve_path(name):
    """Relative file names in the config (key file, state file) live next to config.py."""
    return name if os.path.isabs(name) else os.path.join(BASE_DIR, name)
