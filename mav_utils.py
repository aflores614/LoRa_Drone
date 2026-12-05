"""...........................................................
-- Description: small MAVLink helpers shared by the flight scripts
-- (heartbeat/armed state, relative altitude, position data stream).
................................................................"""
import threading
import time

from pymavlink import mavutil


def heartbeat_from_target(master, msg):
    """True if msg is a HEARTBEAT sent by the vehicle we are connected to."""
    return (msg is not None
            and msg.get_type() == 'HEARTBEAT'
            and msg.get_srcSystem() == master.target_system)


def is_armed(master, timeout_s=3):
    """Armed state from the next vehicle HEARTBEAT; None if none arrives in time."""
    end_time = time.time() + timeout_s
    while time.time() < end_time:
        msg = master.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
        if heartbeat_from_target(master, msg):
            return bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
    return None


def request_position_stream(master):
    master.mav.request_data_stream_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_POSITION,
        1,
        1)


def get_relative_alt(master, timeout_s=3):
    """Altitude above home in metres from GLOBAL_POSITION_INT; None if no data in time."""
    end_time = time.time() + timeout_s
    while time.time() < end_time:
        msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=1)
        if msg is not None:
            return msg.relative_alt / 1000.0
    return None


def get_heading_deg(master, timeout_s=0.2):
    """Vehicle heading in degrees (0 = north) from GLOBAL_POSITION_INT; None if unknown."""
    msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=timeout_s)
    if msg is None or msg.hdg == 65535:
        return None
    return msg.hdg / 100.0


STATE_STREAMS = ("SYS_STATUS", "GPS_RAW_INT", "GLOBAL_POSITION_INT", "EKF_STATUS_REPORT")


def request_state_streams(master, interval_s=1.0):
    """Ask the autopilot for the messages VehicleState needs (battery, GPS, position, EKF)."""
    for name in STATE_STREAMS:
        msg_id = getattr(mavutil.mavlink, "MAVLINK_MSG_ID_" + name, None)
        if msg_id is None:
            continue
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            msg_id, int(interval_s * 1e6), 0, 0, 0, 0, 0)


class VehicleState:
    """Latest autopilot status, filled by update() on the thread that owns the MAVLink connection.

    snapshot() may be called from any thread. Unknown values are None.
    """
    EKF_OK_FLAGS = 0x01 | 0x02 | 0x08  # attitude, horizontal velocity, absolute horizontal position

    def __init__(self):
        self._lock = threading.Lock()
        self._data = {"connected": False, "armed": None, "mode": None, "rel_alt": None, "heading": None,
                      "fix_type": None, "satellites": None, "battery_pct": None, "ekf_ok": None,
                      "updated": 0.0}
        self._mode_names = {}

    def set_connected(self, master):
        try:
            mapping = master.mode_mapping() or {}
        except Exception:
            mapping = {}
        self._mode_names = {v: k for k, v in mapping.items()}
        with self._lock:
            self._data["connected"] = True

    def update(self, master, max_messages=60):
        """Drain pending MAVLink messages without blocking."""
        for _ in range(max_messages):
            msg = master.recv_match(blocking=False)
            if msg is None:
                return
            self.ingest(msg, master.target_system)

    def ingest(self, msg, target_system):
        kind = msg.get_type()
        with self._lock:
            data = self._data
            if kind == 'HEARTBEAT' and msg.get_srcSystem() == target_system:
                data["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                data["mode"] = self._mode_names.get(msg.custom_mode, f"MODE_{msg.custom_mode}")
            elif kind == 'GLOBAL_POSITION_INT':
                data["rel_alt"] = msg.relative_alt / 1000.0
                data["heading"] = None if msg.hdg == 65535 else msg.hdg / 100.0
            elif kind == 'GPS_RAW_INT':
                data["fix_type"] = msg.fix_type
                data["satellites"] = msg.satellites_visible
            elif kind == 'SYS_STATUS':
                data["battery_pct"] = None if msg.battery_remaining < 0 else msg.battery_remaining
            elif kind == 'EKF_STATUS_REPORT':
                data["ekf_ok"] = (msg.flags & self.EKF_OK_FLAGS) == self.EKF_OK_FLAGS
            else:
                return
            data["updated"] = time.time()

    def snapshot(self):
        with self._lock:
            return dict(self._data)
