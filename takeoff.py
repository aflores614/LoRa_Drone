"""...........................................................
-- Engineer: Andres Flores
-- Description:  function to command a drone to ascend to a 
-- specified altitude using the MAVLink protocol. It sets the 
-- flight mode to GUIDED, sends a takeoff command
-- (MAV_CMD_NAV_TAKEOFF), and monitors altitude through 
-- GLOBAL_POSITION_INT messages until the target is reached 
-- or a timeout occurs. Returns True only if the altitude was reached.
................................................................"""
import logging
import time

from pymavlink import mavutil

from config import get_config
from mav_utils import get_relative_alt, request_position_stream
from set_mode import set_mode


def takeoff(master, altitude):
    if not set_mode(master, 'GUIDED'):
        print("Failed to set GUIDED mode. Check GPS signal, pre-arm checks, and parameters.")
        return False

    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0, 0, 0, 0, 0, 0,
        altitude)

    request_position_stream(master)
    end_time = time.time() + get_config()["flight"]["takeoff_timeout_s"]
    while time.time() < end_time:
        relative_altitude = get_relative_alt(master, timeout_s=2)
        if relative_altitude is not None and relative_altitude >= altitude - 0.1:  # Allow a small margin
            return True
        time.sleep(0.5)
    logging.warning("Takeoff altitude %.1f m not reached within timeout", altitude)
    return False
