"""...........................................................
-- Engineer: Andres Flores
-- Description: function initiates the drone's landing procedure 
-- by setting the mode to "LAND" and sending the appropriate 
-- MAVLink command, while monitoring the altitude / armed state
-- until the drone has landed. Returns False on timeout instead of
-- waiting forever.
................................................................"""
import logging
import time

from pymavlink import mavutil

from config import get_config
from mav_utils import heartbeat_from_target, request_position_stream
from set_mode import set_mode


#Function to land 
def land(master):
    if not set_mode(master, 'LAND'):
        # Still ask for a landing: not landing is the worse outcome.
        logging.warning("Failed to set LAND mode; sending NAV_LAND command anyway")
        print("Failed to set LAND mode.")
    print("Landing Start")

    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND,
        0, 0, 0, 0, 0, 0, 0, 0)

    request_position_stream(master)
    end_time = time.time() + get_config()["flight"]["land_timeout_s"]
    while time.time() < end_time:
        msg = master.recv_match(type=['GLOBAL_POSITION_INT', 'HEARTBEAT'], blocking=True, timeout=2)
        if msg is None:
            continue
        if msg.get_type() == 'GLOBAL_POSITION_INT':
            relative_altitude = msg.relative_alt / 1000.0  # Altitude in meters
            print(f"Current altitude: {relative_altitude}")
            if relative_altitude < 0.1:
                print("Drone has land ")
                return True
        elif heartbeat_from_target(master, msg):
            # ArduPilot disarms by itself after touchdown.
            if not (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                print("Drone has land (disarmed)")
                return True
    logging.error("Landing not confirmed within timeout")
    return False
