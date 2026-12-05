"""...........................................................
-- Engineer: Andres Flores
-- Description: function checks for a valid 3D GPS fix from the
-- vehicle's telemetry before allowing the arm sequence to proceed.
-- Returns False if no good fix is found within flight.prearm_timeout_s.
................................................................"""
import logging
import time

from config import get_config
from get_location import request_gps_stream
from LoRa_Commands import notify


# Function to check pre-arm status
def check_pre_arm(master):
    cfg = get_config()
    if not cfg["features"]["gps_check_on_arm"]:
        logging.warning("GPS check on arm is disabled in config")
        return True
    flight = cfg["flight"]
    print("Checking pre-arm status...")
    request_gps_stream(master)
    end_time = time.time() + flight["prearm_timeout_s"]
    last_notice = 0.0
    while time.time() < end_time:
        msg = master.recv_match(type='GPS_RAW_INT', blocking=True, timeout=2)
        if (msg is not None
                and msg.fix_type >= flight["gps_min_fix_type"]
                and msg.satellites_visible >= flight["gps_min_satellites"]):
            print("GPS lock acquired")
            print("Pre-arm check passed")
            return True
        if time.time() - last_notice >= 10:
            print("Waiting for GPS fix")
            notify("INFO:Waiting For GPS fix")
            last_notice = time.time()
    print("Pre-arm check FAILED: no GPS fix")
    return False
