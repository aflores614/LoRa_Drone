"""...........................................................
-- Engineer: Andres Flores
-- Description: establish a MAVLink connection to a drone via 
-- a specified serial port and baud rate using the pymavlink library.
-- Port, baud rate and heartbeat timeout come from config.json.
................................................................"""
import time

from pymavlink import mavutil

from config import get_config


# Connect to the vehicle on the specified serial port and baud rate
def connect_to_vehicle():
    cfg = get_config()["mavlink"]
    try:
        print(f"Connecting to vehicle on {cfg['port']} with baud rate {cfg['baud']}...")
        master = mavutil.mavlink_connection(cfg['port'], baud=cfg['baud'])
        print("Waiting for heartbeat...")
        end_time = time.time() + cfg['heartbeat_timeout_s']
        heartbeat = None
        while time.time() < end_time:
            msg = master.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
            # Ignore heartbeats from ground stations / non-autopilot components.
            if (msg is not None
                    and msg.type != mavutil.mavlink.MAV_TYPE_GCS
                    and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID):
                heartbeat = msg
                break
        if heartbeat is None:
            print("No autopilot heartbeat received")
            return None
        master.target_system = heartbeat.get_srcSystem()
        master.target_component = heartbeat.get_srcComponent()
        if (cfg['require_autopilot'] == 'ardupilot'
                and heartbeat.autopilot != mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA):
            print(f"Autopilot type {heartbeat.autopilot} is not ArduPilot; refusing to use this vehicle "
                  "(set mavlink.require_autopilot to 'any' to override)")
            return None
        print("Heartbeat received")
        return master
    except Exception as e:
        print(f"Failed to connect: {e}")
        return None
