"""...........................................................
-- Engineer: Andres Flores
-- Description: functions to arm a drone and check its armed 
-- status using the MAVLink protocol via the pymavlink library.
-- arm_drone() returns True only after the autopilot reports armed.
-- Force-arm (skipping the autopilot's pre-arm checks) is used only
-- if features.force_arm is true in config.json.
................................................................"""
import logging
import time

from pymavlink import mavutil

from config import get_config
from mav_utils import heartbeat_from_target, is_armed

FORCE_ARM_MAGIC = 21196  # ArduPilot: param2 value that bypasses pre-arm checks


def arm_drone(master):
    cfg = get_config()
    force = cfg["features"]["force_arm"]
    if force:
        logging.warning("FORCE ARM enabled in config: pre-arm checks are bypassed")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1,                                   # param1 (1 to arm, 0 to disarm)
        FORCE_ARM_MAGIC if force else 0, 0, 0, 0, 0, 0
    )
    end_time = time.time() + cfg["flight"]["arm_timeout_s"]
    while time.time() < end_time:
        msg = master.recv_match(type=['COMMAND_ACK', 'HEARTBEAT'], blocking=True, timeout=1)
        if msg is None:
            continue
        if msg.get_type() == 'COMMAND_ACK':
            if (msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM
                    and msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED):
                logging.error("Arm rejected by autopilot (result %s)", msg.result)
                return False
        elif heartbeat_from_target(master, msg):
            if msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                return True
    logging.error("Arm not confirmed within timeout")
    return False


if __name__ == "__main__":
    from connect_to_vehicle import connect_to_vehicle
    master = connect_to_vehicle()
    if master and arm_drone(master):
        print("Armed:", is_armed(master))
