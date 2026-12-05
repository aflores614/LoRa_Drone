"""...........................................................
-- Engineer: Andres Flores
-- Description: function changes the drone's mode to the 
-- specified mode and confirms the change by waiting for 
-- an acknowledgment from the system (or the mode shown in the
-- vehicle heartbeat). Returns False instead of waiting forever.
................................................................"""
import time

from pymavlink import mavutil

from config import get_config
from mav_utils import heartbeat_from_target


def set_mode(master, mode):
    mapping = master.mode_mapping()
    if mapping is None or mode not in mapping:
        return False

    mode_id = mapping[mode]
    timeout_s = get_config()["flight"]["mode_timeout_s"]
    for _ in range(3):
        master.set_mode(mode_id)
        end_time = time.time() + timeout_s
        while time.time() < end_time:
            msg = master.recv_match(type=['COMMAND_ACK', 'HEARTBEAT'], blocking=True, timeout=1)
            if msg is None:
                continue
            if msg.get_type() == 'COMMAND_ACK':
                if msg.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                    if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                        return True
                    return False
            elif heartbeat_from_target(master, msg) and msg.custom_mode == mode_id:
                return True
    return False
