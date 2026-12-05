"""...........................................................
-- Engineer: Andres Flores
-- Description: sends a menu of flight path options to a drone 
-- via LoRa communication, allowing the operator to choose.
-- Items whose feature is switched off in config.json are still
-- listed (same message tags as before) but marked "(disabled)".
................................................................"""
import serial

from config import get_config
from LoRa_Commands import send_command, read_command

# (message tag, text, feature flag that enables it or None)
MENU_ITEMS = [
    ("INFO", "1 = FLY Movement", "fly_movement_menu"),
    ("MENU", "2 = WAYPOINT", "waypoint_menu"),
    ("MENU", "3 = HOVER", "hover_menu"),
    ("MENU", "4 = Circle", "circle_menu"),
    ("MENU", "5 = Return Home", "return_home_menu"),
    ("MENU", "6 = RETURN HOME AND LAND", "return_home_menu"),
    ("MENU", "7 = LAND", None),
    ("INPUT", "8 = LoRa Com Test ", "range_test_menu"),
]


def send_drone_flypath_menu(ser, GC_Address, idle=None, interrupt=None):
    features = get_config()["features"]
    for tag, text, flag in MENU_ITEMS:
        if flag is not None and not features[flag]:
            text = text.rstrip() + " (disabled)"
        send_command(ser, GC_Address, f"{tag}:{text}")
    drone_command = read_command(ser, idle=idle, interrupt=interrupt)
    return drone_command


if __name__ == "__main__":
    lora = get_config()["lora"]
    ser = serial.Serial(lora["port"], lora["baud"], timeout=1)
    send_drone_flypath_menu(ser, lora["ground_address"])
