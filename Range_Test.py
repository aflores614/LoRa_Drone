"""...........................................................
-- Engineer: Andres Flores
-- Description:script tests the communication range of a LoRa 
-- system integrated with a drone using MAVLink for navigation. 
-- It generates waypoints at set intervals along the desired 
-- target distance and guides the drone to each point. The drone
-- only moves on to the next point after the ground station has
-- answered a test packet.
-- Returns PASS, SIGNAL_LOSS, or the flight result that stopped it.
................................................................"""
import logging
import time

import serial

from config import get_config
from get_location import get_location, offset_position, GPSError
from LoRa_Commands import send_command, read_packet
from set_movment import fly_to_waypoint, REACHED, GPS_ERROR

PASS = "PASS"
SIGNAL_LOSS = "SIGNAL_LOSS"


def rx_test(ser):
    packet = read_packet(ser, 5)  # 5 seconds wait time
    if packet is not None:
        logging.info("Signal Strength: " + packet["rssi"])
        return True
    return False


def tx_test(ser, GC_Address):
    send_command(ser, GC_Address, "TEST:LoRa_CT ")
    rx = rx_test(ser)
    print(rx)
    return rx


def test_lora_comm_range(master, ser, GC_Address, Target_distance, altitude, home_lat, home_lon):
    cfg = get_config()["range_test"]
    num_waypoint = cfg["waypoints"]
    intervals = Target_distance / num_waypoint
    print(num_waypoint, intervals)

    try:
        origin_lat, origin_lon, _ = get_location(master)
    except GPSError:
        return GPS_ERROR

    waypoints = []
    logging.info("Total Distance for LoRa Comm Test: %f" % Target_distance)
    for n in range(num_waypoint):
        print("Point ", n)
        lat, lon = offset_position(origin_lat, origin_lon, (n + 1) * intervals, 0)
        waypoints.append((lat, lon))
        logging.info("Waypoints : %f, %f" % (lat, lon))
        send_command(ser, GC_Address, "INFO:Calcuate Waypoint " + str(n + 1) + "/" + str(num_waypoint))
    send_command(ser, GC_Address, "INFO:Start Test")

    i = 0
    missed = 0
    while i < num_waypoint:
        if tx_test(ser, GC_Address):
            missed = 0
            lat, lon = waypoints[i]
            result = fly_to_waypoint(master, lat, lon, altitude)
            if result != REACHED:
                return result
            logging.info("Point %d complete " % (i + 1))
            send_command(ser, GC_Address, "ACK:Waypoint " + str(i + 1) + "/" + str(num_waypoint))
            i += 1
        else:
            logging.info("Singal Loss")
            missed += 1
            if missed >= cfg["max_missed_replies"]:
                return SIGNAL_LOSS
            time.sleep(1)

    logging.info("All waypoints complete")
    send_command(ser, GC_Address, "INFO:ALL Waypoint Complete")
    send_command(ser, GC_Address, "ACK:Flying back Home")
    result = fly_to_waypoint(master, home_lat, home_lon, altitude)
    if result != REACHED:
        return result

    logging.info("Test Past of %f meters" % Target_distance)
    return PASS


if __name__ == "__main__":
    from connect_to_vehicle import connect_to_vehicle
    from log_file import setup_log_file

    setup_log_file()
    cfg_all = get_config()
    ser = serial.Serial(cfg_all["lora"]["port"], cfg_all["lora"]["baud"], timeout=1)
    gc = cfg_all["lora"]["ground_address"]
    master = connect_to_vehicle()
    send_command(ser, gc, "INFO:Test")
    home_lat, home_lon, home_alt = get_location(master)
    print(home_lat, home_lon, home_alt)
    print(test_lora_comm_range(master, ser, gc, 100, 5, home_lat, home_lon))
