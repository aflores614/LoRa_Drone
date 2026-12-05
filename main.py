"""...........................................................
-- Engineer: Andres Flores
-- Description: The main script facilitates the connection between 
-- a ground control system and a drone, enabling commands for 
-- autonomous navigation, flight patterns, and telemetry exchange 
-- via LoRa communication.
-- Ports, limits, thresholds and optional features (LiDAR, link-loss
-- monitor, menu items, ...) are set in config.json.
................................................................"""
import logging
import sys
import time
from contextlib import ExitStack, contextmanager

import serial

import command_protocol
import flight_state
import follow_mode
from arm_drone import arm_drone
from check_pre_arm import check_pre_arm
from config import get_config, get_warnings, resolve_path
from connect_to_vehicle import connect_to_vehicle
from disarm_drone import disarm_drone
from drone_menu import send_drone_flypath_menu
from flight_manager import FlightManager
from get_location import get_location, GPSError
from if_number import is_number_float, is_number_int
from land import land
from lidar_distance import start_lidar
from log_file import setup_log_file
from LoRa_Commands import (send_command, get_address, get_network, read_command,
                           set_parameter, set_default_link, CMD_PENDING)
from mav_utils import get_relative_alt
from Range_Test import test_lora_comm_range, PASS, SIGNAL_LOSS
from set_mode import set_mode
from set_movment import (fly_movment, fly_to_waypoint, increse_alt, fly_circle,
                         REACHED, GPS_ERROR, LINK_LOST)
from Signal_Test import link_monitor
from takeoff import takeoff
from travel_distance import distance_travel

MAX_CONSECUTIVE_ERRORS = 5


class Mission:
    def __init__(self, ser, gc_address, master, altitude, mgr=None):
        self.ser = ser
        self.gc = gc_address
        self.master = master
        self.altitude = altitude
        self.mgr = mgr  # FlightManager (commands, LiDAR, Follow)
        self.home_lat = None
        self.home_lon = None
        self.landed = False  # True once a landing was confirmed

    def say(self, text):
        send_command(self.ser, self.gc, text)

    def read(self):
        """Operator reply; also serves the vehicle-state refresh and wakes up for ground-station commands."""
        if self.mgr is None:
            return read_command(self.ser)
        return read_command(self.ser, idle=self.mgr.service_idle, interrupt=self.mgr.pending)

    @contextmanager
    def flying(self, watch_link=True):
        """A flight action: Follow is refused meanwhile and, optionally, the LoRa link is watched."""
        with ExitStack() as stack:
            if self.mgr is not None:
                stack.enter_context(self.mgr.busy_ctx())
            if watch_link:
                stack.enter_context(link_monitor(self.ser, self.gc))
            yield


def ask_yes_no(ser, gc, prompt, invalid_prompt):
    """Returns True for 'y', False for 'n'."""
    while True:
        send_command(ser, gc, prompt)
        response = read_command(ser)
        logging.info(prompt.split(":", 1)[1].strip())
        if response == 'y':
            logging.info("Yes")
            return True
        if response == 'n':
            logging.info("No System OFF")
            return False
        if response != "No input":
            send_command(ser, gc, invalid_prompt)


def ask_number(st, prompt, retry_prompt, low=None, high=None, integer=False):
    """Ask the operator for a number inside [low, high].

    Returns None if they send 'cancel' or a ground-station command needs attention first.
    """
    st.say(prompt)
    while True:
        value = st.read()
        if value == "cancel" or value == CMD_PENDING:
            return None
        if is_number_float(value):
            number = float(value)
            in_range = (low is None or number >= low) and (high is None or number <= high)
            if in_range and (not integer or number == int(number)):
                return int(number) if integer else number
            if not in_range:
                st.say(f"INFO:Value must be between {low} and {high}")
        st.say(retry_prompt)


def recover_link_lost(st):
    """Link monitor reported the ground station is gone: fly home (and land if configured)."""
    action = get_config()["link_monitor"]["action"]
    logging.error("Link lost: returning home (%s)", action)
    flight_state.link_lost.clear()
    st.say("INFO:Link lost, returning home")
    result = fly_to_waypoint(st.master, st.home_lat, st.home_lon, st.altitude, ignore_link_lost=True)
    if action == "rth_land":
        st.landed = land(st.master)
        logging.info("Landed after link loss: %s (return home result %s)", st.landed, result)
    return True


def handle_flight_result(st, result):
    """React to a flight result. Returns True if the mission is over (drone landed)."""
    if result == LINK_LOST or flight_state.link_lost.is_set():
        recover_link_lost(st)
        return st.landed
    if result == GPS_ERROR:
        if get_config()["flight"]["on_gps_failure"] == "land":
            logging.info("INFO:GPS NOT Responding EMERGENCY Landing")
            st.say("INFO:EMERGENCY Landing")
            st.landed = land(st.master)
            return st.landed
        st.say("INFO:GPS NOT Responding")
    return False  # REACHED / OBSTACLE / SENSOR_FAULT / TIMEOUT were already reported


def run_command(st, command):
    """Execute one menu command. Returns True when the mission is over."""
    cfg = get_config()
    features = cfg["features"]
    flight = cfg["flight"]
    ser = st.ser

    required = {1: "fly_movement_menu", 2: "waypoint_menu", 3: "hover_menu", 4: "circle_menu",
                5: "return_home_menu", 6: "return_home_menu", 8: "range_test_menu"}
    if command in required and not features[required[command]]:
        st.say("INFO:Feature disabled in config")
        return False

    if command == 1:  # fly forward in meters
        logging.info("Fly Movement")
        x = ask_number(st, "INPUT:Enter X axis distance", "INPUT:Enter valid  x Distance value",
                       -flight["max_move_m"], flight["max_move_m"])
        if x is None:
            return False
        y = ask_number(st, "INPUT:Enter y axis distance", "INPUT:Enter valid y Distance value",
                       -flight["max_move_m"], flight["max_move_m"])
        if y is None:
            return False
        with st.flying():
            result = fly_movment(st.master, x, y)
        if handle_flight_result(st, result):
            return True
        if result == REACHED:
            st.say("ACK:Has reach to the target distance")

    elif command == 2:  # fly to a waypoint
        logging.info("Fly to a Waypoint")
        lat = ask_number(st, "INPUT:Enter Latitude:  ", "INPUT:Enter Latitude:  ", -90, 90)
        if lat is None:
            return False
        lon = ask_number(st, "INPUT:Enter Longitude:  ", "INPUT:Enter Longitude:  ", -180, 180)
        if lon is None:
            return False
        away = distance_travel(st.home_lat, lat, st.home_lon, lon)
        if away > flight["max_distance_from_home_m"]:
            st.say("INFO:Waypoint too far from home")
            return False
        with st.flying():
            result = fly_to_waypoint(st.master, lat, lon, st.altitude)
        return handle_flight_result(st, result)

    elif command == 3:  # change altitude (hover)
        logging.info("Hover")
        alt = ask_number(st, "INPUT:Enter atitude:  ", "INPUT:Enter atitude:  ",
                         flight["min_altitude_m"], flight["max_altitude_m"])
        if alt is None:
            return False
        with st.flying():
            reached = increse_alt(st.master, alt - st.altitude)
        if reached:
            st.altitude = alt
        else:
            st.say("INFO:Altitude not reached")
        if flight_state.link_lost.is_set():
            return handle_flight_result(st, LINK_LOST)
        time.sleep(2)

    elif command == 4:  # circle mode
        logging.info("Circle Mode")
        radius = ask_number(st, "INPUT:Enter Radius:  ", "INPUT:Enter Radius:  ", 1, flight["max_move_m"])
        if radius is None:
            return False
        direction = ask_number(st, "INPUT:Enter 1 for Clock, 0 for Counter-Clock",
                               "INPUT:Enter valid  direction value", 0, 1, integer=True)
        if direction is None:
            return False
        with st.flying():
            result = fly_circle(st.master, radius, st.altitude, direction)
        return handle_flight_result(st, result)

    elif command == 5:  # return home
        logging.info("Return Home")
        with st.flying(watch_link=False):
            result = fly_to_waypoint(st.master, st.home_lat, st.home_lon, st.altitude)
        return handle_flight_result(st, result)

    elif command == 6:  # return home and land
        logging.info("Return Home and Land")
        with st.flying(watch_link=False):
            result = fly_to_waypoint(st.master, st.home_lat, st.home_lon, st.altitude)
        if handle_flight_result(st, result):
            return True
        if result == REACHED:
            time.sleep(5)
            with st.flying(watch_link=False):
                st.landed = land(st.master)
            if not st.landed:
                st.say("INFO:Landing not confirmed")
            return st.landed
        st.say("INFO:Return Home not completed, not landing")

    elif command == 7:  # land and break
        logging.info("Land")
        with st.flying(watch_link=False):
            st.landed = land(st.master)
        if not st.landed:
            st.say("INFO:Landing not confirmed")
        return st.landed

    elif command == 8:  # LoRa communication range test
        logging.info("Testing Commication Range")
        target = ask_number(st, "INPUT:Enter Distance Range:  ", "INPUT:Enter Distance Range:  ",
                            1, cfg["range_test"]["max_distance_m"])
        if target is None:
            return False
        with st.flying(watch_link=False):
            result = test_lora_comm_range(st.master, ser, st.gc, target, st.altitude,
                                          st.home_lat, st.home_lon)
        if result == PASS:
            return False
        if result == SIGNAL_LOSS:
            logging.info("LoRa Range has max out")
            with st.flying(watch_link=False):
                home = fly_to_waypoint(st.master, st.home_lat, st.home_lon, st.altitude)
            if handle_flight_result(st, home):
                return True
            if home == REACHED:
                with st.flying(watch_link=False):
                    st.landed = land(st.master)
                return st.landed
            st.say("INFO:Return Home not completed, not landing")
            return False
        return handle_flight_result(st, result)

    else:
        st.say("INFO:Invalid input")
    return False


def handle_follow(st):
    """Run Follow on the main thread. Returns True if the mission is over."""
    reason = st.mgr.run_follow()
    logging.info("Follow ended: %s", reason)
    if reason == follow_mode.EXIT_COMM_LOSS:
        flight_state.link_lost.set()  # same failsafe as a lost link during any other flight action
        return handle_flight_result(st, LINK_LOST)
    if reason == follow_mode.EXIT_DISARMED:
        st.landed = True  # the autopilot disarmed: the flight is over
        return True
    return False


def menu_loop(st):
    errors = 0
    while True:
        try:
            if st.mgr.take_follow_request():
                if handle_follow(st):
                    return
                continue
            drone_command = send_drone_flypath_menu(st.ser, st.gc, idle=st.mgr.service_idle,
                                                    interrupt=st.mgr.pending)
            while drone_command != CMD_PENDING and not is_number_int(drone_command):
                drone_command = send_drone_flypath_menu(st.ser, st.gc, idle=st.mgr.service_idle,
                                                        interrupt=st.mgr.pending)
            if drone_command == CMD_PENDING:
                continue
            if run_command(st, int(drone_command)):
                return
            errors = 0
        except (KeyboardInterrupt, SystemExit):
            raise
        except Exception as e:
            errors += 1
            logging.error("Drone Menu ERROR: %s", str(e), exc_info=True)
            st.say("INFO:Drone Menu ERROR")
            if errors >= MAX_CONSECUTIVE_ERRORS:
                logging.error("Too many consecutive menu errors, leaving the menu")
                return


def main():
    cfg = get_config()  # never raises: bad settings fall back to safe defaults
    setup_log_file()
    for warning in get_warnings():
        logging.warning("Config: %s", warning)
    lora = cfg["lora"]
    gc_address = lora["ground_address"]
    try:
        ser = serial.Serial(lora["port"], lora["baud"], timeout=1)
    except serial.SerialException as e:
        logging.error("Cannot open LoRa port %s: %s", lora["port"], e)
        print(f"Cannot open LoRa port {lora['port']}: {e}")
        sys.exit(1)
    set_default_link(ser, gc_address)

    key = command_protocol.load_key(resolve_path(cfg["security"]["key_file"]))
    mgr = FlightManager(ser, gc_address, key, resolve_path(cfg["security"]["state_file"]))
    mgr.install()

    st = None
    try:
        print("The ADDRESS is:", get_address(ser))
        print("The network is:", get_network(ser))
        if lora["set_parameters_on_start"]:
            set_parameter(ser, lora["sf"], lora["bw"], lora["cr"], lora["preamble"])

        # Establish communication between Drone and Ground Control
        if not ask_yes_no(ser, gc_address, "INPUT:Connection y/n", "ERROR:Invalid input"):
            return
        if key is None:
            send_command(ser, gc_address, "WARN:No command key, signed commands are off")
        for warning in get_warnings()[:3]:
            send_command(ser, gc_address, "WARN:Config: " + warning[:150])

        try:
            lidar_on = start_lidar()
        except (serial.SerialException, OSError) as e:
            logging.error("LiDAR is enabled in config but unavailable: %s", e)
            send_command(ser, gc_address, "ERROR:LiDAR enabled but not available")
            return
        mgr.monitor.start()

        master = connect_to_vehicle()
        if not master:
            send_command(ser, gc_address, "ERROR:Vehicle connection failed")
            return
        mgr.attach_vehicle(master)
        send_command(ser, gc_address, "INFO:Vehicle Connected")
        send_command(ser, gc_address,
                     "INFO:Obstacle detection ON" if lidar_on else "INFO:Obstacle detection OFF")

        if not ask_yes_no(ser, gc_address, "INPUT:Arm Drone y/n: ", "INFO:Invalid input"):
            return

        st = Mission(ser, gc_address, master, cfg["flight"]["default_altitude_m"], mgr)
        if not check_pre_arm(master):
            st.say("ERROR:No GPS fix, not arming")
            return
        try:
            st.home_lat, st.home_lon, home_alt = get_location(master)
        except GPSError:
            st.say("ERROR:No GPS position, not arming")
            return
        logging.info("Home Position: %f, %f, %f" % (st.home_lat, st.home_lon, home_alt))

        if not set_mode(master, 'GUIDED'):
            st.say("ERROR:Cannot set GUIDED mode, not arming")
            return
        with link_monitor(ser, gc_address):
            armed = arm_drone(master)
            took_off = takeoff(master, st.altitude) if armed else False
        if not armed:
            st.say("ERROR:Arming failed")
            return
        logging.info("Drone is Arm")
        st.say("INFO:Drone is armed!")

        if flight_state.link_lost.is_set():
            handle_flight_result(st, LINK_LOST)
        elif not took_off:
            altitude_now = get_relative_alt(master)
            if altitude_now is None or altitude_now < 1.0:
                disarm_drone(master)
                st.say("ERROR:Takeoff failed, disarmed")
                return
            st.say("INFO:Takeoff altitude not confirmed")

        if not st.landed:
            menu_loop(st)

        if st.landed:
            disarm_drone(master)
            st.say("INFO:Drone is disarmed!")
        else:
            logging.warning("Menu ended while the drone may still be airborne")
            st.say("INFO:Menu stopped, drone may still be flying")

    except KeyboardInterrupt:
        logging.info("User On Rasberry pi Cancel")
        send_command(ser, gc_address, "INFO:User On Rasberry pi Cancel")
        if st is not None and not st.landed:
            logging.warning("Script stopped while the drone may still be airborne")
    finally:
        logging.info("Script Finish")
        send_command(ser, gc_address, "INFO:FInish")
        mgr.shutdown()
        ser.close()
        logging.shutdown()


if __name__ == "__main__":
    main()
