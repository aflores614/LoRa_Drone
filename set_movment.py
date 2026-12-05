"""...........................................................
-- Engineer: Andres Flores
-- Description: set of drone control functions leveraging 
-- MAVLink for precise and autonomous operations. Obstacle
-- protection comes from the central LiDAR monitor (lidar_monitor.py,
-- only when the LiDAR is enabled in config.json): a movement that
-- would approach an obstacle in the LiDAR's direction is refused, and
-- one in progress is stopped (STOP_FLY), while movement away from the
-- obstacle is allowed. Manual movement uses position offsets
-- (fly_movment). fly_to_waypoint guides the drone to GPS coordinates,
-- increse_alt changes altitude, fly_circle flies a circular path in
-- clockwise or counterclockwise direction.
--
-- fly_movment, fly_to_waypoint and fly_circle return one of the
-- result strings below so callers can react; they never land the
-- drone themselves.
--
-- The LiDAR covers only the direction it points (assumed: straight
-- ahead along the nose). Backward, sideways, upward and downward
-- movement is not protected.
................................................................"""

import logging
import math
import time

from pymavlink import mavutil

import flight_state
import lidar_monitor
from config import get_config
from get_location import get_location, offset_position, GPSError
from LoRa_Commands import notify
from mav_utils import get_relative_alt, get_heading_deg, request_position_stream
from travel_distance import distance_travel

# Result codes
REACHED = "REACHED"
TIMEOUT = "TIMEOUT"
OBSTACLE = "OBSTACLE"          # LiDAR saw something closer than the safe distance
SENSOR_FAULT = "SENSOR_FAULT"  # LiDAR enabled but data invalid, and on_invalid = hold
GPS_ERROR = "GPS_ERROR"
LINK_LOST = "LINK_LOST"        # set by the link monitor thread

# type_mask: position only (x, y, z used)
MASK_POSITION = 0b110111111000
# type_mask: velocity only (vx, vy, vz used)
MASK_VELOCITY = 0b110111000111
# type_mask: position + zero velocity (used for altitude changes)
MASK_ALTITUDE = 0b110111000000

_last_warning = {}


def _warn(key, text, every_s=10):
    """Log and send a warning to the ground station at most every `every_s` seconds."""
    now = time.time()
    if now - _last_warning.get(key, 0) >= every_s:
        _last_warning[key] = now
        logging.warning(text)
        notify(text)


def _send_local_target(master, mask, pos=(0, 0, 0), vel=(0, 0, 0)):
    master.mav.send(mavutil.mavlink.MAVLink_set_position_target_local_ned_message(
        10, master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
        int(mask),
        pos[0], pos[1], pos[2],
        vel[0], vel[1], vel[2],
        0, 0, 0,
        0, 0))


def STOP_FLY(master):
    # Position offset of zero = hold the current position.
    _send_local_target(master, MASK_POSITION)


def send_body_velocity(master, forward_mps):
    """Forward (+) / backward (-) velocity in the body frame, altitude and sideways speed zero."""
    _send_local_target(master, MASK_VELOCITY, vel=(forward_mps, 0, 0))


def Fly_to_Safe_distance(master):
    """Back away from an obstacle (only used when obstacle.on_detect = stop_and_back_off)."""
    cfg = get_config()
    back_speed = cfg["obstacle"]["back_off_speed_mps"]
    send_body_velocity(master, -back_speed)
    time.sleep(cfg["obstacle"]["safe_distance_m"] / back_speed + cfg["flight"]["speed_margin_s"])
    STOP_FLY(master)


def bearing_deg(lat1, lon1, lat2, lon2):
    """Initial bearing from point 1 to point 2 in degrees (0 = north, 90 = east)."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def direction_is_guarded(travel_bearing_deg, heading_deg):
    """True if moving along travel_bearing could approach what the (nose-pointing) LiDAR sees.

    Unknown heading is treated as guarded: the safe assumption.
    """
    if heading_deg is None:
        return True
    relative = (travel_bearing_deg - heading_deg + 540.0) % 360.0 - 180.0
    return abs(relative) <= get_config()["obstacle"]["relevant_half_angle_deg"]


def _check_obstacle(master, guarded=True):
    """Return None to keep flying, or a result code after stopping the drone.

    guarded=False means the movement is away from / outside the LiDAR's view: nothing to check.
    """
    if not guarded:
        return None
    cfg = get_config()
    state = lidar_monitor.get_monitor().current()["obstacle"]
    if state in (lidar_monitor.OFF, lidar_monitor.CLEAR):
        return None
    if state == lidar_monitor.OBSTACLE:
        STOP_FLY(master)
        if cfg["obstacle"]["on_detect"] == "stop_and_back_off":
            Fly_to_Safe_distance(master)
        notify("INFO:Obstacle Detected")
        logging.info("Obstacle Detected")
        return OBSTACLE
    # UNKNOWN: enabled but the data cannot be trusted; never treated as "clear"
    if cfg["lidar"]["on_invalid"] == "hold":
        STOP_FLY(master)
        notify("INFO:LiDAR data invalid, holding position")
        logging.warning("LiDAR data invalid, holding position")
        return SENSOR_FAULT
    _warn("lidar_invalid", "INFO:LiDAR data invalid")
    return None


def fly_movment(master, x, y):
    flight = get_config()["flight"]
    # x forward, y right (metres, relative to the current position and heading).
    # Only a forward component moves toward what the LiDAR sees.
    guarded = x > 0
    result = _check_obstacle(master, guarded)
    if result:
        return result
    _send_local_target(master, MASK_POSITION, pos=(x, y, 0))

    duration = (abs(x) + abs(y)) / flight["assumed_speed_mps"] + flight["speed_margin_s"]
    end_time = time.time() + duration + flight["speed_margin_s"]

    while time.time() < end_time:
        if flight_state.link_lost.is_set():
            return LINK_LOST
        result = _check_obstacle(master, guarded)
        if result:
            return result
        time.sleep(flight["check_interval_s"])
    return REACHED


def fly_to_waypoint(master, lat, lon, ALT, ignore_link_lost=False):
    flight = get_config()["flight"]
    try:
        current_lat, current_lon, current_alt = get_location(master, timeout_s=3)
    except GPSError:
        logging.error("Error trying to current location in fly_to_waypoint function")
        notify("INFO:GET_LOCATION in fly point fail")
        return GPS_ERROR

    heading = get_heading_deg(master, 0.1)
    heading_time = time.time()
    guarded = direction_is_guarded(bearing_deg(current_lat, current_lon, lat, lon), heading)
    result = _check_obstacle(master, guarded)
    if result:
        return result

    master.mav.send(mavutil.mavlink.MAVLink_set_position_target_global_int_message(
        10, master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        int(MASK_POSITION),
        int(lat * 1e7), int(lon * 1e7), ALT,
        0, 0, 0,
        0, 0, 0,
        0, 0))
    start_time = time.time()

    while True:
        if not ignore_link_lost and flight_state.link_lost.is_set():
            return LINK_LOST
        try:
            current_lat, current_lon, current_alt = get_location(master, timeout_s=3)
        except GPSError:
            logging.error("Error trying to current location in fly_to_waypoint function")
            notify("INFO:GET_LOCATION in fly point fail")
            return GPS_ERROR

        if time.time() - heading_time >= 1.0:
            heading = get_heading_deg(master, 0.1)
            heading_time = time.time()
        guarded = direction_is_guarded(bearing_deg(current_lat, current_lon, lat, lon), heading)
        result = _check_obstacle(master, guarded)
        if result:
            return result

        remaining = distance_travel(current_lat, lat, current_lon, lon)
        if remaining <= flight["arrival_tolerance_m"]:
            logging.info("Reach Target Position")
            notify("INFO:Reach Target Position")
            return REACHED
        if time.time() - start_time >= flight["waypoint_timeout_s"]:
            notify("INFO:Fly Waypoint timeout")
            logging.info("Waypoint Timeout")
            return TIMEOUT
        logging.info("Enroute to target Position (%.1f m left)", remaining)
        time.sleep(flight["check_interval_s"])


def increse_alt(master, alt):
    """Change altitude by `alt` metres (negative = descend). True when the new altitude is reached."""
    flight = get_config()["flight"]
    start_alt = get_relative_alt(master)
    if start_alt is None:
        print("No altitude data from the autopilot")
        return False
    target_alt = start_alt + alt
    _send_local_target(master, MASK_ALTITUDE, pos=(0, 0, -alt))
    request_position_stream(master)
    end_time = time.time() + flight["altitude_change_timeout_s"]
    while time.time() < end_time:
        relative_altitude = get_relative_alt(master, timeout_s=2)
        if relative_altitude is not None:
            print(f"Current altitude: {relative_altitude}")
            if abs(relative_altitude - target_alt) <= flight["altitude_tolerance_m"]:
                print(f"Reached target altitude of {target_alt} meters")
                return True
        time.sleep(0.5)
    print("Timeout reached. Unable to reach target altitude.")
    return False


def fly_circle(master, radius, altitude, dir):
    """Fly a circle of `radius` m around the current position. dir: 1 = clockwise, 0 = counter-clockwise."""
    num_waypoint = get_config()["circle"]["waypoints"]
    try:
        center_lat, center_lon, _ = get_location(master)
    except GPSError:
        return GPS_ERROR

    waypoints = []
    for i in range(num_waypoint):
        lat, lon = offset_position(center_lat, center_lon, radius, i * 360.0 / num_waypoint)
        waypoints.append((lat, lon))
        logging.info("Circle Waypoints : %f, %f" % (lat, lon))
        notify("INFO:Calcuate CIRCLE Waypoint " + str(i + 1) + "/" + str(num_waypoint))

    order = range(num_waypoint) if dir == 1 else range(num_waypoint - 1, -1, -1)
    for step, index in enumerate(order):
        lat, lon = waypoints[index]
        result = fly_to_waypoint(master, lat, lon, altitude)
        if result != REACHED:
            logging.info("Circle stopped at point %d: %s", step + 1, result)
            notify("INFO:Circle stopped: " + result)
            return result
        logging.info("Point %d complete " % (step + 1))
        notify("ACK:Circle Waypoint " + str(step + 1) + "/" + str(num_waypoint))
    return REACHED
