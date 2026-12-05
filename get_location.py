"""...........................................................
-- Engineer: Andres Flores
-- Description:cript retrieves the GPS location of a drone 
-- using MAVLink commands while monitoring the health of GPS data. 
-- If valid GPS data is unavailable it raises GPSError so the caller
-- decides what to do (the flight code never lands from in here),
-- also calculate new coordinate waypoints
................................................................"""
import logging
import math
import time

from pymavlink import mavutil

from config import get_config
from LoRa_Commands import notify

EARTH_RADIUS_M = 6378137.0


class GPSError(Exception):
    pass


def request_gps_stream(master):
    """Ask the autopilot for GPS_RAW_INT at 1 Hz (once per connection)."""
    if getattr(master, "_gps_interval_requested", False):
        return
    master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, 1000000,
            0, 0, 0, 0, 0, 0
    )
    master._gps_interval_requested = True


def get_location(master, timeout_s=None):
    """Return (lat, lon, alt) from a valid GPS fix; raise GPSError if none within timeout_s."""
    flight = get_config()["flight"]
    if timeout_s is None:
        timeout_s = flight["gps_timeout_s"]
    request_gps_stream(master)
    end_time = time.time() + timeout_s
    last_notice = 0.0
    while time.time() < end_time:
        msg = master.recv_match(type='GPS_RAW_INT', blocking=True, timeout=1)
        if msg is not None:
            lat = msg.lat / 1e7
            lon = msg.lon / 1e7
            alt = msg.alt / 1e3
            if msg.fix_type >= flight["gps_min_fix_type"] and lat != 0.0 and lon != 0.0:
                return lat, lon, alt
            logging.info("INFO:GPS Bad Health (fix_type=%s)", msg.fix_type)
        if time.time() - last_notice >= 5:
            logging.info("INFO.WAITING FOR GPS")
            notify("INFO:Waiting For Location")
            last_notice = time.time()
    notify("INFO:GPS NOT Responding")
    raise GPSError("No valid GPS position within %.0f s" % timeout_s)


def offset_position(lat, lon, distance, angle_deg):
    """Point `distance` metres from (lat, lon) at `angle_deg` (0 = north, 90 = east)."""
    angle = math.radians(angle_deg)
    lat_r = math.radians(lat)
    lon_r = math.radians(lon)
    offset = distance / EARTH_RADIUS_M
    new_lat = lat_r + offset * math.cos(angle)
    new_lon = lon_r + offset * (math.sin(angle) / math.cos(lat_r))
    return math.degrees(new_lat), math.degrees(new_lon)


def get_waypoint(master, distance, angle, origin=None):
    """Waypoint `distance` m from `origin` (default: current position) at `angle` degrees."""
    if origin is None:
        lat, lon, alt = get_location(master)
    else:
        lat, lon = origin
    return offset_position(lat, lon, distance, angle)
