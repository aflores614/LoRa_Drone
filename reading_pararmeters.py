from connect_to_vehicle import connect_to_vehicle
from mav_utils import request_position_stream


def read(master):
    print("Started")
    request_position_stream(master)
    while True:
        msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
        if msg is not None:
            relative_altitude = msg.relative_alt / 1000.0
            print(f"Altitude (MSL): Relative altitude: {relative_altitude:.2f} meters")
        else:
            print("No message Received")


if __name__ == "__main__":
    master = connect_to_vehicle()
    if master:
        read(master)
    else:
        print("Can't connect to vehicle")
