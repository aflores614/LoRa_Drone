from connect_to_vehicle import connect_to_vehicle
from disarm_drone import disarm_drone
from land import land


def abort_mission(master):
    if land(master):
        disarm_drone(master)
    raise SystemExit(1)


if __name__ == "__main__":
    master = connect_to_vehicle()
    if master:
        abort_mission(master)
