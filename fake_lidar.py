"""Simulated TF-Luna LiDAR for testing without hardware (bench, ArduPilot SITL, recorded data).

Serves TF-Luna frames over TCP. Point the drone software at it by setting in config.json:
    "lidar": {"port": "socket://127.0.0.1:5000"}   and   "features": {"lidar_obstacle_detection": true}

    python fake_lidar.py --mode constant --distance 2.8
    python fake_lidar.py --mode ramp --distance 2.0 --to 6.0 --seconds 20     (target walks away)
    python fake_lidar.py --mode dropout --distance 2.8                       (5 s data, 5 s silence, repeat)
    python fake_lidar.py --mode noise --distance 2.8                         (noisy readings)
    python fake_lidar.py --mode csv --csv recorded.csv                       (one distance in metres per line)
    python fake_lidar.py --mode none                                         (sensor alive, nothing in range)
"""
import argparse
import itertools
import random
import socket
import time

FRAME_RATE_HZ = 50.0


def frame(distance_m, strength=800):
    """One 9-byte TF-Luna frame: 59 59 DistL DistH AmpL AmpH TempL TempH Checksum."""
    cm = max(0, min(int(round(distance_m * 100)), 0xFFFF))
    body = bytearray([0x59, 0x59, cm & 0xFF, cm >> 8, strength & 0xFF, strength >> 8, 0, 0])
    body.append(sum(body) & 0xFF)
    return bytes(body)


def distances(args):
    """Yield (distance_m or None for 'send nothing', strength) forever, one per frame."""
    start = time.time()
    if args.mode == "csv":
        values = [float(line) for line in open(args.csv) if line.strip()]
        yield from ((v, 800) for v in itertools.cycle(values))
        return
    while True:
        t = time.time() - start
        if args.mode == "constant":
            yield args.distance, 800
        elif args.mode == "ramp":
            fraction = min(t / args.seconds, 1.0)
            yield args.distance + (args.to - args.distance) * fraction, 800
        elif args.mode == "noise":
            yield max(0.3, random.gauss(args.distance, 0.25)), 800
        elif args.mode == "dropout":
            yield (args.distance, 800) if int(t // 5) % 2 == 0 else (None, 0)
        elif args.mode == "none":
            yield 0.0, 10  # weak signal: the sensor sees no target in range


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mode", default="constant", choices=["constant", "ramp", "noise", "dropout", "csv", "none"])
    parser.add_argument("--distance", type=float, default=2.8)
    parser.add_argument("--to", type=float, default=6.0)
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--csv")
    parser.add_argument("--port", type=int, default=5000)
    args = parser.parse_args()

    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("127.0.0.1", args.port))
    server.listen(1)
    print(f"Simulated LiDAR on socket://127.0.0.1:{args.port} ({args.mode})")
    while True:
        client, _ = server.accept()
        print("drone software connected")
        try:
            for distance, strength in distances(args):
                if distance is not None:
                    client.sendall(frame(distance, strength))
                time.sleep(1.0 / FRAME_RATE_HZ)
        except OSError:
            print("drone software disconnected")


if __name__ == "__main__":
    main()
