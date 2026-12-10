"""Display-only estimate telemetry for DualPosition. Coordinates are WGS84 degrees."""
import argparse
import math
import os
import struct
import sys
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil


def send_estimate(mav, gcs, latitude, longitude):
    if not (-90 <= latitude <= 90 and -180 <= longitude <= 180):
        raise ValueError("coordinates outside WGS84 degree range")
    payload = struct.pack("<3sBii", b"DPM", 1, round(latitude * 1e7),
                          round(longitude * 1e7)).ljust(249, b"\0")
    mav.v2_extension_send(0, gcs, 0, 48001, payload)


def samples(link, vehicle, mode):
    if mode == "gps-offset":
        while True:
            msg = link.recv_match(type="GPS_RAW_INT", blocking=True, timeout=3)
            if msg is None:
                print("Waiting for GPS_RAW_INT", file=sys.stderr)
                continue
            if (msg.get_srcSystem(), msg.get_srcComponent()) == (vehicle, 1) and msg.fix_type >= 3:
                yield msg.lat / 1e7 + math.degrees(5 / 6371000), msg.lon / 1e7
    else:
        for line in sys.stdin:
            try:
                latitude, longitude = map(float, line.strip().split(","))
            except ValueError:
                print("Expected latitude,longitude", file=sys.stderr)
                continue
            yield latitude, longitude


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["gps-offset", "stdin"])
    parser.add_argument("--port", required=True)
    parser.add_argument("--baud", type=int, required=True)
    parser.add_argument("--vehicle", type=int, default=1)
    parser.add_argument("--gcs", type=int, default=255)
    args = parser.parse_args()
    if not (1 <= args.vehicle <= 255 and 1 <= args.gcs <= 255 and args.vehicle != args.gcs):
        parser.error("vehicle and GCS must have distinct IDs in 1..255")
    link = mavutil.mavlink_connection(args.port, baud=args.baud, source_system=args.vehicle,
                                      source_component=191, dialect="ardupilotmega")
    try:
        last = -math.inf
        for lat, lon in samples(link, args.vehicle, args.mode):
            now = time.monotonic()
            if now - last >= 0.5:
                try:
                    send_estimate(link.mav, args.gcs, lat, lon)
                    last = now
                except ValueError as exc:
                    print(exc, file=sys.stderr)
    finally:
        link.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
