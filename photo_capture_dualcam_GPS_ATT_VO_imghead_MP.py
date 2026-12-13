#!/usr/bin/env python3
"""
photo_capture_dualcam_GPS_ATT_VO_imghead_MP.py -- photo_capture_dualcam_GPS_ATT_VO_imghead.py (imported,
not modified: same photos, same VO, same logs) + the VO position shown LIVE in Mission Planner.

    VO lat/lon -> Jetson UART -> Pixhawk (only forwards it) -> telemetry radio -> Mission Planner + DualPosition.dll
    Mission Planner map:  normal flight track = real GPS,  RED line / red dot = VO,  blue dot = GPS_RAW_INT

DISPLAY ONLY: the packet is MAVLink V2_EXTENSION type 48001 (DualPosition-1.0 format, see its manual). It is not
GPS_INPUT, so the EKF / GPS / flight control of the Pixhawk never use it.

A new VO position goes out as soon as it is computed, and the newest one is repeated every --mp-period-s because
the plugin erases the red line after 3 s without a packet. A VO step that FAILED gives no new position, unless it
was filled with the recent mean velocity (in flight, up to --fill-max-s in a row); after --mp-hold-s without any
new one the sending stops (the red dot and line then disappear: VO is lost).
The VO track starts at the GPS position of the first photo and is moved, ONCE, to the GPS position of the take-off
photo (first photo >= --origin-reset-alt, default 2 m): on the map the red dot jumps onto the drone at take-off.
Start the program ON THE GROUND with a GPS fix.

Extra options (all other options: see the program above; `--help` lists them too):
  --mp-cam 0|1        camera whose VO is shown (default 1; it needs --calib0 / --calib1)
  --mp-gcs N          MAVLink system ID of Mission Planner (default 255; 0 = all)
  --mp-period-s S     repeat period (default 0.5)
  --mp-hold-s S       stop after this long without a new VO position (default 10)
  --mp-test S         no cameras: for S seconds send the Pixhawk position moved 5 m north (ground test of the
                      whole Jetson -> Pixhawk -> radio -> Mission Planner path)
"""
import argparse
import math
import struct
import sys
import threading
import time

import photo_capture_dualcam_GPS_ATT_VO_imghead as P

COMPANION_ID, MESSAGE_TYPE = 191, 48001          # fixed by DualPosition.cs
VEHICLE_ID = 1                                   # our source system = the Pixhawk's SYSID_THISMAV (the plugin drops others)


def dpm_payload(lat, lon):
    """DualPosition packet: 'DPM', version 1, int32 lat*1e7, int32 lon*1e7 (little endian), zero padded to 249."""
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):      # also rejects NaN
        raise ValueError(f"bad coordinates {lat}, {lon}")
    return struct.pack('<3sBii', b'DPM', 1, round(lat * 1e7), round(lon * 1e7)).ljust(249, b'\0')


class MpSender(threading.Thread):
    """Sends the newest VO position to Mission Planner through the already open Pixhawk link."""

    def __init__(self, conn, gcs, period_s, hold_s):
        super().__init__(name='mp-sender', daemon=True)
        from pymavlink.dialects.v20 import ardupilotmega as mav2      # v2: trailing zeros are not transmitted
        # Fixed ID, NOT conn.target_system: that is still 0 when the first heartbeat received is one the Pixhawk
        # forwarded from Mission Planner (or a gimbal), and the plugin would then ignore every packet of the run.
        self.mav = mav2.MAVLink(conn, srcSystem=VEHICLE_ID, srcComponent=COMPANION_ID)
        if conn.target_system not in (0, VEHICLE_ID):
            print(f"WARNING: the Pixhawk has system ID {conn.target_system}, but VO is sent as {VEHICLE_ID}: "
                  f"Mission Planner will not show it (change VEHICLE_ID)")
        self.gcs, self.period_s, self.hold_s = gcs, period_s, hold_s
        self.cond = threading.Condition()
        self.pos, self.t_new, self.fresh, self.stopping = None, 0.0, False, False
        self.n_sent = self.n_err = 0
        self.held = False

    def update(self, lat, lon):
        with self.cond:
            if self.held:
                print("   MP: VO is back, sending again")
            self.pos, self.t_new, self.fresh, self.held = (lat, lon), time.monotonic(), True, False
            self.cond.notify()

    def run(self):
        while True:
            with self.cond:
                if not self.fresh and not self.stopping:
                    self.cond.wait(self.period_s)
                if self.stopping:
                    return
                self.fresh = False
                pos, age = self.pos, time.monotonic() - self.t_new
                if pos is None or self.held:
                    continue
                if age > self.hold_s:
                    self.held = True
                    print(f"   MP: no new VO position for {self.hold_s:g} s -- stopped sending (red line disappears)")
                    continue
            try:
                self.mav.v2_extension_send(0, self.gcs, 0, MESSAGE_TYPE, dpm_payload(*pos))
                self.n_sent += 1
            except Exception as e:                       # the display must never stop photos / VO
                self.n_err += 1
                if self.n_err in (1, 10, 100):
                    print(f"WARNING: sending to Mission Planner failed ({self.n_err}x): {e}")

    def stop(self):
        with self.cond:
            self.stopping = True
            self.cond.notify()
        self.join(timeout=2.0)


def parse():
    ap = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    ap.add_argument('--mp-cam', type=int, choices=[0, 1], default=1)
    ap.add_argument('--mp-gcs', type=int, default=255)
    ap.add_argument('--mp-period-s', type=float, default=0.5)
    ap.add_argument('--mp-hold-s', type=float, default=10.0)
    ap.add_argument('--mp-test', type=float, default=0.0)
    a, rest = ap.parse_known_args()
    if any(x.startswith('--mp-') for x in rest):
        sys.exit(f"ERROR: unknown option: {[x for x in rest if x.startswith('--mp-')]}")
    if not 0 <= a.mp_gcs <= 255:
        sys.exit("ERROR: --mp-gcs must be 0..255")
    if not 0.2 <= a.mp_period_s <= 2.5:
        sys.exit("ERROR: --mp-period-s must be 0.2..2.5 (the plugin erases the line after 3 s)")
    return a, rest


def ground_test(a, rest):
    ap = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    ap.add_argument('--port', default='/dev/ttyTHS1')
    ap.add_argument('--baud', type=int, default=57600)
    b, _ = ap.parse_known_args(rest)
    conn = P.connect_pixhawk(b.port, b.baud, 5, 5)
    if conn is None:
        sys.exit("ERROR: Pixhawk not answering")
    reader, tx = P.GpsReader(conn), MpSender(conn, a.mp_gcs, a.mp_period_s, a.mp_hold_s)
    tx.start()
    print(f"TEST: sending the Pixhawk position + 5 m north for {a.mp_test:g} s. Mission Planner must show a red dot "
          f"about 5 m north of the drone.", flush=True)
    t_end, t_say = time.time() + a.mp_test, 0.0
    try:
        while time.time() < t_end:
            s = reader.snapshot()
            good = s['pos'] is not None and s['age'] < P.GPS_STALE_S
            if good:
                tx.update(s['pos'][0] + math.degrees(5 / 6371000), s['pos'][1])
            if time.time() - t_say > 5:
                t_say = time.time()
                print(f"  packets sent: {tx.n_sent}" if good else "  waiting for a position from the Pixhawk (GPS fix?) ...", flush=True)
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    tx.stop()
    reader.stop()
    print(f"TEST done, {tx.n_sent} packets sent")


def main():
    a, rest = parse()
    if '-h' in rest or '--help' in rest:
        print(__doc__)
    elif a.mp_test > 0:
        return ground_test(a, rest)
    sys.argv[1:] = rest                                # what is left belongs to the imported program
    state = {'tx': None, 'vo': False}
    connect0, LiveVO0 = P.connect_pixhawk, P.LiveVO

    def connect(*args, **kw):
        conn = connect0(*args, **kw)
        if conn is not None:
            state['tx'] = MpSender(conn, a.mp_gcs, a.mp_period_s, a.mp_hold_s)
            state['tx'].start()
        return conn

    class LiveVOtoMP(LiveVO0):
        def __init__(self, calibs, *args, **kw):
            super().__init__(calibs, *args, **kw)
            if a.mp_cam in calibs and state['tx'] is not None:
                print(f"Mission Planner: VO of CAM{a.mp_cam} -> system {state['tx'].mav.srcSystem} component "
                      f"{COMPANION_ID}, to GCS {a.mp_gcs} (display only)")
            else:
                print(f"WARNING: nothing will be shown in Mission Planner: CAM{a.mp_cam} has no VO "
                      f"(--calib{a.mp_cam} / --cam) or there is no Pixhawk")

        def _row(self, **kv):                          # called once per photo, with that photo's final VO result
            super()._row(**kv)
            first = not kv.get('prev_file')            # first photo: VO = GPS start point
            reset = kv.get('origin_reset') == 1          # take-off photo: VO = GPS there (new origin), even if its step failed
            filled = bool(kv.get('fill_north_m'))      # failed step moved at the recent mean velocity
            if state['tx'] is not None and kv.get('cam') == a.mp_cam and kv.get('vo_lat') and (kv.get('vo_ok') or first or reset or filled):
                state['tx'].update(float(kv['vo_lat']), float(kv['vo_lon']))

    P.connect_pixhawk, P.LiveVO = connect, LiveVOtoMP
    try:
        P.main()
    finally:
        if state['tx'] is not None:
            state['tx'].stop()
            print(f"Mission Planner: {state['tx'].n_sent} VO packets sent, {state['tx'].n_err} errors")


if __name__ == '__main__':
    main()
