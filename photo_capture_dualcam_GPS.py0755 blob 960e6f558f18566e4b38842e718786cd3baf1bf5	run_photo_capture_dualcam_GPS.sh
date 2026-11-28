#!/usr/bin/env python3
"""
photo_capture_dualcam_GPS.py — photo_capture_dualcam.py + the Pixhawk GPS
position and relative height written into every photo's file name.

Same camera behaviour as photo_capture_dualcam.py: one shot every --interval
seconds (default 2) until --shots shots (default 10), CAM1 by default, or CAM0
/ both; TNR OFF by default; no VO / displacement calculation.

GPS: a background thread keeps reading the Pixhawk's GLOBAL_POSITION_INT
(requested at --gps-hz, default 10 Hz) and keeps only the LATEST fix. Right
after each shot's frames are grabbed, that latest fix is taken, so the name
holds where the drone was at that moment (gps age is logged; normally
< 1/gps-hz s). relative height = GLOBAL_POSITION_INT.relative_alt, i.e. metres
above the HOME (arming / take-off) point, not above the ground under the drone.

Startup: connects to the Pixhawk and waits up to --gps-wait-s (default 30) for
a first GPS fix. No Pixhawk or no fix -> it stops, unless --allow-nogps is
given (then files are named ..._nogps).

Output: photo_obtained/<yyyymmdd_hhmmss>_photo_dualcam_GPS_cam<1|0|both>/
    PHOTO_<yyyymmddhhmmss>_<nn>_cam<0|1>_<lat>_<lon>_<relalt>m.png
        e.g. PHOTO_20261128101530_01_cam1_25.0874717_121.6001959_60.25m.png
    ..._nogps.png     no GPS fix has been received yet (only with --allow-nogps)
    ..._stale.png     appended when the latest fix is older than 2 s
                      (link problem) -- the position is the last known one
    photo_log.csv     one row per photo: shot, cam, time, file, dt_s,
                      gps_fresh, lat, lon, alt_msl_m, rel_alt_m, gps_age_s,
                      heading_deg, fix_type, satellites
    run_args.txt      the exact settings of this run

THIS SCRIPT DOES NOT WRITE PARAMETERS TO THE PIXHAWK. It only requests data
streams (non-persistent; they reset when the Pixhawk reboots) and reads.

Usage:
    python3 photo_capture_dualcam_GPS.py                     # 10 shots, every 2 s, CAM1
    python3 photo_capture_dualcam_GPS.py --cam both --shots 300 --interval 1
    python3 photo_capture_dualcam_GPS.py --cam 0             # use CAM0 (default CAM1)
    python3 photo_capture_dualcam_GPS.py --port /dev/ttyTHS1 --baud 57600
    python3 photo_capture_dualcam_GPS.py --allow-nogps       # keep shooting without GPS
"""
import argparse
import csv
import os
import sys
import threading
import time
from datetime import datetime

# Same JetPack-vs-pip-opencv workaround as the other scripts -- before `import cv2`.
sys.path.insert(0, '/usr/lib/python3/dist-packages')
import cv2  # noqa: E402

import config  # noqa: E402
from live_vo_gps import capture_gray  # noqa: E402
from vo_flight_capture import IMAGE_WIDTH, IMAGE_HEIGHT, self_check_camera  # noqa: E402
from vo_capture_nopx import SENSOR_EXPOSURE_MIN_MS, SENSOR_EXPOSURE_MAX_MS  # noqa: E402
from photo_capture_nopx import open_camera  # noqa: E402  (sets tnr-mode)

GPS_STALE_S = 2.0  # older than this -> file name gets _stale, csv gps_fresh = 0


class GpsReader:
    """Background MAVLink reader keeping only the latest position / heading / GPS status."""

    def __init__(self, conn):
        self._conn = conn
        self._lock = threading.Lock()
        self._pos = self._pos_t = None      # (lat, lon, alt_msl_m, rel_alt_m)
        self._hdg = None                    # degrees, from GLOBAL_POSITION_INT.hdg
        self._fix = self._sats = None       # from GPS_RAW_INT
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name='mavlink-gps', daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                msg = self._conn.recv_match(type=['GLOBAL_POSITION_INT', 'GPS_RAW_INT'],
                                            blocking=True, timeout=0.5)
            except Exception as e:  # a transient serial error must not stop the capture
                print(f"WARNING: MAVLink read error: {e}")
                time.sleep(0.1)
                continue
            if msg is None:
                continue
            now = time.time()
            with self._lock:
                if msg.get_type() == 'GLOBAL_POSITION_INT':
                    if msg.lat == 0 and msg.lon == 0:   # EKF has no position yet
                        continue
                    self._pos = (msg.lat / 1e7, msg.lon / 1e7, msg.alt / 1000.0, msg.relative_alt / 1000.0)
                    self._pos_t = now
                    self._hdg = None if msg.hdg == 65535 else msg.hdg / 100.0
                else:
                    self._fix, self._sats = msg.fix_type, msg.satellites_visible

    def snapshot(self):
        now = time.time()
        with self._lock:
            return {'pos': self._pos, 'age': None if self._pos_t is None else now - self._pos_t,
                    'hdg': self._hdg, 'fix': self._fix, 'sats': self._sats}

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=2.0)


def connect_pixhawk(port, baud, gps_hz):
    """Returns a connection, or None if nothing answers."""
    try:
        from pymavlink import mavutil
    except ImportError:
        print("ERROR: pymavlink is not installed (pip3 install pymavlink).")
        return None
    print(f"Connecting to Pixhawk on {port} @ {baud} baud ...", end=' ', flush=True)
    try:
        conn = mavutil.mavlink_connection(port, baud=baud)
        if not conn.wait_heartbeat(timeout=10):
            print("no heartbeat.")
            return None
    except Exception as e:
        print(f"failed ({e}).")
        return None
    print(f"OK  sys={conn.target_system} comp={conn.target_component}")
    # Same stream request as the other capture programs, plus a faster
    # GLOBAL_POSITION_INT so the position in each name is at most ~1/gps_hz s old.
    conn.mav.request_data_stream_send(conn.target_system, conn.target_component,
                                      mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
    conn.mav.command_long_send(conn.target_system, conn.target_component,
                               mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                               mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
                               int(1e6 / gps_hz), 0, 0, 0, 0, 0)
    return conn


def gps_name_part(s):
    """File-name suffix for one GPS snapshot, and whether it is fresh."""
    pos, age = s['pos'], s['age']
    if pos is None:
        return 'nogps', False
    part = f"{pos[0]:.7f}_{pos[1]:.7f}_{pos[3]:.2f}m"
    fresh = age <= GPS_STALE_S
    return (part if fresh else part + '_stale'), fresh


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--interval', type=float, default=2.0, help='seconds between captures (default 2)')
    ap.add_argument('--shots', type=int, default=10, help='number of photos to take (default 10)')
    ap.add_argument('--cam', '--sensor-id', dest='cam', choices=['0', '1', 'both'], default='1',
                    help='which CSI camera(s) to use: 0 = CAM0, 1 = CAM1, both = CAM0+CAM1 (default 1)')
    ap.add_argument('--out-dir', default=None,
                    help='base folder (default: photo_obtained/ next to this script)')
    ap.add_argument('--self-check', action='store_true',
                    help='run the rotate-the-camera frozen-frame self-check before capturing')
    ap.add_argument('--wave-seconds', type=int, default=3)
    def_lo_ms = config.EXPOSURE_TIME_RANGE_NS[0] / 1e6
    def_hi_ms = config.EXPOSURE_TIME_RANGE_NS[1] / 1e6
    ap.add_argument('--exposure-ms', type=float, nargs=2, metavar=('MIN', 'MAX'),
                    default=[def_lo_ms, def_hi_ms],
                    help=f'shutter (exposure time) range in ms; auto-exposure stays inside it. '
                         f'Same value twice = fixed shutter, e.g. 2 2 (default {def_lo_ms:g} {def_hi_ms:g}, '
                         f'from config.py; sensor limit {SENSOR_EXPOSURE_MIN_MS}-{SENSOR_EXPOSURE_MAX_MS})')
    ap.add_argument('--tnr-mode', type=int, choices=[0, 1, 2], default=0,
                    help='temporal noise reduction: 0=off, 1=fast, 2=high quality (default 0 = OFF; '
                         'the camera driver itself would default to 1 = ON, which smears moving shots)')
    ap.add_argument('--tnr-strength', type=float, default=None,
                    help='TNR strength -1.0..1.0 (only matters if --tnr-mode > 0; default: not set)')
    gps = ap.add_argument_group('Pixhawk / GPS')
    gps.add_argument('--port', default='/dev/ttyTHS1', help='Pixhawk serial port (default /dev/ttyTHS1)')
    gps.add_argument('--baud', type=int, default=57600, help='baud rate (default 57600)')
    gps.add_argument('--gps-hz', type=float, default=10.0,
                     help='GLOBAL_POSITION_INT rate requested from the Pixhawk (default 10)')
    gps.add_argument('--gps-wait-s', type=float, default=30.0,
                     help='seconds to wait for the first GPS fix before giving up (default 30)')
    gps.add_argument('--allow-nogps', action='store_true',
                     help='keep shooting even without Pixhawk / GPS fix (files named ..._nogps)')
    args = ap.parse_args()
    if args.tnr_strength is not None and not -1.0 <= args.tnr_strength <= 1.0:
        ap.error(f"--tnr-strength must be between -1.0 and 1.0 (got {args.tnr_strength})")
    if not 0.5 <= args.gps_hz <= 50:
        ap.error(f"--gps-hz must be 0.5..50 (got {args.gps_hz})")

    exp_lo, exp_hi = args.exposure_ms
    if not (SENSOR_EXPOSURE_MIN_MS <= exp_lo <= exp_hi <= SENSOR_EXPOSURE_MAX_MS):
        ap.error(f"--exposure-ms needs {SENSOR_EXPOSURE_MIN_MS} <= MIN <= MAX <= {SENSOR_EXPOSURE_MAX_MS}")
    exposure_range_ns = (int(round(exp_lo * 1e6)), int(round(exp_hi * 1e6)))

    sensor_ids = [0, 1] if args.cam == 'both' else [int(args.cam)]
    cams_txt = '+'.join(f'CAM{sid}' for sid in sensor_ids)

    # ── Pixhawk first: no point opening the cameras if there is no GPS ──
    reader = None
    conn = connect_pixhawk(args.port, args.baud, args.gps_hz)
    if conn is None:
        if not args.allow_nogps:
            raise SystemExit("ERROR: Pixhawk not answering. Check the cable / power / --port, "
                             "or add --allow-nogps to shoot without GPS.")
        print("WARNING: no Pixhawk -- shooting WITHOUT GPS (files named ..._nogps).")
    else:
        reader = GpsReader(conn)
        print(f"Waiting up to {args.gps_wait_s:.0f}s for a GPS fix ...", flush=True)
        t_end = time.time() + args.gps_wait_s
        while time.time() < t_end and reader.snapshot()['pos'] is None:
            time.sleep(0.2)
        s = reader.snapshot()
        if s['pos'] is None:
            if not args.allow_nogps:
                reader.stop()
                raise SystemExit(f"ERROR: no GPS position from the Pixhawk within {args.gps_wait_s:.0f}s "
                                 f"(fix_type={s['fix']}, satellites={s['sats']}). Move to open sky and "
                                 "retry, or add --allow-nogps.")
            print("WARNING: no GPS fix yet -- photos are named ..._nogps until one arrives.")
        else:
            p = s['pos']
            print(f"GPS OK: {p[0]:.7f}, {p[1]:.7f}  alt_msl={p[2]:.1f}m  relative_alt={p[3]:.2f}m  "
                  f"fix_type={s['fix']}  satellites={s['sats']}\n")

    base_out_dir = args.out_dir or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'photo_obtained')
    out_dir = os.path.join(base_out_dir,
                           datetime.now().strftime('%Y%m%d_%H%M%S') + f'_photo_dualcam_GPS_cam{args.cam}')
    os.makedirs(out_dir, exist_ok=True)
    print(f"Photos will be saved to: {out_dir}")
    with open(os.path.join(out_dir, 'run_args.txt'), 'w') as f:
        f.write(f"command: {' '.join(sys.argv)}\n")
        for k, v in sorted(vars(args).items()):
            f.write(f"{k}: {v}\n")

    caps = {}  # sensor_id -> VideoCapture
    try:
        for sid in sensor_ids:
            print(f"Opening camera CAM{sid} ({IMAGE_WIDTH}x{IMAGE_HEIGHT})...")
            caps[sid] = open_camera(sid, exposure_range_ns, args.tnr_mode, args.tnr_strength)
            # cap.isOpened() is True even when Argus failed to create its
            # CaptureSession, so prove a real frame arrives before going on.
            test_frame, _ = capture_gray(caps[sid])
            if test_frame is None:
                raise SystemExit(
                    f"CAM{sid} opened but delivers NO frames (Argus 'Failed to create CaptureSession' /\n"
                    "'Device is in use', or no camera connected on that port). Usually nvargus-daemon\n"
                    "is still holding a crashed session.\n"
                    "Fix:  sudo systemctl restart nvargus-daemon   then re-run.  Still failing -> reboot.")
            print(f"CAM{sid} open (test frame OK).\n")
    except BaseException:
        for c in caps.values():
            c.release()
        if reader:
            reader.stop()
        raise

    n_saved = 0
    n_save_failures = 0
    n_stale = n_nogps = 0
    csv_path = os.path.join(out_dir, 'photo_log.csv')
    empty = {'pos': None, 'age': None, 'hdg': None, 'fix': None, 'sats': None}
    try:
        if args.self_check:
            for sid, cap in caps.items():
                print(f"Self-check on CAM{sid}:")
                self_check_camera(cap, args.wave_seconds)

        print(f"Capturing {args.shots} shot(s) from {cams_txt}, one every {args.interval}s, "
              f"with GPS in the file name.\n")
        with open(csv_path, 'w', newline='') as fcsv:
            w = csv.writer(fcsv)
            w.writerow(['shot', 'cam', 'time', 'file', 'dt_s', 'gps_fresh', 'lat', 'lon',
                        'alt_msl_m', 'rel_alt_m', 'gps_age_s', 'heading_deg', 'fix_type', 'satellites'])
            prev_time = None
            fails_in_row = 0
            while n_saved < args.shots:
                t0 = time.time()
                # Grab every camera first, back-to-back, then save -- keeps
                # a "both" pair as close in time as possible.
                frames = {sid: capture_gray(cap)[0] for sid, cap in caps.items()}
                # GPS snapshot right after the grab = position at the moment of the shot.
                s = reader.snapshot() if reader else empty
                ts = datetime.now()
                bad = [sid for sid, f in frames.items() if f is None]
                if bad:
                    fails_in_row += 1
                    if fails_in_row >= 3:
                        print(f"ERROR: 3 frame grabs failed in a row on "
                              f"{', '.join(f'CAM{b}' for b in bad)} -- camera stopped delivering. "
                              "Try: sudo systemctl restart nvargus-daemon")
                        break
                    print(f"WARNING: frame grab failed on {', '.join(f'CAM{b}' for b in bad)}, retrying")
                    time.sleep(0.5)
                    continue
                fails_in_row = 0
                shot = n_saved + 1
                dt_s = 0.0 if prev_time is None else t0 - prev_time
                gps_part, fresh = gps_name_part(s)
                pos = s['pos']

                saved_names = []
                for sid, frame in frames.items():
                    fname = f"PHOTO_{ts.strftime('%Y%m%d%H%M%S')}_{shot:02d}_cam{sid}_{gps_part}.png"
                    if cv2.imwrite(os.path.join(out_dir, fname), frame):
                        saved_names.append(fname)
                        w.writerow([shot, sid, ts.isoformat(timespec='milliseconds'), fname, f"{dt_s:.2f}",
                                    int(fresh),
                                    f"{pos[0]:.7f}" if pos else '', f"{pos[1]:.7f}" if pos else '',
                                    f"{pos[2]:.2f}" if pos else '', f"{pos[3]:.2f}" if pos else '',
                                    f"{s['age']:.3f}" if s['age'] is not None else '',
                                    f"{s['hdg']:.1f}" if s['hdg'] is not None else '',
                                    s['fix'] if s['fix'] is not None else '',
                                    s['sats'] if s['sats'] is not None else ''])
                    else:
                        n_save_failures += 1
                        print(f"WARNING: failed to save {fname}")
                fcsv.flush()
                if not saved_names:
                    continue
                n_saved += 1
                if pos is None:
                    n_nogps += 1
                elif not fresh:
                    n_stale += 1
                gps_txt = ('NO GPS' if pos is None else
                           f"rel_alt={pos[3]:.2f}m  gps_age={s['age']:.2f}s" + ('' if fresh else '  STALE!'))
                print(f"[{shot:2d}/{args.shots}] {'  '.join(saved_names)}  {gps_txt}")

                prev_time = t0
                if n_saved < args.shots:
                    time.sleep(max(0.0, args.interval - (time.time() - t0)))
    except KeyboardInterrupt:
        print("\nStopped early by user.")
    finally:
        for c in caps.values():
            c.release()
        if reader:
            reader.stop()

    print(f"\nDone: {n_saved}/{args.shots} shot(s) from {cams_txt} saved to {out_dir}")
    if n_nogps or n_stale:
        print(f"WARNING: {n_nogps} shot(s) without GPS, {n_stale} shot(s) with a STALE (>{GPS_STALE_S:.0f}s) "
              f"GPS position -- see photo_log.csv")
    if n_save_failures:
        print(f"WARNING: {n_save_failures} photo(s) failed to save -- check disk space.")


if __name__ == '__main__':
    main()
