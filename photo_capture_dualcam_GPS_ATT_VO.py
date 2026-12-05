#!/usr/bin/env python3
"""
photo_capture_dualcam_GPS_ATT_VO.py — photo_capture_dualcam_GPS_ATT.py + LIVE visual odometry
with CALIBRATED lenses (--calib0 / --calib1).

Everything below the next line is exactly as in photo_capture_dualcam_GPS_ATT.py (same photos,
same file names, same photo_log.csv). New in this version:

  * --calib0 FILE / --calib1 FILE: calibration JSON from camera_calib.py (pinhole or fisheye
    model: K, D). Only a camera that has a calibration file gets VO.
  * After each photo is saved, a BACKGROUND thread matches it with that camera's previous photo
    (CLAHE + SIFT, ratio test), turns the matched pixels into undistorted rays with the
    calibration (camera_calib.pixels_to_rays), projects them onto the flat ground with the
    camera attitude at the shot time (interpolated, see TIMING) and the relative altitude, and
    fits the ground displacement with RANSAC. The step comes out directly in NORTH / EAST metres.
    Capture timing is not affected: if VO falls behind, a frame is skipped for VO only.
  * --tilt0 / --tilt1: camera attitude used for the ground projection
        none         nadir camera, only the compass yaw   (use for a camera on a levelling gimbal)
        body         body roll / pitch / yaw               (DEFAULT for both: hard-mounted camera)
        body_gimbal  body x reported gimbal angles
    Convention as vo_flight_capture_fix2.pixels_to_ground: image-up = body forward, rotated by
    --mount-yaw0 / --mount-yaw1 (deg, default 0).
  * vo_log.csv: one row per camera per photo: VO step (north, east, length), the GPS step between
    the same two shots and the difference, running VO and GPS totals, inliers, fit scale (~1 if
    altitude and focal length are right) and rotation (~0).
  * The calibration files are copied into the run folder and summarised in run_args.txt.

Original description:
photo_capture_dualcam_GPS_ATT.py — photo_capture_dualcam_GPS.py + the drone's
attitude (roll, pitch, yaw) at the moment of each shot, written into the file
name and photo_log.csv, for adjusting the VO analysis afterwards.

Same camera behaviour as photo_capture_dualcam_GPS.py: one shot every --interval
seconds (default 2) until --shots shots (default 10), CAM1 by default, or CAM0
/ both; TNR OFF by default; no VO / displacement calculation.

GPS: a background thread keeps reading the Pixhawk's GLOBAL_POSITION_INT
(requested at --gps-hz, default 10 Hz) and keeps only the LATEST fix. Right
after each shot's frames are grabbed, that latest fix is taken, so the name
holds where the drone was at that moment (gps age is logged; normally
< 1/gps-hz s). relative height = GLOBAL_POSITION_INT.relative_alt, i.e. metres
above the HOME (arming / take-off) point, not above the ground under the drone.

ATTITUDE (new): the same thread also reads the Pixhawk's ATTITUDE message
(requested at --att-hz, default 20 Hz) and keeps the latest one:
    roll  deg, + = right wing down
    pitch deg, + = nose up
    yaw   deg 0-360, the EKF heading (compass-based, clockwise from North)
These are the BODY (airframe) angles. A gimbal camera's own angles differ:
if the gimbal reports itself through the Pixhawk (GIMBAL_DEVICE_ATTITUDE_STATUS
or MOUNT_STATUS) those are logged too, in photo_log.csv only -- passively read,
nothing is sent to the gimbal. The body angular rates (deg/s) are also logged,
so a shot taken during a fast turn can be recognised afterwards.

TIMING (no time difference between photo and GPS / attitude): at 57600 baud the
MAVLink link is almost full, so messages arrive in bursts 50-150 ms after the
Pixhawk produced them -- "the latest received value" belonged to an EARLIER
moment than the shot. So every ATTITUDE / GLOBAL_POSITION_INT is kept with its
Pixhawk time stamp (time_boot_ms); each camera's grab time is mapped onto the
Pixhawk clock (offset = minimum receive delay over the last 20 s, so congestion
does not shift it), the program waits (<= 0.35 s) for the first sample AFTER the
shot, and interpolates between the samples just before and just after it.
Console / photo_log.csv: att_dt / gps_dt = 0 ms and att_interp / gps_interp = 1
when interpolated; shot_time_boot_ms = the shot time on the Pixhawk clock.
--camera-latency-ms (default 0, uncalibrated) moves the shot time earlier to
allow for the camera pipeline delay before cap.read() returns.

Startup: connects to the Pixhawk and waits up to --gps-wait-s (default 30) for
a first GPS fix. No Pixhawk or no fix -> it stops, unless --allow-nogps is
given (then files are named ..._nogps). An attitude message normally arrives
within a second of connecting; if none arrives, names get _noatt.

Output: photo_obtained/<yyyymmdd_hhmmss>_photo_dualcam_GPS_ATT_cam<1|0|both>/
    PHOTO_<yyyymmddhhmmss>_<nn>_cam<0|1>_<lat>_<lon>_<relalt>m_R<roll>_P<pitch>_Y<yaw>_GR<groll>_GP<gpitch>_GY<gyaw>.png
        e.g. PHOTO_20261204101530_01_cam1_25.0874717_121.6001959_60.25m_R+1.2_P-3.4_Y123.4_GR-1.2_GP+3.4_GY+0.0.png
        (the first fields are exactly as in photo_capture_dualcam_GPS.py, so
         existing parsers that read shot/lat/lon/height by position still work)
        R/P/Y    = BODY (airframe) roll / pitch / yaw
        GR/GP/GY = GIMBAL roll / pitch / yaw as the Pixhawk reports it
                   (GIMBAL_DEVICE_ATTITUDE_STATUS, or MOUNT_STATUS). There is only
                   one gimbal, so EVERY camera's name gets the same gimbal angles --
                   the analysis decides which camera actually sits on the gimbal.
    ..._nogps_...     no GPS fix has been received yet (only with --allow-nogps)
    ..._stale_...     the latest GPS fix is older than 2 s (link problem)
    ..._noatt.png     no ATTITUDE message received yet
    ..._attstale_...  the attitude is more than 0.5 s away from the shot time
    ..._nogim.png     the Pixhawk reports no gimbal attitude
    ..._gimstale.png  the gimbal attitude is more than 0.5 s away from the shot time
    ..._glimR / _glimP / _glimRP  the gimbal ROLL / PITCH / both are AT their
                      MNT1_* limit (within 0.3 deg): the gimbal could not
                      compensate any further, so the camera is tilted by
                      body + gimbal != 0. The limits are read from the Pixhawk
                      (MNT1_ROLL_MIN/MAX, MNT1_PITCH_MIN/MAX) at startup and
                      written to run_args.txt; photo_log.csv: gimbal_at_limit.
                      Only correct if those parameters match what the gimbal can
                      physically reach.
    photo_log.csv     one row per photo: shot, cam, time, file, dt_s,
                      gps_fresh, lat, lon, alt_msl_m, rel_alt_m, gps_age_s,
                      heading_deg, fix_type, satellites,
                      roll_deg, pitch_deg, yaw_deg, att_age_s,
                      rollspeed_dps, pitchspeed_dps, yawspeed_dps, att_time_boot_ms,
                      gimbal_src, gimbal_roll_deg, gimbal_pitch_deg, gimbal_yaw_deg,
                      gimbal_age_s, gimbal_flags,
                      shot_time_boot_ms, att_interp, gps_interp, att_bracket_ms,
                      gimbal_interp, gimbal_at_limit
    run_args.txt      the exact settings of this run

THIS SCRIPT DOES NOT WRITE PARAMETERS TO THE PIXHAWK. It only requests data
streams (non-persistent; they reset when the Pixhawk reboots) and reads.

Usage (VO version):
    python3 photo_capture_dualcam_GPS_ATT_VO.py --cam 1 --calib1 calib_cam1.json --shots 300 --interval 1
    python3 photo_capture_dualcam_GPS_ATT_VO.py --cam both --calib1 calib_cam1.json --calib0 calib_cam0.json

Usage (original):
    python3 photo_capture_dualcam_GPS_ATT.py                     # 10 shots, every 2 s, CAM1
    python3 photo_capture_dualcam_GPS_ATT.py --cam both --shots 300 --interval 1
    python3 photo_capture_dualcam_GPS_ATT.py --cam 0             # use CAM0 (default CAM1)
    python3 photo_capture_dualcam_GPS_ATT.py --port /dev/ttyTHS1 --baud 57600
    python3 photo_capture_dualcam_GPS_ATT.py --att-hz 50         # faster attitude stream
    python3 photo_capture_dualcam_GPS_ATT.py --allow-nogps       # keep shooting without GPS
"""
import collections
import json
import queue
import shutil
import math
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
import numpy as np  # noqa: E402
from camera_calib import load_calib, pixels_to_rays  # noqa: E402  (calibration JSON -> undistorted rays)

GPS_STALE_S = 2.0  # older than this -> file name gets _stale, csv gps_fresh = 0
ATT_STALE_S = 0.5
GIM_LIMIT_TOL_DEG = 0.3   # gimbal angle within this of an MNT1_* limit -> "at limit"  # older than this -> file name gets _attstale


def quat_to_euler_deg(w, x, y, z):
    """(roll, pitch, yaw) in degrees from a unit quaternion (aerospace ZYX convention)."""
    roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return roll, pitch, yaw


class GpsReader:
    """Background MAVLink reader.

    Keeps the latest GPS status / gimbal attitude, and a ~10 s HISTORY of body
    attitude (ATTITUDE) and position (GLOBAL_POSITION_INT), each stamped with the
    Pixhawk's own clock (time_boot_ms).

    Why the history: at 57600 baud the link is almost full, so messages arrive in
    bursts and the RECEIVE time can lag the moment the Pixhawk produced them by
    50-150 ms. sample_at() instead maps the shot's Jetson time onto the Pixhawk
    clock and interpolates between the two samples just before and just after
    that moment, so the attitude / position belong to the shot time itself.

    Clock mapping: offset = jetson_time - pixhawk_time, taken as the MINIMUM over
    the last few seconds (the packets that arrived with the least delay), so link
    congestion does not shift it; it follows slow clock drift because the window
    slides. A Pixhawk reboot (time_boot_ms jumps back) clears the history.
    """

    HIST_S = 10.0          # how much history to keep
    OFFSET_WINDOW_S = 20.0  # window for the minimum-delay clock offset

    def __init__(self, conn):
        self._conn = conn
        self._lock = threading.Lock()
        self._pos = self._pos_t = None      # latest (lat, lon, alt_msl_m, rel_alt_m), receive time
        self._hdg = None                    # degrees, from GLOBAL_POSITION_INT.hdg
        self._fix = self._sats = None       # from GPS_RAW_INT
        self._att = self._att_t = None      # latest dict from ATTITUDE (degrees, deg/s)
        self._gim = self._gim_t = None      # dict from GIMBAL_DEVICE_ATTITUDE_STATUS / MOUNT_STATUS
        self._att_hist = collections.deque()   # (pixhawk_s, att dict)
        self._pos_hist = collections.deque()   # (pixhawk_s, (lat, lon, alt, rel_alt), hdg)
        self._gim_hist = collections.deque()   # (pixhawk_s, gimbal dict) -- GIMBAL_DEVICE only (it is time-stamped)
        self._offs = collections.deque()       # (jetson_s, jetson_s - pixhawk_s)
        self._offset = None
        self._last_tb = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name='mavlink-gps', daemon=True)
        self._thread.start()

    def _clock(self, now, tb):
        """Update the Pixhawk->Jetson clock mapping with one stamped message (lock held)."""
        if self._last_tb is not None and tb < self._last_tb - 1.0:   # Pixhawk rebooted
            self._att_hist.clear(); self._pos_hist.clear(); self._gim_hist.clear()
            self._offs.clear(); self._offset = None
        self._last_tb = tb if self._last_tb is None else max(self._last_tb, tb)
        d = now - tb
        self._offs.append((now, d))
        while self._offs and self._offs[0][0] < now - self.OFFSET_WINDOW_S:
            self._offs.popleft()
        self._offset = min(x[1] for x in self._offs)

    def _run(self):
        types = ['GLOBAL_POSITION_INT', 'GPS_RAW_INT', 'ATTITUDE', 'GIMBAL_DEVICE_ATTITUDE_STATUS', 'MOUNT_STATUS']
        while not self._stop.is_set():
            try:
                msg = self._conn.recv_match(type=types, blocking=True, timeout=0.5)
            except Exception as e:  # a transient serial error must not stop the capture
                print(f"WARNING: MAVLink read error: {e}")
                time.sleep(0.1)
                continue
            if msg is None:
                continue
            now = time.time()
            mtype = msg.get_type()
            with self._lock:
                if mtype == 'GLOBAL_POSITION_INT':
                    if msg.lat == 0 and msg.lon == 0:   # EKF has no position yet
                        continue
                    tb = msg.time_boot_ms / 1000.0
                    self._clock(now, tb)
                    self._pos = (msg.lat / 1e7, msg.lon / 1e7, msg.alt / 1000.0, msg.relative_alt / 1000.0)
                    self._pos_t = now
                    self._hdg = None if msg.hdg == 65535 else msg.hdg / 100.0
                    self._pos_hist.append((tb, self._pos, self._hdg))
                    while self._pos_hist and self._pos_hist[0][0] < tb - self.HIST_S:
                        self._pos_hist.popleft()
                elif mtype == 'GPS_RAW_INT':
                    self._fix, self._sats = msg.fix_type, msg.satellites_visible
                elif mtype == 'ATTITUDE':
                    tb = msg.time_boot_ms / 1000.0
                    self._clock(now, tb)
                    self._att = {'roll': math.degrees(msg.roll), 'pitch': math.degrees(msg.pitch),
                                 'yaw': math.degrees(msg.yaw) % 360.0,
                                 'rollspeed': math.degrees(msg.rollspeed),
                                 'pitchspeed': math.degrees(msg.pitchspeed),
                                 'yawspeed': math.degrees(msg.yawspeed),
                                 'time_boot_ms': msg.time_boot_ms}
                    self._att_t = now
                    self._att_hist.append((tb, self._att))
                    while self._att_hist and self._att_hist[0][0] < tb - self.HIST_S:
                        self._att_hist.popleft()
                elif mtype == 'GIMBAL_DEVICE_ATTITUDE_STATUS':
                    r, p, y = quat_to_euler_deg(*msg.q)
                    self._gim = {'src': 'GIMBAL_DEVICE', 'roll': r, 'pitch': p, 'yaw': y, 'flags': msg.flags}
                    self._gim_t = now
                    # Sent by the autopilot itself (same time_boot_ms clock as ATTITUDE, checked
                    # 2026-12-04), so it shares the clock mapping and can be interpolated too.
                    if msg.time_boot_ms:
                        tb = msg.time_boot_ms / 1000.0
                        self._clock(now, tb)
                        self._gim_hist.append((tb, self._gim))
                        while self._gim_hist and self._gim_hist[0][0] < tb - self.HIST_S:
                            self._gim_hist.popleft()
                elif mtype == 'MOUNT_STATUS':
                    # pointing_a = pitch, pointing_b = roll, pointing_c = yaw (centidegrees)
                    self._gim = {'src': 'MOUNT_STATUS', 'roll': msg.pointing_b / 100.0,
                                 'pitch': msg.pointing_a / 100.0, 'yaw': msg.pointing_c / 100.0, 'flags': ''}
                    self._gim_t = now

    def snapshot(self):
        """Latest values (used for the startup checks)."""
        now = time.time()
        with self._lock:
            return {'pos': self._pos, 'age': None if self._pos_t is None else now - self._pos_t,
                    'hdg': self._hdg, 'fix': self._fix, 'sats': self._sats,
                    'att': self._att, 'att_age': None if self._att_t is None else now - self._att_t,
                    'gim': self._gim, 'gim_age': None if self._gim_t is None else now - self._gim_t}

    @staticmethod
    def _bracket(hist, t):
        """(sample_before, sample_after) around pixhawk time t; either may be None."""
        before = after = None
        for item in reversed(hist):
            if item[0] >= t:
                after = item
            else:
                before = item
                break
        return before, after

    @staticmethod
    def _lerp_angle(a0, a1, f):
        d = ((a1 - a0 + 180.0) % 360.0) - 180.0
        return (a0 + f * d) % 360.0

    def sample_at(self, t_shot, wait_s=0.5):
        """State AT jetson time t_shot: attitude and position interpolated between the
        Pixhawk samples just before and just after that moment.

        Waits (up to wait_s) for the first sample AFTER the shot to arrive, because of
        the link delay. Returned 'att_age' / 'age' = |attitude/position time - shot
        time| in seconds: 0.000 when interpolated, otherwise the distance to the
        nearest sample (e.g. the link stalled). 'att_interp' / 'gps_interp' say which.
        """
        deadline = time.time() + wait_s
        while True:
            with self._lock:
                offset = self._offset
                t_b = None if offset is None else t_shot - offset
                att_ok = (not self._att_hist) or (t_b is not None and self._att_hist[-1][0] >= t_b)
                pos_ok = (not self._pos_hist) or (t_b is not None and self._pos_hist[-1][0] >= t_b)
                gim_ok = (not self._gim_hist) or (t_b is not None and self._gim_hist[-1][0] >= t_b)
                if (att_ok and pos_ok and gim_ok) or time.time() >= deadline:
                    att_hist, pos_hist, gim_hist = list(self._att_hist), list(self._pos_hist), list(self._gim_hist)
                    out = {'hdg': self._hdg, 'fix': self._fix, 'sats': self._sats, 'gim': self._gim,
                           'gim_age': None if self._gim_t is None else abs(t_shot - self._gim_t)}
                    break
            time.sleep(0.003)

        out.update({'att': None, 'att_age': None, 'att_interp': False, 'att_bracket_ms': None,
                    'pos': None, 'age': None, 'gps_interp': False, 'shot_time_boot_ms': None,
                    'gim_interp': False})
        if t_b is None:
            return out
        out['shot_time_boot_ms'] = int(round(t_b * 1000))

        # ── attitude ──
        b, a = self._bracket(att_hist, t_b)
        if b and a and a[0] > b[0]:
            f = (t_b - b[0]) / (a[0] - b[0])
            att = {k: b[1][k] + f * (a[1][k] - b[1][k])
                   for k in ('roll', 'pitch', 'rollspeed', 'pitchspeed', 'yawspeed')}
            att['yaw'] = self._lerp_angle(b[1]['yaw'], a[1]['yaw'], f)
            att['time_boot_ms'] = out['shot_time_boot_ms']
            out.update(att=att, att_age=0.0, att_interp=True, att_bracket_ms=(a[0] - b[0]) * 1000)
        elif b or a:
            n = b or a
            out.update(att=dict(n[1]), att_age=abs(t_b - n[0]))

        # ── position ──
        b, a = self._bracket(pos_hist, t_b)
        if b and a and a[0] > b[0]:
            f = (t_b - b[0]) / (a[0] - b[0])
            out['pos'] = tuple(b[1][i] + f * (a[1][i] - b[1][i]) for i in range(4))
            if b[2] is not None and a[2] is not None:
                out['hdg'] = self._lerp_angle(b[2], a[2], f)
            out.update(age=0.0, gps_interp=True)
        elif b or a:
            n = b or a
            out.update(pos=n[1], hdg=n[2], age=abs(t_b - n[0]))

        # ── gimbal (GIMBAL_DEVICE is time-stamped; MOUNT_STATUS is not -> latest value) ──
        b, a = self._bracket(gim_hist, t_b)
        if b and a and a[0] > b[0]:
            f = (t_b - b[0]) / (a[0] - b[0])
            g = dict(b[1])
            g['roll'] = b[1]['roll'] + f * (a[1]['roll'] - b[1]['roll'])
            g['pitch'] = b[1]['pitch'] + f * (a[1]['pitch'] - b[1]['pitch'])
            y = self._lerp_angle(b[1]['yaw'], a[1]['yaw'], f)
            g['yaw'] = y - 360.0 if y > 180.0 else y
            out.update(gim=g, gim_age=0.0, gim_interp=True)
        elif (b or a) and out['gim'] is not None and out['gim'].get('src') == 'GIMBAL_DEVICE':
            n = b or a
            out.update(gim=dict(n[1]), gim_age=abs(t_b - n[0]))
        return out

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=2.0)


def connect_pixhawk(port, baud, gps_hz, att_hz):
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
    # ATTITUDE fast enough that the angles in each name are at most ~1/att_hz s old.
    conn.mav.command_long_send(conn.target_system, conn.target_component,
                               mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                               mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE,
                               int(1e6 / att_hz), 0, 0, 0, 0, 0)
    return conn


def read_mount_limits(conn, timeout_s=2.0):
    """Read MNT1_ROLL_MIN/MAX and MNT1_PITCH_MIN/MAX from the Pixhawk (read-only).
    Must run BEFORE GpsReader starts (it would swallow the PARAM_VALUE replies).
    Returns {'roll': (min, max), 'pitch': (min, max)}; an axis is missing if not readable."""
    names = ['MNT1_ROLL_MIN', 'MNT1_ROLL_MAX', 'MNT1_PITCH_MIN', 'MNT1_PITCH_MAX']
    got = {}
    for n in names:
        for _ in range(3):
            conn.mav.param_request_read_send(conn.target_system, conn.target_component, n.encode(), -1)
            t_end = time.time() + timeout_s
            while time.time() < t_end:
                m = conn.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.5)
                if m is not None and m.param_id.strip('\x00') == n:
                    got[n] = float(m.param_value)
                    break
            if n in got:
                break
    lim = {}
    if 'MNT1_ROLL_MIN' in got and 'MNT1_ROLL_MAX' in got:
        lim['roll'] = (got['MNT1_ROLL_MIN'], got['MNT1_ROLL_MAX'])
    if 'MNT1_PITCH_MIN' in got and 'MNT1_PITCH_MAX' in got:
        lim['pitch'] = (got['MNT1_PITCH_MIN'], got['MNT1_PITCH_MAX'])
    return lim


def gimbal_limit_flag(gim, limits):
    """'R', 'P', 'RP' or '' -- which gimbal axes sit at (or beyond) their MNT1_* limit."""
    if not gim or not limits:
        return ''
    flag = ''
    for axis, key in (('R', 'roll'), ('P', 'pitch')):
        if key in limits and gim.get(key) is not None:
            lo, hi = limits[key]
            if gim[key] <= lo + GIM_LIMIT_TOL_DEG or gim[key] >= hi - GIM_LIMIT_TOL_DEG:
                flag += axis
    return flag


def gps_name_part(s):
    """File-name suffix for one GPS snapshot, and whether it is fresh."""
    pos, age = s['pos'], s['age']
    if pos is None:
        return 'nogps', False
    part = f"{pos[0]:.7f}_{pos[1]:.7f}_{pos[3]:.2f}m"
    fresh = age <= GPS_STALE_S
    return (part if fresh else part + '_stale'), fresh


def _a1(v, signed=True):
    """Angle with 1 decimal for file names; never '-0.0' (rounds first, then +0.0 drops the sign of zero)."""
    v = round(v, 1) + 0.0
    if not signed:                      # 0-360 heading: 359.97 -> 0.0, not 360.0
        v = (v % 360.0) + 0.0
    return f"{v:+.1f}" if signed else f"{v:.1f}"


def att_name_part(s):
    """File-name suffix for the body attitude: R<roll>_P<pitch>_Y<yaw> (degrees), and whether it is fresh."""
    att, age = s.get('att'), s.get('att_age')
    if att is None:
        return 'noatt', False
    part = f"R{_a1(att['roll'])}_P{_a1(att['pitch'])}_Y{_a1(att['yaw'] % 360.0, signed=False)}"
    fresh = age is not None and abs(age) <= ATT_STALE_S
    return (part if fresh else part + '_attstale'), fresh


def gim_name_part(s, limits=None):
    """File-name suffix for the gimbal attitude: GR<roll>_GP<pitch>_GY<yaw> (degrees), and whether it is fresh."""
    gim, age = s.get('gim'), s.get('gim_age')
    if gim is None:
        return 'nogim', False
    part = f"GR{_a1(gim['roll'])}_GP{_a1(gim['pitch'])}_GY{_a1(gim['yaw'])}"
    fresh = age is not None and abs(age) <= ATT_STALE_S
    if not fresh:
        part += '_gimstale'
    flag = gimbal_limit_flag(gim, limits)
    if flag:
        part += '_glim' + flag
    return part, fresh


def fmt(v, spec):
    return '' if v is None or v == '' else format(v, spec)


# ── live VO with calibrated lenses ─────────────────────────────────────────

def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def camera_rotation(att, gim, mode, mount_yaw_deg):
    """Camera (image-up = forward, right, down) -> NED rotation for one shot.
    att / gim: dicts in DEGREES (roll, pitch, yaw) as logged; ArduPilot convention
    Rz(yaw) Ry(pitch) Rx(roll), same as vo_flight_capture_fix2.pixels_to_ground."""
    r = math.radians
    roll, pitch = (0.0, 0.0) if mode == 'none' else (att['roll'], att['pitch'])
    R = _rz(r(att['yaw'])) @ _ry(r(pitch)) @ _rx(r(roll))
    if mode == 'body_gimbal' and gim:
        R = R @ _rz(r(gim['yaw'])) @ _ry(r(gim['pitch'])) @ _rx(r(gim['roll']))
    return R @ _rz(r(mount_yaw_deg))


def rays_to_ground(rays, R, h, max_tan):
    """rays (N,3) [x right, y down, 1] -> ground (N,2) (north, east) metres from the nadir, valid mask."""
    x, y = rays[:, 0], rays[:, 1]
    valid = np.hypot(x, y) <= max_tan
    ned = R @ np.vstack([-y, x, np.ones_like(x)])          # body FRD: forward = image-up
    valid &= ned[2] / np.linalg.norm(ned, axis=0) > 0.2    # ray must point clearly down
    with np.errstate(divide='ignore', invalid='ignore'):
        g = (h * ned[:2] / ned[2]).T
    g[~valid] = 0.0
    return g, valid


def ne_from_latlon(a, b):
    """(north, east) metres from position a to b; a, b = (lat, lon, ...)."""
    lat = math.radians((a[0] + b[0]) / 2)
    return np.array([(b[0] - a[0]) * 111320.0, (b[1] - a[1]) * 111320.0 * math.cos(lat)])


VO_FIELDS = ['shot', 'cam', 'file', 'prev_file', 'dt_s', 'tilt_mode', 'h_m', 'matches', 'inliers', 'vo_ok',
             'reason', 'vo_north_m', 'vo_east_m', 'vo_step_m', 'gps_north_m', 'gps_east_m', 'gps_step_m',
             'step_err_m', 'vo_cum_north_m', 'vo_cum_east_m', 'gps_cum_north_m', 'gps_cum_east_m',
             'fit_scale', 'fit_rot_deg', 'proc_ms']


class LiveVO(threading.Thread):
    """Background VO: one queue item per saved photo of a calibrated camera."""

    def __init__(self, calibs, tilt, mount_yaw, ground_offset_m, n_features, max_ray_deg, min_inliers, csv_path):
        super().__init__(name='live-vo', daemon=True)
        self.calibs, self.tilt, self.mount_yaw = calibs, tilt, mount_yaw
        self.ground_offset_m, self.min_inliers = ground_offset_m, min_inliers
        self.max_tan = math.tan(math.radians(max_ray_deg))
        self.q = queue.Queue(maxsize=8)
        self.clahe = cv2.createCLAHE(2.0, (8, 8))
        self.sift = cv2.SIFT_create(nfeatures=n_features)
        self.bf = cv2.BFMatcher(cv2.NORM_L2)
        self.prev = {}                                   # sid -> previous frame data
        self.start_pos = {}                              # sid -> GPS position of its first VO frame
        self.cum = {sid: np.zeros(2) for sid in calibs}
        self.stats = {sid: {'ok': 0, 'fail': 0, 'dropped': 0, 'err': [], 'vo_len': 0.0, 'gps_len': 0.0}
                      for sid in calibs}
        self.fcsv = open(csv_path, 'w', newline='')
        self.w = csv.writer(self.fcsv)
        self.w.writerow(VO_FIELDS)

    def submit(self, sid, shot, fname, gray, state, t_shot):
        if sid not in self.calibs:
            return
        try:
            self.q.put_nowait((sid, shot, fname, gray, state, t_shot))
        except queue.Full:                               # VO is behind: skip it for VO, never block capture
            self.stats[sid]['dropped'] += 1

    def finish(self, timeout_s=120.0):
        try:
            self.q.put(None, timeout=timeout_s)
        except queue.Full:
            pass
        self.join(timeout=timeout_s)
        self.fcsv.close()

    def run(self):
        while True:
            item = self.q.get()
            if item is None:
                break
            try:
                self._process(*item)
            except Exception as e:                       # one bad frame must not stop VO
                print(f"WARNING: VO error on {item[2]}: {e}")

    def _row(self, **kv):
        self.w.writerow([kv.get(k, '') for k in VO_FIELDS])
        self.fcsv.flush()

    def _process(self, sid, shot, fname, gray, state, t_shot):
        t0 = time.time()
        cal = self.calibs[sid]
        kp, des = self.sift.detectAndCompute(self.clahe.apply(gray), None)
        pts = np.float32([k.pt for k in kp]) if kp else np.zeros((0, 2), np.float32)
        pos, att = state.get('pos'), state.get('att')
        cur = {'shot': shot, 'file': fname, 't': t_shot, 'pts': pts, 'des': des,
               'rays': pixels_to_rays(pts, cal) if len(pts) else np.zeros((0, 3)),
               'pos': pos, 'att': att, 'gim': state.get('gim')}
        prev = self.prev.get(sid)
        self.prev[sid] = cur
        if pos is not None and sid not in self.start_pos:
            self.start_pos[sid] = pos
        if prev is None:
            self._row(shot=shot, cam=sid, file=fname, vo_ok=0, reason='first frame', tilt_mode=self.tilt[sid],
                      proc_ms=f"{(time.time() - t0) * 1000:.0f}")
            return
        base = dict(shot=shot, cam=sid, file=fname, prev_file=prev['file'], dt_s=f"{t_shot - prev['t']:.2f}",
                    tilt_mode=self.tilt[sid])
        gps_step = None
        if pos is not None and prev['pos'] is not None:
            gps_step = ne_from_latlon(prev['pos'], pos)
            base.update(gps_north_m=f"{gps_step[0]:.3f}", gps_east_m=f"{gps_step[1]:.3f}",
                        gps_step_m=f"{np.linalg.norm(gps_step):.3f}")
        if pos is not None and sid in self.start_pos:
            gc = ne_from_latlon(self.start_pos[sid], pos)
            base.update(gps_cum_north_m=f"{gc[0]:.2f}", gps_cum_east_m=f"{gc[1]:.2f}")

        def fail(reason, **extra):
            self.stats[sid]['fail'] += 1
            self._row(**base, **extra, vo_ok=0, reason=reason, proc_ms=f"{(time.time() - t0) * 1000:.0f}")
            print(f"   VO cam{sid} shot {shot}: FAILED ({reason})")

        if pos is None or prev['pos'] is None:
            return fail('no relative altitude (no GPS position)')
        if att is None or prev['att'] is None:
            return fail('no attitude')
        if des is None or prev['des'] is None or len(pts) < 8 or len(prev['pts']) < 8:
            return fail('too few features')
        good = [m for m, n in (x for x in self.bf.knnMatch(prev['des'], des, k=2) if len(x) == 2)
                if m.distance < 0.75 * n.distance]
        if len(good) < self.min_inliers:
            return fail(f'only {len(good)} matches', matches=len(good))
        ia = np.array([m.queryIdx for m in good]); ib = np.array([m.trainIdx for m in good])
        h_prev = max(prev['pos'][3] + self.ground_offset_m, 0.5)
        h_cur = max(pos[3] + self.ground_offset_m, 0.5)
        ga, va = rays_to_ground(prev['rays'][ia], camera_rotation(prev['att'], prev['gim'], self.tilt[sid],
                                                                  self.mount_yaw[sid]), h_prev, self.max_tan)
        gb, vb = rays_to_ground(cur['rays'][ib], camera_rotation(att, cur['gim'], self.tilt[sid],
                                                                 self.mount_yaw[sid]), h_cur, self.max_tan)
        ok = va & vb
        if ok.sum() < self.min_inliers:
            return fail(f'only {int(ok.sum())} usable rays', matches=len(good))
        thr = 3.0 * (h_prev + h_cur) / 2 / cal['K'][0, 0]          # ~3 px on the ground, in metres
        A, inl = cv2.estimateAffinePartial2D(ga[ok].astype(np.float32), gb[ok].astype(np.float32),
                                             method=cv2.RANSAC, ransacReprojThreshold=thr, maxIters=5000)
        n_inl = 0 if inl is None else int(inl.sum())
        if A is None or n_inl < self.min_inliers:
            return fail(f'only {n_inl} RANSAC inliers', matches=len(good), inliers=n_inl)
        # static ground point P: g_cur = g_prev - step  ->  the prev nadir (0,0) lands at -step
        step = -A[:, 2].astype(np.float64)
        scale = math.hypot(A[0, 0], A[1, 0])
        rot = math.degrees(math.atan2(A[1, 0], A[0, 0]))
        self.cum[sid] += step
        st = self.stats[sid]
        st['ok'] += 1
        st['vo_len'] += float(np.linalg.norm(step))
        err = ''
        if gps_step is not None:
            e = float(np.linalg.norm(step - gps_step))
            st['err'].append(e); st['gps_len'] += float(np.linalg.norm(gps_step)); err = f"{e:.3f}"
        self._row(**base, h_m=f"{h_cur:.2f}", matches=len(good), inliers=n_inl, vo_ok=1,
                  vo_north_m=f"{step[0]:.3f}", vo_east_m=f"{step[1]:.3f}", vo_step_m=f"{np.linalg.norm(step):.3f}",
                  step_err_m=err, vo_cum_north_m=f"{self.cum[sid][0]:.2f}", vo_cum_east_m=f"{self.cum[sid][1]:.2f}",
                  fit_scale=f"{scale:.4f}", fit_rot_deg=f"{rot:.2f}", proc_ms=f"{(time.time() - t0) * 1000:.0f}")
        gtxt = '' if gps_step is None else f"  GPS {np.linalg.norm(gps_step):.2f} m  err {err} m"
        print(f"   VO cam{sid} shot {shot}: step {np.linalg.norm(step):.2f} m (N {step[0]:+.2f}, E {step[1]:+.2f})"
              f"{gtxt}  inliers {n_inl}")

    def summary(self):
        for sid, st in self.stats.items():
            line = f"VO cam{sid}: {st['ok']} steps OK, {st['fail']} failed, {st['dropped']} skipped (VO busy)"
            if st['err']:
                line += (f"; step error vs GPS median {np.median(st['err']):.2f} m;"
                         f" path VO {st['vo_len']:.1f} m vs GPS {st['gps_len']:.1f} m")
            print(line)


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
    gps.add_argument('--att-hz', type=float, default=20.0,
                     help='ATTITUDE (roll/pitch/yaw) rate requested from the Pixhawk (default 20)')
    gps.add_argument('--gps-wait-s', type=float, default=30.0,
                     help='seconds to wait for the first GPS fix before giving up (default 30)')
    gps.add_argument('--camera-latency-ms', type=float, default=0.0,
                     help='how long before cap.read() returns the frame was really exposed; the shot '
                          'time used for the GPS/attitude interpolation is (read time - this). '
                          'Uncalibrated (default 0)')
    vog = ap.add_argument_group('live VO (only cameras with a calibration file)')
    vog.add_argument('--calib0', default=None, help='calibration JSON (camera_calib.py) for CAM0 -> VO on CAM0')
    vog.add_argument('--calib1', default=None, help='calibration JSON (camera_calib.py) for CAM1 -> VO on CAM1')
    vog.add_argument('--tilt0', choices=['none', 'body', 'body_gimbal'], default='body',
                     help='attitude for the CAM0 ground projection (default body: hard-mounted camera)')
    vog.add_argument('--tilt1', choices=['none', 'body', 'body_gimbal'], default='body',
                     help='attitude for the CAM1 ground projection (default body: hard-mounted; '
                          'use none when CAM1 is on a gimbal that keeps it level)')
    vog.add_argument('--mount-yaw0', type=float, default=0.0, help='CAM0 image-up vs nose, degrees (default 0)')
    vog.add_argument('--mount-yaw1', type=float, default=0.0, help='CAM1 image-up vs nose, degrees (default 0)')
    vog.add_argument('--ground-offset-m', type=float, default=0.3,
                     help='camera height above the ground at the take-off point, added to relative altitude (default 0.3)')
    vog.add_argument('--vo-features', type=int, default=2000, help='SIFT features per image (default 2000)')
    vog.add_argument('--vo-max-ray-deg', type=float, default=70.0,
                     help='ignore features more than this far off the optical axis (default 70; fisheye edges)')
    vog.add_argument('--vo-min-inliers', type=int, default=20, help='minimum matches / inliers for a VO step (default 20)')
    gps.add_argument('--allow-nogps', action='store_true',
                     help='keep shooting even without Pixhawk / GPS fix (files named ..._nogps)')
    args = ap.parse_args()
    if args.tnr_strength is not None and not -1.0 <= args.tnr_strength <= 1.0:
        ap.error(f"--tnr-strength must be between -1.0 and 1.0 (got {args.tnr_strength})")
    if not 0.5 <= args.gps_hz <= 50:
        ap.error(f"--gps-hz must be 0.5..50 (got {args.gps_hz})")
    if not 1 <= args.att_hz <= 100:
        ap.error(f"--att-hz must be 1..100 (got {args.att_hz})")

    exp_lo, exp_hi = args.exposure_ms
    if not (SENSOR_EXPOSURE_MIN_MS <= exp_lo <= exp_hi <= SENSOR_EXPOSURE_MAX_MS):
        ap.error(f"--exposure-ms needs {SENSOR_EXPOSURE_MIN_MS} <= MIN <= MAX <= {SENSOR_EXPOSURE_MAX_MS}")
    exposure_range_ns = (int(round(exp_lo * 1e6)), int(round(exp_hi * 1e6)))

    calibs = {}
    for sid, path in ((0, args.calib0), (1, args.calib1)):
        if not path:
            continue
        if not os.path.isfile(path):
            ap.error(f"--calib{sid}: file not found: {path}")
        c = load_calib(path)
        if list(c.get('image_size', [IMAGE_WIDTH, IMAGE_HEIGHT])) != [IMAGE_WIDTH, IMAGE_HEIGHT]:
            ap.error(f"--calib{sid}: calibrated for {c.get('image_size')}, but photos are {IMAGE_WIDTH}x{IMAGE_HEIGHT}")
        c['path'] = os.path.abspath(path)
        calibs[sid] = c
    sensor_ids = [0, 1] if args.cam == 'both' else [int(args.cam)]
    for sid in list(calibs):
        if sid not in sensor_ids:
            print(f"NOTE: --calib{sid} given but CAM{sid} is not used (--cam {args.cam}) -- no VO for it")
            del calibs[sid]
    for sid, c in calibs.items():
        print(f"VO CAM{sid}: {c['model']} lens  fx={c['K'][0, 0]:.1f} fy={c['K'][1, 1]:.1f}  "
              f"cx={c['K'][0, 2]:.1f} cy={c['K'][1, 2]:.1f}  (calibration RMS {c.get('rms_px', '?')} px, "
              f"{os.path.basename(c['path'])})  tilt={getattr(args, f'tilt{sid}')}")
    if not calibs:
        print("NOTE: no --calib0 / --calib1 for the selected camera(s) -- photos only, no VO")
    if calibs and not args.allow_nogps:
        pass  # VO needs relative altitude + attitude from the Pixhawk; the normal startup checks cover it
    cams_txt = '+'.join(f'CAM{sid}' for sid in sensor_ids)

    # ── Pixhawk first: no point opening the cameras if there is no GPS ──
    reader = None
    mount_limits = {}
    conn = connect_pixhawk(args.port, args.baud, args.gps_hz, args.att_hz)
    if conn is None:
        if not args.allow_nogps:
            raise SystemExit("ERROR: Pixhawk not answering. Check the cable / power / --port, "
                             "or add --allow-nogps to shoot without GPS.")
        print("WARNING: no Pixhawk -- shooting WITHOUT GPS (files named ..._nogps).")
    else:
        mount_limits = read_mount_limits(conn)
        if mount_limits:
            print("Gimbal limits (MNT1_*): " + "  ".join(
                f"{k} {v[0]:+.0f}..{v[1]:+.0f} deg" for k, v in mount_limits.items()))
        else:
            print("WARNING: could not read the MNT1_* gimbal limits -- no _glim markers will be written.")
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
                  f"fix_type={s['fix']}  satellites={s['sats']}")
        # The first ATTITUDE / gimbal message can arrive a moment after the first GPS
        # position -- give them up to 3 s before reporting them as missing.
        t_end = time.time() + 3.0
        while time.time() < t_end and (reader.snapshot()['att'] is None or reader.snapshot()['gim'] is None):
            time.sleep(0.1)
        s = reader.snapshot()
        a = s['att']
        if a is None:
            print("WARNING: no ATTITUDE message from the Pixhawk yet -- photos are named ..._noatt until one arrives.")
        else:
            print(f"ATTITUDE OK: roll={a['roll']:+.1f}  pitch={a['pitch']:+.1f}  yaw={a['yaw']:.1f} deg")
        g = s['gim']
        print(f"Gimbal attitude: {'from ' + g['src'] if g else 'not reported (only body attitude will be logged)'}\n")

    base_out_dir = args.out_dir or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'photo_obtained')
    out_dir = os.path.join(base_out_dir,
                           datetime.now().strftime('%Y%m%d_%H%M%S') + f'_photo_dualcam_GPS_ATT_VO_cam{args.cam}')
    os.makedirs(out_dir, exist_ok=True)
    print(f"Photos will be saved to: {out_dir}")
    with open(os.path.join(out_dir, 'run_args.txt'), 'w') as f:
        f.write(f"command: {' '.join(sys.argv)}\n")
        for k, v in sorted(vars(args).items()):
            f.write(f"{k}: {v}\n")
        f.write(f"gimbal_limits_from_pixhawk: {mount_limits if mount_limits else 'not read'}\n")
        for sid, c in calibs.items():
            f.write(f"vo_cam{sid}: model={c['model']} fx={c['K'][0, 0]:.3f} fy={c['K'][1, 1]:.3f} "
                    f"cx={c['K'][0, 2]:.3f} cy={c['K'][1, 2]:.3f} D={[round(float(v), 6) for v in c['D']]} "
                    f"rms_px={c.get('rms_px')} source={c['path']}\n")
    for sid, c in calibs.items():
        shutil.copy2(c['path'], os.path.join(out_dir, f"calib_cam{sid}_used.json"))
    vo = None
    if calibs:
        vo = LiveVO(calibs, {0: args.tilt0, 1: args.tilt1}, {0: args.mount_yaw0, 1: args.mount_yaw1},
                    args.ground_offset_m, args.vo_features, args.vo_max_ray_deg, args.vo_min_inliers,
                    os.path.join(out_dir, 'vo_log.csv'))
        vo.start()
        print(f"Live VO on {', '.join(f'CAM{s}' for s in calibs)} -> vo_log.csv")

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
    n_stale = n_nogps = n_att_bad = n_glim = 0
    csv_path = os.path.join(out_dir, 'photo_log.csv')
    empty = {'pos': None, 'age': None, 'hdg': None, 'fix': None, 'sats': None,
             'att': None, 'att_age': None, 'gim': None, 'gim_age': None,
             'shot_time_boot_ms': None, 'att_interp': False, 'gps_interp': False, 'att_bracket_ms': None,
             'gim_interp': False}
    try:
        if args.self_check:
            for sid, cap in caps.items():
                print(f"Self-check on CAM{sid}:")
                self_check_camera(cap, args.wave_seconds)

        print(f"Capturing {args.shots} shot(s) from {cams_txt}, one every {args.interval}s, "
              f"with GPS and attitude in the file name.\n")
        with open(csv_path, 'w', newline='') as fcsv:
            w = csv.writer(fcsv)
            w.writerow(['shot', 'cam', 'time', 'file', 'dt_s', 'gps_fresh', 'lat', 'lon',
                        'alt_msl_m', 'rel_alt_m', 'gps_age_s', 'heading_deg', 'fix_type', 'satellites',
                        'roll_deg', 'pitch_deg', 'yaw_deg', 'att_age_s',
                        'rollspeed_dps', 'pitchspeed_dps', 'yawspeed_dps', 'att_time_boot_ms',
                        'gimbal_src', 'gimbal_roll_deg', 'gimbal_pitch_deg', 'gimbal_yaw_deg',
                        'gimbal_age_s', 'gimbal_flags',
                        'shot_time_boot_ms', 'att_interp', 'gps_interp', 'att_bracket_ms', 'gimbal_interp',
                        'gimbal_at_limit'])
            prev_time = None
            fails_in_row = 0
            while n_saved < args.shots:
                t0 = time.time()
                # Grab every camera first, back-to-back, then save -- keeps
                # a "both" pair as close in time as possible.
                frames, grays, t_grab = {}, {}, {}
                for sid, cap in caps.items():
                    frames[sid], grays[sid] = capture_gray(cap)
                    t_grab[sid] = time.time() - args.camera_latency_ms / 1000.0
                # GPS + attitude interpolated to each camera's own shot time (Pixhawk clock),
                # so link delay does not put the values of an earlier moment in the name.
                states = {sid: (reader.sample_at(t_grab[sid]) if reader else empty) for sid in caps}
                s = states[next(iter(caps))]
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
                att_part, att_fresh = att_name_part(s)
                pos, att, gim = s['pos'], s['att'] or {}, s['gim'] or {}

                saved_names = []
                for sid, frame in frames.items():
                    s = states[sid]
                    gps_part, fresh = gps_name_part(s)
                    att_part, att_fresh = att_name_part(s)
                    gim_part, gim_fresh = gim_name_part(s, mount_limits)
                    glim = gimbal_limit_flag(s.get('gim'), mount_limits)
                    pos, att, gim = s['pos'], s['att'] or {}, s['gim'] or {}
                    fname = (f"PHOTO_{ts.strftime('%Y%m%d%H%M%S')}_{shot:02d}_cam{sid}_{gps_part}_{att_part}"
                             f"_{gim_part}.png")
                    if cv2.imwrite(os.path.join(out_dir, fname), frame):
                        saved_names.append(fname)
                        if vo is not None:
                            vo.submit(sid, shot, fname, grays[sid], s, t_grab[sid])
                        w.writerow([shot, sid, ts.isoformat(timespec='milliseconds'), fname, f"{dt_s:.2f}",
                                    int(fresh),
                                    f"{pos[0]:.7f}" if pos else '', f"{pos[1]:.7f}" if pos else '',
                                    f"{pos[2]:.2f}" if pos else '', f"{pos[3]:.2f}" if pos else '',
                                    f"{s['age']:.3f}" if s['age'] is not None else '',
                                    f"{s['hdg']:.1f}" if s['hdg'] is not None else '',
                                    s['fix'] if s['fix'] is not None else '',
                                    s['sats'] if s['sats'] is not None else '',
                                    fmt(att.get('roll'), '.2f'), fmt(att.get('pitch'), '.2f'),
                                    fmt(att.get('yaw'), '.2f'), fmt(s['att_age'], '.3f'),
                                    fmt(att.get('rollspeed'), '.2f'), fmt(att.get('pitchspeed'), '.2f'),
                                    fmt(att.get('yawspeed'), '.2f'), att.get('time_boot_ms', ''),
                                    gim.get('src', ''), fmt(gim.get('roll'), '.2f'),
                                    fmt(gim.get('pitch'), '.2f'), fmt(gim.get('yaw'), '.2f'),
                                    fmt(s['gim_age'], '.3f'), gim.get('flags', ''),
                                    s.get('shot_time_boot_ms', '') if s.get('shot_time_boot_ms') is not None else '',
                                    int(bool(s.get('att_interp'))), int(bool(s.get('gps_interp'))),
                                    fmt(s.get('att_bracket_ms'), '.0f'), int(bool(s.get('gim_interp'))),
                                    glim])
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
                if not att_fresh:
                    n_att_bad += 1
                gps_txt = ('NO GPS' if pos is None else
                           f"rel_alt={pos[3]:.2f}m  gps_dt={s['age'] * 1000:.0f}ms" +
                           (' (interp)' if s.get('gps_interp') else '') + ('' if fresh else '  STALE!'))
                att_txt = ('NO ATT' if not att else
                           f"yawrate={att['yawspeed']:+.0f}dps  att_dt={s['att_age'] * 1000:.0f}ms" +
                           (' (interp)' if s.get('att_interp') else '') +
                           ('' if att_fresh else '  ATT STALE!'))
                gim_txt = ('NO GIMBAL' if not gim else
                           f"gim_dt={s['gim_age'] * 1000:.0f}ms" + (' (interp)' if s.get('gim_interp') else '') +
                           ('' if gim_fresh else '  GIMBAL STALE!') +
                           (f"  GIMBAL AT LIMIT ({glim})" if glim else ''))
                if glim:
                    n_glim += 1
                print(f"[{shot:2d}/{args.shots}] {'  '.join(saved_names)}  {gps_txt}  {att_txt}  {gim_txt}")

                prev_time = t0
                if n_saved < args.shots:
                    time.sleep(max(0.0, args.interval - (time.time() - t0)))
    except KeyboardInterrupt:
        print("\nStopped early by user.")
    finally:
        for c in caps.values():
            c.release()
        if vo is not None:
            print("Finishing the VO queue ...")
            vo.finish()
        if reader:
            reader.stop()

    print(f"\nDone: {n_saved}/{args.shots} shot(s) from {cams_txt} saved to {out_dir}")
    if vo is not None:
        vo.summary()
    if n_nogps or n_stale:
        print(f"WARNING: {n_nogps} shot(s) without GPS, {n_stale} shot(s) with a STALE (>{GPS_STALE_S:.0f}s) "
              f"GPS position -- see photo_log.csv")
    if n_glim:
        print(f"NOTE: {n_glim} shot(s) with the gimbal AT its MNT1_* limit (_glim in the name) -- the camera "
              f"was not level in those; camera tilt = body + gimbal angle")
    if n_att_bad:
        print(f"WARNING: {n_att_bad} shot(s) without a fresh (<{ATT_STALE_S}s) attitude -- see photo_log.csv")
    if n_save_failures:
        print(f"WARNING: {n_save_failures} photo(s) failed to save -- check disk space.")


if __name__ == '__main__':
    main()
