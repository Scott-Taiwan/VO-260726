#!/usr/bin/env python3
"""
vo_fc.py -- new short-named program set (2026-12-13), the old photo_capture_dualcam_GPS_ATT_VO_imghead*.py are kept:
    vo_core.py   VO maths (copy of vo_imghead.py)
    vo_cap.py    cameras + Pixhawk + live VO (copy of photo_capture_dualcam_GPS_ATT_VO_imghead.py)
    vo_fc.py     THIS entry point = vo_cap.py + Mission Planner display (copy of the _MP program)
                 + NEW: --vo-to-fc, the VO position sent to the flight controller as a GPS (GPS_INPUT)
    run_vo_fc.sh launcher (copy of run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh)
    sitl_vo_fc.py ArduPilot SITL test of --vo-to-fc

MISSION PLANNER DISPLAY (unchanged from the _MP program)
    VO lat/lon -> Jetson UART -> Pixhawk (only forwards it) -> telemetry radio -> Mission Planner + DualPosition.dll
    MAVLink V2_EXTENSION type 48001, red line / red dot = VO. Display only.

--vo-to-fc off|gps2|nav   (default off = exactly the old behaviour)
    The VO position of camera --mp-cam is ALSO sent to the Pixhawk as MAVLink GPS_INPUT, gps_id 1 = the Pixhawk's
    SECOND GPS. The Pixhawk must have GPS2_TYPE = 14 (MAV); the program reads it at start and warns otherwise.
    Sent at --fc-rate Hz (default 5) between the photos. A VO position is ~0.5-1.5 s old when it is sent (photo
    every 1 s + VO time); it is moved on to (now - --fc-lag-s, the 0.2 s delay ArduPilot assumes for a MAV GPS) by
    the Pixhawk's OWN displacement since the photo (GLOBAL_POSITION_INT history: the EKF is accurate over 1-2 s).
    Velocity (--fc-vel vo, default): the last VO step velocity (displacement / time between the 2 photos, i.e. the
    velocity at the middle of the step) + the Pixhawk's own velocity CHANGE since then. SITL showed both simpler
    choices fail: a smoothed VO velocity (lags ~1 s) made the position control oscillate (+-6 m) until the EKF
    failsafe; the Pixhawk's own velocity locks the EKF onto its own velocity error (drifted 7 m away from a
    correct VO position). Height = the Pixhawk's own (barometer) height of the photo; vertical velocity not sent.
    The reported accuracy (hacc) grows with the VO path length (--fc-hacc0 + --fc-hacc-per-m * path) and after
    filled steps; no new VO position for --fc-timeout-s, or no REAL VO step (filled steps do not count) for
    --fc-obs-timeout-s -> fix_type 0 (no fix): the Pixhawk then drops GPS2.
    Sending starts with the first photo on the ground (so GPS2 is present for the arming checks; in nav mode with
    fix_type 0 until navigation is on the VO, see nav), the VO origin is moved once to the take-off GPS position
    (--origin-reset-alt), as in the display.

    gps2  VO is a STANDBY GPS. The Pixhawk's own GPS selection (GPS_AUTO_SWITCH, normally 1 = use best) keeps the
          real GPS (more satellites: VO reports --fc-sats, default 6) and switches to the VO only when the real GPS
          loses its fix. Nothing on the Pixhawk is changed.
    nav   VO is THE GPS once in the air: after the take-off origin reset (Pixhawk height >= 2 m; NOT on the ground:
          20261219 it switched on the ground because the first photo counted as take-off) and --fc-nav-after good
          VO steps the
          program sets GPS_AUTO_SWITCH = 0 and GPS_PRIMARY = 1 on the Pixhawk (navigation on the VO) -- and only
          (review 20261219: GPS_AUTO_SWITCH 0 is set at the start already, see below)
          once the image-heading anchor is LOCKED (--anchor-frames horizontal steps >= --anchor-min-alt), so its
          compass samples come from an EKF still on GPS 1 (--fc-nav-before-anchor: old behaviour). When VO is
          lost (--fc-timeout-s) it sets GPS_PRIMARY = 0 again (back to the real GPS, if there is one) and STAYS on
          GPS 1 for the rest of the run (20261219: retaking the VO during the pilot's recovery made the EKF jump
          63 m); --fc-renav: take the VO again after --fc-nav-after new good steps (old behaviour). At the end both parameters get their old values back.
                Check after the flight that GPS_PRIMARY / GPS_AUTO_SWITCH are back (Mission Planner, Full Parameter List).

    Review 20261219 (review_1219/審查.md) fixes, nav mode:
      (1) nav mode sets GPS_AUTO_SWITCH 0 + GPS_PRIMARY 0 at the START (read back), not at the nav switch: GPS2
          sends a 3D fix from the ground on (ArduPilot refuses to arm without it: "PreArm: GPS 2: Bad fix"), and
          GPS_AUTO_SWITCH 1 picks the better FIX first (satellites only on a tie, never hacc), so a GPS 1 without
          a 3D fix (start-up, a drop before the heading anchor) put the Pixhawk on the VO by itself (SITL: GPS 1
          off at start-up -> EKF position from the VO). Nav = GPS_PRIMARY 1, back = GPS_PRIMARY 0; the start
          values come back at the end. GPS_PRIMARY 1 at the start (left by a run that did not end normally) is
          corrected first; if a write is not confirmed, or the two cannot be read, nothing is sent to the Pixhawk.
      (2) Requested and confirmed GPS selection are kept apart: a parameter is resent until the Pixhawk's
          PARAM_VALUE confirms it (never dropped after 10 tries), both are read back every 5 s and set again if
          they differ. Parameter retries no longer stop when GPS_INPUT fails. At the end GPS_PRIMARY 0 is
          confirmed while the VO is still sent, then GPS2 gets a last no-fix and the start values are restored
          and CONFIRMED, all before vo_cap stops reading the Pixhawk (LiveVO.finish()).
      (3) A filled step is not an observation (--fc-obs-timeout-s); an attitude > 0.5 s or a position / height
          > 1.0 s from the photo time (link stall: vo_cap then gives the nearest sample) is not used by the VO.
      (4) --fc-vmax applies to the FINAL velocity sent (it could exceed it by the Pixhawk's velocity change);
          without Pixhawk velocity history only --fc-vmax applies (it used to clamp 16 m/s down to 3 m/s).
      (5) A take-off origin from the EKF (no GPS 1 then) blocks nav and is taken again from GPS 1 when it is back.
      SITL: sitl_vo_fc.py --gps1-off-ground-s / --drop-param-s / --param GPS_PRIMARY 1 (sitl_vo_fc_review1219/).

    20261219 fixes (flight_analysis_20261219/): (1) nav never switches on on the ground (see nav above); (2) the VO
    ORIGIN (first photo, take-off) is the real GPS 1 (GPS_RAW_INT, fresh 3D fix), not GLOBAL_POSITION_INT = the EKF,
    which is the VO itself once nav is on (it was 9.8 m off); (3) the failed-step yaw bridge integrates the gyro
    (ATTITUDE body rates) instead of differencing the EKF yaw: an EKF emergency yaw reset (-47 deg) and lane
    switches (-31 / +34 deg) had gone into the VO heading as turns the drone never made. Class Gps1Gyro.

    STEP SPEED LIMIT (20261219 second LAND: three single-photo VO outliers, 5.2 / 4.1 / 7.0 m steps that were
    really 3.5 / 0.55 / 2.5 m, went in as a 7.3 m/s velocity: EKF velocity test ratio 0.65 -> 2.08 -> failsafe LAND).
    The velocity sent with --fc-vel vo is limited to --fc-vlim + --fc-vlim-rel * |v| m/s around the Pixhawk's own
    velocity at the middle of the VO step (that difference IS the EKF velocity innovation which trips the failsafe)
    and to --fc-vmax; the reported speed accuracy grows by the part cut off. Only the velocity: the position stays
    the VO's, so a correct VO still pulls a wrong EKF back (position, and the velocity by up to the limit per
    send). Not a step REPLACEMENT: tried offline on the 20261219 log, replacing steps by a prediction from the
    Pixhawk velocity replaced 19 steps and added up a 40 m offset. vo_fc_log.csv: vo_vn / vo_ve (before the limit),
    vlim (m/s cut off).
    SITL (sitl_vo_fc_20261219/): 3 outliers of 6 m injected on the VO-only leg: --fc-vlim 0 -> EKF failsafe LAND at
    the 2nd; limit on -> no LAND, route flown (18 m off: the outliers stay in the VO); normal VO: limited 0 times.

    SITL (sitl_vo_fc_20261213/): 13A route flown on the VO alone (GPS 1 off) at 1.5 m/s with the recorded 13A
    VO error: EKF - true RMS 1.3 m, max 2.6 m; VO lost -> GPS 1 in 2.5 s; VO and GPS lost -> LAND in 9.7 s.

    Pixhawk set-up for both modes: GPS2_TYPE 14, EK3_SRC1_POSXY 3, EK3_SRC1_VELXY 3, EK3_SRC1_POSZ 1 (baro);
    reboot after GPS2_TYPE. Without a real GPS a VO loss = no position: keep FS_EKF_ACTION (1 = land) set.
    Test it first in SITL: python3 sitl_vo_fc.py --help

Extra options (all other options: see vo_cap.py; `--help` lists them too):
  --mp-cam 0|1        camera whose VO is shown / sent (default 1; it needs --calib0 / --calib1)
  --mp-gcs N          MAVLink system ID of Mission Planner (default 255; 0 = all)
  --mp-period-s S     display repeat period (default 0.5)
  --mp-hold-s S       display: stop after this long without a new VO position (default 10)
  --mp-test S         no cameras: for S seconds send the Pixhawk position moved 5 m north (display ground test)
  --vo-to-fc MODE     off | gps2 | nav (default off), see above
  --fc-rate HZ        GPS_INPUT rate (default 5)
  --fc-lag-s S        position time = now - S (default 0.2 = ArduPilot's delay for a MAV GPS, GPS2_DELAY_MS 0)
  --fc-timeout-s S    no new VO position for S s -> no fix (default 2.5)
  --fc-obs-timeout-s S  no real VO step (filled steps do not count) for S s -> no fix (default 4.0)
  --fc-hacc0 M        accuracy at the origin (default 1.0 m)
  --fc-hacc-per-m K   accuracy growth per metre of VO path (default 0.02 = 2 %)
  --fc-hacc-fill M    accuracy added per filled (failed) step in a row (default 2.0 m)
  --fc-sats N         satellites reported (default 6 in both modes: fewer than a real GPS, so that before the
                      nav switch GPS_AUTO_SWITCH 1 never picks the VO, e.g. on the ground)
  --fc-nav-after N    nav: good VO steps after take-off before switching (default 5)
  --fc-renav          nav: after a VO loss take the VO again (default: GPS 1 for the rest of the run)
  --fc-nav-before-anchor  nav: do not wait for the heading anchor lock (old behaviour; the anchor then samples an
                      EKF yaw that the VO velocity already pulls)
  --fc-vel MODE       velocity in GPS_INPUT: vo (default, see above) | ekf (the Pixhawk's own: drifts, SITL test
                      only) | none (not sent: then set EK3_SRC1_VELXY 0, or the EKF fuses a zero velocity)
  --fc-sacc M         speed accuracy reported with --fc-vel vo (default 1.0 m/s; VO steps zig-zag ~0.5 m)
  --fc-vlim V         step speed limit (see STEP SPEED LIMIT above): the VO step velocity sent is at most
  --fc-vlim-rel K       V + K * |Pixhawk velocity| m/s away from the Pixhawk's own velocity (default 3.0 + 0.3 *
                        speed; 0 = off)
  --fc-vmax V         and never faster than V m/s (default 15; 0 = off)
"""
import argparse
import collections
import csv
import math
import struct
import sys
import threading
import time

import vo_cap as P

COMPANION_ID, MESSAGE_TYPE = 191, 48001          # fixed by DualPosition.cs
VEHICLE_ID = 1                                   # our source system = the Pixhawk's SYSID_THISMAV (the plugin drops others)
FC_COMP_ID = 197                                 # MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY: source of GPS_INPUT / PARAM_SET
EARTH_R = 6371000.0
GPS_EPOCH, LEAP_S = 315964800, 18                # unix time of 1980-01-06, GPS - UTC seconds


def dpm_payload(lat, lon):
    """DualPosition packet: 'DPM', version 1, int32 lat*1e7, int32 lon*1e7 (little endian), zero padded to 249."""
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):      # also rejects NaN
        raise ValueError(f"bad coordinates {lat}, {lon}")
    return struct.pack('<3sBii', b'DPM', 1, round(lat * 1e7), round(lon * 1e7)).ljust(249, b'\0')


def lock_writes(conn):
    """Several threads write to the one link (display, GPS_INPUT, the program): one packet at a time."""
    if getattr(conn, '_vo_write_lock', None) is None:
        lock, write0 = threading.Lock(), conn.write

        def write(buf):
            with lock:
                return write0(buf)
        conn.write, conn._vo_write_lock = write, lock
    return conn


class MpSender(threading.Thread):
    """Sends the newest VO position to Mission Planner through the already open Pixhawk link."""

    def __init__(self, conn, gcs, period_s, hold_s):
        super().__init__(name='mp-sender', daemon=True)
        from pymavlink.dialects.v20 import ardupilotmega as mav2      # v2: trailing zeros are not transmitted
        # Fixed ID, NOT conn.target_system: that is still 0 when the first heartbeat received is one the Pixhawk
        # forwarded from Mission Planner (or a gimbal), and the plugin would then ignore every packet of the run.
        self.mav = mav2.MAVLink(lock_writes(conn), srcSystem=VEHICLE_ID, srcComponent=COMPANION_ID)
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


# ----------------------------------------------------------------------------------------------- VO -> flight controller
def read_params(conn, names, timeout_s=1.5):
    """Read parameters (blocking: only before GpsReader starts, it would swallow the replies). {name: value}"""
    got = {}
    for n in names:
        for _ in range(3):
            conn.mav.param_request_read_send(conn.target_system, conn.target_component, n.encode(), -1)
            t_end = time.time() + timeout_s
            while time.time() < t_end:
                m = conn.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.3)
                if m is not None and m.param_id.strip('\x00') == n:
                    got[n] = float(m.param_value)
                    break
            if n in got:
                break
    return got


def write_params(conn, values, timeout_s=1.5):
    """Set parameters and read the Pixhawk's PARAM_VALUE reply (blocking: only before GpsReader starts).
    {name: value the Pixhawk reported} -- a name is missing if it never answered."""
    from pymavlink.dialects.v20 import ardupilotmega as mav2
    got = {}
    for n, v in values.items():
        for _ in range(3):
            conn.mav.param_set_send(conn.target_system, conn.target_component, n.encode(), float(v),
                                    mav2.MAV_PARAM_TYPE_INT8)
            t_end = time.time() + timeout_s
            while time.time() < t_end:
                m = conn.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.3)
                if m is not None and m.param_id.strip('\x00') == n:
                    got[n] = float(m.param_value)
                    break
            if got.get(n) == float(v):
                break
    return got


NAV_RUN_PARAMS = {'GPS_AUTO_SWITCH': 0.0, 'GPS_PRIMARY': 0.0}   # nav mode from the start: GPS 1, no auto switch
PARAM_VERIFY_S = 5.0              # nav: GPS_PRIMARY / GPS_AUTO_SWITCH read back from the Pixhawk this often


class FcGpsSender(threading.Thread):
    """VO position -> Pixhawk GPS 2 (MAVLink GPS_INPUT), and in 'nav' mode the GPS_PRIMARY switching.

    update() is called once per photo with that photo's VO position; run() sends at `rate_hz`, each time the newest
    position moved on with the smoothed VO velocity to (now - lag_s).

    GPS selection (review 20261219, items 1 + 2): nav_on = what the program ASKS FOR; confirmed = what the Pixhawk
    has REPORTED (PARAM_VALUE); engaged = the Pixhawk may be navigating on GPS 2 (from the nav request until
    GPS_PRIMARY 0 is confirmed back). A request is retried until it is confirmed (never dropped), both parameters
    are read back every PARAM_VERIFY_S s and set again if they differ. nav mode runs with GPS_AUTO_SWITCH 0 from
    the start (fc_check, NAV_RUN_PARAMS): with 1 the Pixhawk took the VO by itself as soon as GPS 1 lost its 3D
    fix (SITL: GPS 1 off at start-up), and a GPS 2 without a 3D fix before nav is no way out: ArduPilot then
    refuses to arm ("PreArm: GPS 2: Bad fix"). The original values come back at the end (stop())."""

    def __init__(self, conn, mode, rate_hz=5.0, lag_s=0.2, timeout_s=2.5, hacc0=1.0, hacc_per_m=0.02,
                 hacc_fill=2.0, sats=None, nav_after=5, nav_min_alt=2.0, params0=None, log_path=None, vel='vo',
                 sacc=1.0, renav=False, wait_anchor=True, vlim_abs=3.0, vlim_rel=0.3, vmax=15.0, obs_timeout_s=4.0):
        super().__init__(name='fc-gps', daemon=True)
        from pymavlink.dialects.v20 import ardupilotmega as mav2
        self.conn = lock_writes(conn)
        self.mav = mav2.MAVLink(conn, srcSystem=conn.mav.srcSystem, srcComponent=FC_COMP_ID)
        self.m2 = mav2
        self.mode, self.period = mode, 1.0 / rate_hz
        self.lag_s, self.timeout_s = lag_s, timeout_s
        # review 20261219 item 3: filled (failed) steps keep the position moving but are not observations; after
        # obs_timeout_s without a real VO step (or origin) GPS 2 goes to no fix even while fills still arrive
        self.obs_timeout_s = obs_timeout_s
        self.t_obs = None                            # photo time of the last real observation (good step / origin)
        self.hacc0, self.hacc_per_m, self.hacc_fill = hacc0, hacc_per_m, hacc_fill
        self.sats = sats if sats is not None else 6   # < real GPS: AUTO_SWITCH 1 keeps GPS 1 until the nav switch
        self.nav_after, self.nav_min_alt = nav_after, nav_min_alt
        # 20261219: after a VO loss the program took the VO again by itself (714 s, the pilot was bringing the drone
        # back: EKF jumped 63 m). Now, once navigation has gone back to GPS 1, it stays there (renav: old behaviour).
        self.renav, self.nav_dropped = renav, False
        # 20261219: nav started before the heading anchor was locked, so the anchor's compass samples were EKF yaws
        # already pulled by the VO velocity. Now nav waits for the anchor (taken while the EKF is on GPS 1).
        self.wait_anchor, self.anchor_ok, self.said_wait = wait_anchor, False, False
        # review 20261219 item 5: no nav while the VO origin is the EKF position (no GPS 1 3D fix at take-off)
        self.origin_ok, self.said_origin = True, False
        self.vel, self.sacc = vel, sacc
        # 20261219 second LAND: single-photo VO outliers (5.2 / 4.1 / 7.0 m steps, really 3.5 / 0.55 / 2.5 m) went
        # in as a 7.3 m/s velocity -> EKF velocity test ratio 2.08 -> EKF failsafe LAND. Step speed limit: _vlimit().
        self.vlim_abs, self.vlim_rel, self.vmax = vlim_abs, vlim_rel, vmax
        self.n_vlim = 0                              # sends whose velocity was limited
        self.vlim_step = None                        # t_mid of the last step reported as limited (print once)
        self.v_step = None                           # (vn, ve, t_mid): last VO step velocity and its time
        self.fc_hist = collections.deque()           # (receive time, lat, lon, vn, ve) from GLOBAL_POSITION_INT
        self.n_comp = self.n_nocomp = 0
        self.params0 = dict(params0 or {})          # values at start (fc_check: leftovers already corrected)
        # what "back to GPS 1" and the end of the run set
        self.restore = {'GPS_PRIMARY': self.params0.get('GPS_PRIMARY', 0),
                        'GPS_AUTO_SWITCH': self.params0.get('GPS_AUTO_SWITCH', 1)}
        self.cond = threading.Condition()
        self.stopping = self.stopped = False
        # VO state (under cond)
        self.p = None                                # (lat, lon, alt_msl, t_shot)
        self.v = (0.0, 0.0)                          # smoothed VO velocity north, east (m/s)
        self.path_m, self.n_fill_row, self.n_good, self.in_air = 0.0, 0, 0, False
        self.took_off = False                        # the take-off origin reset has happened (not the first photo)
        # flight-controller state (under plock)
        self.plock = threading.RLock()
        self.nav_on, self.lost, self.engaged = False, True, False
        self.pending = {}                            # param -> {'v': value, 't_next': s, 'tries': n, 't_warn': s}
        self.confirmed = {}                          # param -> value from PARAM_VALUE
        self.t_verify = 0.0
        self.n_sent = self.n_err = self.n_perr = self.n_switch = 0
        self.t_say = 0.0
        conn.message_hooks.append(self._hook)
        self.log = None
        if log_path:
            self.log_f = open(log_path, 'w', newline='')
            self.log = csv.writer(self.log_f)
            self.log.writerow(['t', 'lat', 'lon', 'alt', 'fix', 'hacc_m', 'vn', 've', 'age_s', 'path_m', 'nav_on',
                               'comp_n_m', 'comp_e_m', 'vo_vn', 'vo_ve', 'vlim', 'obs_age_s', 'engaged',
                               'fc_primary', 'fc_auto_switch'])

    # ---- from the VO thread
    def update(self, lat, lon, alt_msl, t_shot, rel_alt=None, good=True, filled=False, reset=False, takeoff=False,
               anchor_locked=None, origin_ok=None):
        """reset: new VO origin (first photo or take-off); takeoff: it is the take-off origin reset.
        20261219 bug: the first photo (on the ground) used to set in_air, so nav switched on BEFORE take-off after
        5 still steps. Now nav needs the take-off reset AND the Pixhawk height >= nav_min_alt at that photo.
        origin_ok: False = the VO origin is the EKF position (no GPS 1 at take-off): no nav; None = unknown."""
        with self.cond:
            if self.p is not None and not reset:
                dn = math.radians(lat - self.p[0]) * EARTH_R
                de = math.radians(lon - self.p[1]) * EARTH_R * math.cos(math.radians(lat))
                dt = t_shot - self.p[3]
                if 0.2 < dt <= 5.0:
                    vn, ve = dn / dt, de / dt
                    self.v = (0.5 * self.v[0] + 0.5 * vn, 0.5 * self.v[1] + 0.5 * ve)
                    self.v_step = (vn, ve, t_shot - dt / 2)
                else:
                    self.v_step = None
                self.path_m += math.hypot(dn, de)
            if reset:                                # new origin, accuracy starts again
                self.v, self.path_m, self.n_good, self.v_step = (0.0, 0.0), 0.0, 0, None
            if good or reset:                        # a real observation (not a fill)
                self.t_obs = t_shot
            if takeoff:
                self.took_off = True
            if anchor_locked is not None:
                self.anchor_ok = bool(anchor_locked)
            if origin_ok is not None:
                self.origin_ok = bool(origin_ok)
            if rel_alt is not None:                  # not latched: below nav_min_alt (ground, landing) -> no NEW nav
                self.in_air = self.took_off and rel_alt >= self.nav_min_alt
            self.n_fill_row = self.n_fill_row + 1 if filled else 0
            self.n_good = self.n_good + 1 if good else (self.n_good if filled else 0)
            if alt_msl is None and self.p is not None:
                alt_msl = self.p[2]
            self.p = (lat, lon, alt_msl, t_shot)
            self.cond.notify()

    def _vlimit(self, v, ref):
        """Step speed limit, relative part: at most vlim_abs + vlim_rel * |ref| m/s away from the Pixhawk's own
        velocity ref at the middle of the VO step (= the EKF velocity innovation, the quantity that trips the EKF
        failsafe). vmax is applied by _send() to the FINAL velocity. Only the velocity is limited, the position
        stays the VO's, so a correct VO still pulls the EKF (by its position, and by its velocity step by step).
        Returns (v, excess m/s, distance, limit)."""
        dn, de = v[0] - ref[0], v[1] - ref[1]
        d, lim = math.hypot(dn, de), self.vlim_abs + self.vlim_rel * math.hypot(*ref)
        if self.vlim_abs > 0 and d > lim:
            return (ref[0] + dn * lim / d, ref[1] + de * lim / d), d - lim, d, lim
        return v, 0.0, d, lim

    # ---- MAVLink receive thread (GpsReader)
    def _hook(self, _conn, msg):
        t = msg.get_type()
        if t == 'GLOBAL_POSITION_INT':
            if msg.lat == 0 and msg.lon == 0:
                return
            now = time.time()
            with self.cond:
                h = self.fc_hist
                if h and now < h[-1][0]:
                    h.clear()
                h.append((now, msg.lat / 1e7, msg.lon / 1e7, msg.vx / 100.0, msg.vy / 100.0))
                while h and h[0][0] < now - 5.0:
                    h.popleft()
        elif t == 'PARAM_VALUE':
            n = msg.param_id.strip('\x00') if isinstance(msg.param_id, str) else msg.param_id
            if n in ('GPS_PRIMARY', 'GPS_AUTO_SWITCH'):
                with self.plock:
                    self.confirmed[n] = float(msg.param_value)

    # ---- GPS selection (review 20261219 item 2: request / confirmation / retry / read-back)
    def _want(self):
        return dict(NAV_RUN_PARAMS, GPS_PRIMARY=1.0) if self.nav_on else dict(NAV_RUN_PARAMS)

    def _set_param(self, name, value, t_first):
        with self.plock:
            self.confirmed.pop(name, None)
            self.pending[name] = {'v': float(value), 't_next': t_first, 'tries': 0, 't_warn': t_first}

    def _on_gps1(self):
        """True once the Pixhawk has CONFIRMED GPS_PRIMARY 0 (GPS 1; GPS_AUTO_SWITCH is 0 all through a nav run)."""
        return self.confirmed.get('GPS_PRIMARY') == 0 and 'GPS_PRIMARY' not in self.pending

    def _params_tick(self, now):
        with self.plock:
            for n, st in list(self.pending.items()):
                if self.confirmed.get(n) == st['v']:
                    del self.pending[n]
                    print(f"   FC: {n} = {st['v']:g} confirmed by the Pixhawk"
                          + (f" (after {st['tries']} sends)" if st['tries'] > 1 else ""), flush=True)
                    continue
                if now < st['t_next']:
                    continue
                if st['tries'] >= 10 and now - st['t_warn'] >= 10.0 or st['tries'] == 10:
                    st['t_warn'] = now
                    back = not self.nav_on
                    print(f"WARNING: FC: {n} = {st['v']:g} NOT confirmed after {st['tries']} sends, still trying"
                          + (" -- the Pixhawk may STILL navigate on the VO (GPS 2): check Mission Planner, fly "
                             "manually if needed" if back else " -- navigation on the VO NOT confirmed"), flush=True)
                self.mav.param_set_send(self.conn.target_system, self.conn.target_component, n.encode(), st['v'],
                                        self.m2.MAV_PARAM_TYPE_INT8)
                st['tries'] += 1
                st['t_next'] = now + (0.5 if st['tries'] < 10 else 2.0)
            if self.engaged and not self.nav_on and self._on_gps1():
                self.engaged = False
                print(f"   FC: Pixhawk confirmed back on GPS 1 (GPS_PRIMARY {self.confirmed.get('GPS_PRIMARY', '?')}"
                      f", GPS_AUTO_SWITCH {self.confirmed.get('GPS_AUTO_SWITCH', '?')})", flush=True)
            if self.mode == 'nav' and not self.pending and now - self.t_verify >= PARAM_VERIFY_S:
                self.t_verify = now
                for n, v in self._want().items():
                    c = self.confirmed.get(n)
                    if c is not None and c != v:     # last read-back differs: changed by someone else / reboot
                        print(f"WARNING: FC: the Pixhawk has {n} = {c:g}, the program wants {v:g} (changed outside "
                              f"the program?) -> set again", flush=True)
                        if n == 'GPS_PRIMARY' and c == 1:
                            self.engaged = True      # it may be on the VO until GPS_PRIMARY 0 is confirmed
                        self._set_param(n, v, now)
                    else:
                        self.mav.param_request_read_send(self.conn.target_system, self.conn.target_component,
                                                         n.encode(), -1)

    def _nav(self, on, why, now):
        with self.plock:
            if on == self.nav_on:
                return
            self.nav_on = on
            self.n_switch += 1
            if on:
                self.engaged = True
                if self.confirmed.get('GPS_AUTO_SWITCH') != 0:   # normally already 0 since the start
                    self._set_param('GPS_AUTO_SWITCH', 0, now)
                self._set_param('GPS_PRIMARY', 1, now)
                print(f"   FC: NAV REQUEST -> VO (GPS_PRIMARY 1, waiting for the Pixhawk to confirm): {why}",
                      flush=True)
            else:
                self._set_param('GPS_PRIMARY', 0, now)
                print(f"   FC: NAV REQUEST -> GPS 1 (GPS_PRIMARY 0, waiting for the Pixhawk to confirm): {why}",
                      flush=True)
                if not self.renav:
                    self.nav_dropped = True
                    print("   FC: VO navigation stays OFF for the rest of this run (GPS 1 only; --fc-renav to allow "
                          "taking the VO again)", flush=True)

    def run(self):
        t_next = time.monotonic()
        while True:
            with self.cond:
                wait = t_next - time.monotonic()
                if wait > 0 and not self.stopping:
                    self.cond.wait(wait)
                if self.stopping:
                    return
                if time.monotonic() < t_next:            # woken by update(): send at the regular times only
                    continue
                t_next = max(t_next + self.period, time.monotonic() - self.period)
                p, v, path, nfill, ngood, in_air = self.p, self.v, self.path_m, self.n_fill_row, self.n_good, self.in_air
                hist = list(self.fc_hist)
                v_step = self.v_step
            now = time.time()
            if p is not None:
                try:
                    self._send(now, p, v, path, nfill, ngood, in_air, hist, v_step)
                except Exception as e:                   # never stop photos / VO
                    self.n_err += 1
                    if self.n_err in (1, 10, 100):
                        print(f"WARNING: FC: sending failed ({self.n_err}x): {e}")
            try:                                         # separately: a failing GPS_INPUT must not stop the retries
                self._params_tick(now)
            except Exception as e:
                self.n_perr += 1
                if self.n_perr in (1, 10, 100):
                    print(f"WARNING: FC: parameter request failed ({self.n_perr}x): {e}")

    @staticmethod
    def _at(hist, t):
        """Pixhawk (lat, lon, vn, ve) at time t, interpolated; None outside the history."""
        if len(hist) < 2 or not hist[0][0] <= t <= hist[-1][0] + 0.15:
            return None
        for i in range(1, len(hist)):
            if hist[i][0] >= t:
                a, b = hist[i - 1], hist[i]
                f = (t - a[0]) / max(1e-6, b[0] - a[0])
                return tuple(a[k] + f * (b[k] - a[k]) for k in range(1, 5))
        return hist[-1][1:]

    def _send(self, now, p, v, path, nfill, ngood, in_air, hist, v_step=None):
        lat, lon, alt, t_shot = p
        age = now - t_shot
        age_obs = math.inf if self.t_obs is None else now - self.t_obs
        lost = age > self.timeout_s or age_obs > self.obs_timeout_s
        if lost != self.lost:
            self.lost = lost
            if lost:                                 # after a loss: --fc-nav-after NEW good steps before nav again
                with self.cond:
                    if self.p is not None and self.p[3] == t_shot:
                        self.n_good = 0
                ngood = 0
                why = (f"no new position for {age:.1f} s" if age > self.timeout_s else
                       f"no real VO step for {age_obs:.1f} s (only filled steps)")
                print(f"   FC: VO LOST: {why} -> GPS2 no fix", flush=True)
            else:
                print("   FC: VO OK -> GPS2 3D fix", flush=True)
        if self.mode == 'nav':
            with self.plock:
                if lost and self.nav_on:
                    self._nav(False, f"VO lost ({age:.1f} s since the last position, {age_obs:.1f} s since the "
                                     f"last real step)", now)
                elif not lost and not self.nav_on and not self.nav_dropped and not self.stopped and in_air \
                        and ngood >= self.nav_after:
                    if not self.origin_ok:
                        if not self.said_origin:
                            self.said_origin = True
                            print("   FC: VO ready, but its origin is the EKF position (no GPS 1 3D fix at take-off):"
                                  " navigation stays on GPS 1 until the origin is taken from GPS 1", flush=True)
                    elif self.wait_anchor and not self.anchor_ok:
                        if not self.said_wait:
                            self.said_wait = True
                            print("   FC: VO ready, navigation waits for the heading anchor lock (on GPS 1 until "
                                  "then)", flush=True)
                    else:
                        self._nav(True, f"{ngood} good VO steps after take-off"
                                  + (", heading anchor locked" if self.wait_anchor else ""), now)
                engaged = self.engaged
        else:
            engaged = False
        # move the photo-time VO position on to (now - lag) by the Pixhawk's own displacement since the photo
        t_to = now - self.lag_s
        a, b = self._at(hist, t_shot), self._at(hist, t_to)
        cn = ce = 0.0
        if lost:
            pass
        elif a is not None and b is not None:
            cn = math.radians(b[0] - a[0]) * EARTH_R
            ce = math.radians(b[1] - a[1]) * EARTH_R * math.cos(math.radians(lat))
            self.n_comp += 1
        else:                                        # no Pixhawk history: VO velocity (worse, see above)
            dt = max(0.0, t_to - t_shot)
            cn, ce = v[0] * dt, v[1] * dt
            self.n_nocomp += 1
        lat_x = lat + math.degrees(cn / EARTH_R)
        lon_x = lon + math.degrees(ce / (EARTH_R * math.cos(math.radians(lat))))
        cur = self._at(hist, min(t_to, hist[-1][0])) if hist else None
        sacc = self.sacc + 0.5 * nfill
        v_vo, ex, d, lim = None, 0.0, 0.0, 0.0      # VO step velocity before the limit; limited by ex m/s
        if self.vel == 'ekf' and cur is not None:
            v = (cur[2], cur[3])
        elif self.vel == 'vo' and v_step is not None:
            mid = self._at(hist, v_step[2])
            v_vo = v_step[:2]
            if cur is not None and mid is not None:  # VO velocity at mid-step + the Pixhawk's change since
                vs, ex, d, lim = self._vlimit(v_vo, (mid[2], mid[3]))
                v = (vs[0] + cur[2] - mid[2], vs[1] + cur[3] - mid[3])
            else:                                    # no Pixhawk velocity to compare with: only vmax (below)
                v = v_vo
        # review 20261219 item 4: vmax on the FINAL velocity (before: the Pixhawk's change was added after it)
        s = math.hypot(*v)
        if self.vmax > 0 and s > self.vmax:
            ex += s - self.vmax
            v = (v[0] * self.vmax / s, v[1] * self.vmax / s)
        if ex > 0:                                   # limited: tell the EKF the velocity is that much less sure
            self.n_vlim += 1
            sacc += ex
            key = v_step[2] if v_step is not None else None
            if key is None or self.vlim_step != key:
                self.vlim_step = key
                print(f"   FC: VO velocity limited: step {math.hypot(*v_vo) if v_vo else s:.1f} m/s"
                      + (f" ({d:.1f} m/s from the Pixhawk's, limit {lim:.1f})" if lim else "")
                      + f", max {self.vmax:g} -> sent {math.hypot(*v):.1f} m/s, speed accuracy + {ex:.1f} m/s",
                      flush=True)
        hacc = min(99.0, self.hacc0 + self.hacc_per_m * path + self.hacc_fill * nfill)
        fix = 0 if lost else 3
        tg = now + LEAP_S - GPS_EPOCH
        week, week_ms = int(tg // 604800), int((tg % 604800) * 1000)
        m = self.m2
        ign = m.GPS_INPUT_IGNORE_FLAG_VEL_VERT | m.GPS_INPUT_IGNORE_FLAG_VDOP | m.GPS_INPUT_IGNORE_FLAG_VERTICAL_ACCURACY
        if self.vel == 'none':
            ign |= m.GPS_INPUT_IGNORE_FLAG_VEL_HORIZ | m.GPS_INPUT_IGNORE_FLAG_SPEED_ACCURACY
        if alt is None:
            ign |= m.GPS_INPUT_IGNORE_FLAG_ALT
        self.mav.gps_input_send(int(now * 1e6), 1, ign, week_ms, week, fix,
                                int(round(lat_x * 1e7)), int(round(lon_x * 1e7)), float(alt or 0.0),
                                max(0.7, min(9.9, hacc / 2.0)), 0.0, v[0], v[1], 0.0,
                                sacc, hacc, 0.0, self.sats if fix else 0)
        self.n_sent += 1
        if self.log:
            c = self.confirmed
            self.log.writerow([f"{now:.3f}", f"{lat_x:.8f}", f"{lon_x:.8f}", f"{alt or 0:.2f}", fix, f"{hacc:.2f}",
                               f"{v[0]:.2f}", f"{v[1]:.2f}", f"{age:.2f}", f"{path:.1f}", int(self.nav_on),
                               f"{cn:.2f}", f"{ce:.2f}", '' if v_vo is None else f"{v_vo[0]:.2f}",
                               '' if v_vo is None else f"{v_vo[1]:.2f}", f"{ex:.2f}",
                               '' if self.t_obs is None else f"{age_obs:.2f}", int(engaged),
                               fmt_g(c.get('GPS_PRIMARY')), fmt_g(c.get('GPS_AUTO_SWITCH'))])
        if now - self.t_say > 10:
            self.t_say = now
            print(f"   FC: GPS_INPUT #{self.n_sent} fix {fix} hacc {hacc:.1f} m age {age:.1f} s "
                  f"v {math.hypot(*v):.1f} m/s{'  [NAV ON VO]' if self.nav_on else ''}", flush=True)

    def stop(self, timeout_s=4.0):
        """End of the run, nav mode (review 20261219 item 2): (1) GPS_PRIMARY 0 asked for and CONFIRMED while this
        thread still sends the VO (the Pixhawk may still be on it); (2) GPS 2 sending stopped with a last no-fix;
        (3) the original GPS_PRIMARY / GPS_AUTO_SWITCH put back and CONFIRMED. The replies are read by the receive
        thread: vo_fc calls this from LiveVO.finish(), before vo_cap stops GpsReader. Safe to call twice."""
        if self.stopped:
            return
        self.stopped = True                          # no new nav request from here on
        if self.mode == 'nav' and self.is_alive():
            with self.plock:
                if self.nav_on:
                    self._nav(False, "program ending", time.time())
            t_end = time.time() + timeout_s
            while time.time() < t_end and (self.pending or self.engaged):
                time.sleep(0.1)
        with self.cond:
            self.stopping = True
            self.cond.notify()
        self.join(timeout=2.0)
        if self.mode == 'nav':
            try:                                     # GPS 2 gone: say it, do not let the Pixhawk time it out
                tg = time.time() + LEAP_S - GPS_EPOCH
                for _ in range(2):
                    self.mav.gps_input_send(int(time.time() * 1e6), 1, 0xFF, int((tg % 604800) * 1000),
                                            int(tg // 604800), 0, 0, 0, 0.0, 9.9, 9.9, 0.0, 0.0, 0.0, 9.9, 99.0,
                                            99.0, 0)
            except Exception:
                pass
            bad = {n: float(v) for n, v in self.restore.items() if self.confirmed.get(n) != float(v)}
            t_end, t_send = time.time() + timeout_s, 0.0
            while bad and time.time() < t_end:
                if time.time() - t_send >= 0.5:
                    t_send = time.time()
                    for n, val in bad.items():
                        try:
                            self.mav.param_set_send(self.conn.target_system, self.conn.target_component, n.encode(),
                                                    val, self.m2.MAV_PARAM_TYPE_INT8)
                        except Exception:
                            pass
                time.sleep(0.05)
                bad = {n: v for n, v in bad.items() if self.confirmed.get(n) != v}
            if bad:
                print("WARNING: FC: NOT confirmed at the end: " + ", ".join(f"{n} {v:g}" for n, v in bad.items())
                      + f" (Pixhawk reported {dict(self.confirmed)}) -- CHECK them in Mission Planner before the "
                        f"next flight", flush=True)
            else:
                print(f"FC: end of run: Pixhawk confirmed GPS_PRIMARY {self.restore['GPS_PRIMARY']:g}, "
                      f"GPS_AUTO_SWITCH {self.restore['GPS_AUTO_SWITCH']:g}", flush=True)
        if self.log:
            self.log_f.close()
        try:
            self.conn.message_hooks.remove(self._hook)
        except ValueError:
            pass


def fmt_g(x):
    return '' if x is None else f"{x:g}"


# ----------------------------------------------------------------------------------------------- 20261219 fixes
class Gps1Gyro:
    """Pixhawk data the VO needs INDEPENDENT of the EKF, kept by a MAVLink message hook:
      * GPS_RAW_INT = the real GPS 1 (ArduPilot always sends instance 0 there; 20261219: 22-26 satellites all
        through the nav periods, while the EKF position followed the VO). Used as the VO ORIGIN, because
        GLOBAL_POSITION_INT is the EKF and is the VO itself once nav is on (20261219: origin 9.8 m off), and as
        the REFERENCE of vo_log.csv (gps_* / step_err_m / cum_err_m) and of the error in the photo names: compared
        with the EKF, the error was meaningless during nav (20261219 shot 113 -> 114: 11.18 -> 0.49 m when the
        EKF jumped onto the VO; the true error stayed 11.1 m). gps1_at(): the sample nearest to the photo, moved
        to the photo time with its own velocity.
      * ATTITUDE body rates -> heading change by gyro integration, for the failed-step yaw bridge. The EKF yaw
        jumps on an emergency yaw reset / lane switch (20261219: -47, -31, +34 deg, the drone did not turn) and the
        old bridge (EKF yaw difference) put those jumps into the VO heading."""

    GYRO_KEEP_S, MAX_GAP_S, EDGE_S = 15.0, 0.5, 0.15
    GPS1_MAX_AGE_S = 1.5           # the GPS 1 sample used must be this close to the photo (Pixhawk clock)
    GPS1_CLOCK_TOL_S = 5.0         # GPS_RAW_INT.time_usec farther than this from the ATTITUDE clock: not boot time

    def __init__(self, conn):
        self.lock = threading.Lock()
        self.gps1 = collections.deque()              # (pixhawk s, lat, lon, v north, v east m/s), 3D fixes only
        self.t_att = None                            # latest ATTITUDE time (Pixhawk s)
        self.gps1_clock = None                       # 'fix time' or 'receive time' (said once)
        self.gyro = collections.deque()              # (pixhawk s, roll rad, pitch rad, p, q, r rad/s)
        self.conn = conn
        conn.message_hooks.append(self._hook)

    def _hook(self, _conn, msg):
        t = msg.get_type()
        if t == 'GPS_RAW_INT':
            if msg.fix_type < 3 or (msg.lat == 0 and msg.lon == 0):
                return
            with self.lock:
                if self.t_att is None:
                    return
                # ArduPilot: time_usec = time of the fix on the boot clock; anything else -> receive time
                tb = msg.time_usec / 1e6
                clock = 'fix time'
                if abs(tb - self.t_att) > self.GPS1_CLOCK_TOL_S:
                    tb, clock = self.t_att, 'receive time'
                if clock != self.gps1_clock:
                    self.gps1_clock = clock
                    print(f"   VO: GPS 1 (GPS_RAW_INT) timed by its {clock}", flush=True)
                v = 0.0 if msg.vel == 65535 else msg.vel / 100.0
                c = 0.0 if msg.cog == 65535 else math.radians(msg.cog / 100.0)
                h = self.gps1
                if h and tb < h[-1][0] - 1.0:
                    h.clear()
                if not h or tb > h[-1][0]:
                    h.append((tb, msg.lat / 1e7, msg.lon / 1e7, v * math.cos(c), v * math.sin(c)))
                while h and h[0][0] < tb - 10.0:
                    h.popleft()
        elif t == 'ATTITUDE':
            tb = msg.time_boot_ms / 1000.0
            with self.lock:
                self.t_att = tb
                g = self.gyro
                if g and tb < g[-1][0] - 1.0:          # Pixhawk rebooted
                    g.clear()
                if not g or tb > g[-1][0]:
                    g.append((tb, msg.roll, msg.pitch, msg.rollspeed, msg.pitchspeed, msg.yawspeed))
                while g and g[0][0] < tb - self.GYRO_KEEP_S:
                    g.popleft()

    def gps1_at(self, tb):
        """(lat, lon) of the real GPS 1 at Pixhawk time tb (s): the nearest 3D-fix sample within GPS1_MAX_AGE_S,
        moved by its velocity to tb. None without one."""
        if tb is None:
            return None
        with self.lock:
            h = list(self.gps1)
        if not h:
            return None
        g = min(h, key=lambda x: abs(x[0] - tb))
        dt = tb - g[0]
        if abs(dt) > self.GPS1_MAX_AGE_S:
            return None
        return (g[1] + math.degrees(g[3] * dt / EARTH_R),
                g[2] + math.degrees(g[4] * dt / (EARTH_R * math.cos(math.radians(g[1])))))

    def yaw_change(self, t0, t1):
        """Heading change (deg, clockwise) from Pixhawk time t0 to t1 (s) by integrating the Euler yaw rate
        psi_dot = (q sin(roll) + r cos(roll)) / cos(pitch). None if the gyro history does not cover [t0, t1]."""
        if t0 is None or t1 is None or t1 <= t0:
            return None
        with self.lock:
            s = [x for x in self.gyro if t0 - self.EDGE_S <= x[0] <= t1 + self.EDGE_S]
        if len(s) < 2 or s[0][0] > t0 + self.EDGE_S or s[-1][0] < t1 - self.EDGE_S:
            return None
        rate = lambda x: (x[4] * math.sin(x[1]) + x[5] * math.cos(x[1])) / max(0.2, math.cos(x[2]))
        tot = 0.0
        for a, b in zip(s, s[1:]):
            if b[0] - a[0] > self.MAX_GAP_S:
                return None
            lo, hi = max(a[0], t0), min(b[0], t1)
            if hi > lo:
                tot += 0.5 * (rate(a) + rate(b)) * (hi - lo)
        return math.degrees(tot)


VO_ATT_MAX_AGE_S = 0.5             # attitude farther than this from the photo time: not used (= vo_cap ATT_STALE_S)
VO_POS_MAX_AGE_S = 1.0             # position / height farther than this from the photo time: not used
EKF_BRIDGE_MAX_DPS = 20.0         # no gyro data: an EKF yaw change is used only up to this rate (a reset is faster)


def bridge_yaw_gyro(core, gg, out, att):
    """Replacement of ImageHeadingVO._bridge_yaw (same conditions): the heading change of a failed step from the
    GYRO (Gps1Gyro.yaw_change), not from the EKF yaw difference."""
    if (not core.fail_yaw_bridge or out.get('ok') or out.get('reason') == 'first frame' or not core.anc_s
            or att is None or core._prev_att is None):
        return
    t1, t0 = att.get('time_boot_ms'), core._prev_att.get('time_boot_ms')
    t1, t0 = (None if t1 is None else t1 / 1000.0), (None if t0 is None else t0 / 1000.0)
    d = gg.yaw_change(t0, t1)
    d_ekf = wrap180(att['yaw'] - core._prev_att['yaw'])
    if d is None:
        dt = (t1 - t0) if (t0 is not None and t1 is not None and t1 > t0) else max(core._dt, 1e-3)
        if abs(d_ekf) > EKF_BRIDGE_MAX_DPS * max(dt, 0.5):
            print(f"   VO: failed step NOT yaw-bridged: no gyro data and the EKF yaw jumped {d_ekf:+.1f} deg "
                  f"in {dt:.1f} s (EKF yaw reset / lane switch?)", flush=True)
            return
        d = d_ekf
    elif abs(d - d_ekf) > 10.0:
        print(f"   VO: yaw bridge {d:+.1f} deg from the gyro (EKF yaw changed {d_ekf:+.1f} deg: EKF yaw reset / "
              f"lane switch ignored)", flush=True)
    core.psi += d
    core.yaw_bridged_deg += d
    core.n_yaw_bridged += 1
    out['yaw_bridge_deg'] = d


def wrap180(a):
    return ((a + 180.0) % 360.0) - 180.0


def fc_check(conn, mode):
    """Read the GPS set-up of the Pixhawk (before GpsReader starts) and say what --vo-to-fc will do.
    Returns (params, ok). Review 20261219 item 1: GPS_PRIMARY 1 at the start (normally left by a nav run that did
    not end normally, with GPS_AUTO_SWITCH 0) would make the Pixhawk use the VO from the ground: it is set back to
    0 (and GPS_AUTO_SWITCH 0 -> 1). nav mode then sets NAV_RUN_PARAMS (GPS_AUTO_SWITCH 0, GPS_PRIMARY 0) for the
    run. Every write is read back; ok = False (do not send to the Pixhawk) if one fails, or in nav mode if
    GPS_PRIMARY / GPS_AUTO_SWITCH cannot be read at all. The returned params are the start values with leftovers
    corrected: what the run restores at the end."""
    names = ['GPS2_TYPE', 'GPS_AUTO_SWITCH', 'GPS_PRIMARY', 'EK3_SRC1_POSXY', 'EK3_SRC1_VELXY']
    got = read_params(conn, names)
    if 'GPS2_TYPE' not in got:                       # ArduPilot <= 4.5 names it GPS_TYPE2
        old = read_params(conn, ['GPS_TYPE2'])
        if 'GPS_TYPE2' in old:
            got['GPS2_TYPE'] = old['GPS_TYPE2']
            print("FC: (firmware <= 4.5: parameter GPS_TYPE2)")
    print("FC: Pixhawk " + ", ".join(f"{n} {got[n]:g}" if n in got else f"{n} ?" for n in names))
    if got.get('GPS2_TYPE') != 14:
        print("WARNING: FC: GPS2_TYPE (GPS_TYPE2 on firmware <= 4.5) is not 14 (MAV): the Pixhawk will IGNORE the "
              "VO GPS. Set it to 14 and reboot.")
    if got.get('GPS_AUTO_SWITCH') == 2:
        print("WARNING: FC: GPS_AUTO_SWITCH 2 (blend) would AVERAGE the VO with the real GPS. Use 1.")
    if got.get('EK3_SRC1_POSXY', 3) != 3 or got.get('EK3_SRC1_VELXY', 3) != 3:
        print("WARNING: FC: EK3_SRC1_POSXY / VELXY are not 3 (GPS): the EKF will not use any GPS position / velocity.")
    if mode == 'gps2' and got.get('GPS_AUTO_SWITCH', 1) == 0 and got.get('GPS_PRIMARY', 0) == 0:
        print("NOTE: FC: GPS_AUTO_SWITCH 0 + GPS_PRIMARY 0: the VO GPS will never be used in gps2 mode.")
    prim, auto = got.get('GPS_PRIMARY'), got.get('GPS_AUTO_SWITCH')
    if mode == 'nav' and (prim is None or auto is None):
        print("ERROR: FC: GPS_PRIMARY / GPS_AUTO_SWITCH could not be read: nav cannot confirm its GPS switching")
        return got, False
    fix = {}
    if prim not in (None, 0):
        fix['GPS_PRIMARY'] = 0
        if auto == 0:
            fix['GPS_AUTO_SWITCH'] = 1
        print(f"WARNING: FC: GPS_PRIMARY {prim:g}, GPS_AUTO_SWITCH {fmt_g(auto)} at the start -- left by a run that "
              f"did not end normally? The Pixhawk could navigate on the VO from the ground. Setting "
              + ", ".join(f"{n} {v}" for n, v in fix.items()), flush=True)
    got.update({n: float(v) for n, v in fix.items()})  # = the values the run restores at the end
    if mode == 'nav':                                  # GPS 1 and no automatic switch until nav asks for the VO
        fix = {n: v for n, v in NAV_RUN_PARAMS.items() if got.get(n) != v or n in fix}
    if fix:
        res = write_params(conn, fix)
        if any(res.get(n) != float(v) for n, v in fix.items()):
            print(f"ERROR: FC: the Pixhawk did not confirm {fix} (reported {res})", flush=True)
            return got, False
        print("FC: set and confirmed: " + ", ".join(f"{n} {res[n]:g}" for n in fix)
              + (" -- nav mode: the Pixhawk stays on GPS 1 (no automatic switch to the VO) until navigation asks "
                 "for the VO; the values above come back at the end" if mode == 'nav' else ""), flush=True)
    return got, True


# ----------------------------------------------------------------------------------------------- options / main
def parse():
    ap = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    ap.add_argument('--mp-cam', type=int, choices=[0, 1], default=1)
    ap.add_argument('--mp-gcs', type=int, default=255)
    ap.add_argument('--mp-period-s', type=float, default=0.5)
    ap.add_argument('--mp-hold-s', type=float, default=10.0)
    ap.add_argument('--mp-test', type=float, default=0.0)
    ap.add_argument('--vo-to-fc', choices=['off', 'gps2', 'nav'], default='off')
    ap.add_argument('--fc-rate', type=float, default=5.0)
    ap.add_argument('--fc-lag-s', type=float, default=0.2)
    ap.add_argument('--fc-timeout-s', type=float, default=2.5)
    ap.add_argument('--fc-obs-timeout-s', type=float, default=4.0)
    ap.add_argument('--fc-hacc0', type=float, default=1.0)
    ap.add_argument('--fc-hacc-per-m', type=float, default=0.02)
    ap.add_argument('--fc-hacc-fill', type=float, default=2.0)
    ap.add_argument('--fc-sats', type=int, default=None)
    ap.add_argument('--fc-nav-after', type=int, default=5)
    ap.add_argument('--fc-renav', action='store_true')
    ap.add_argument('--fc-nav-before-anchor', action='store_true')
    ap.add_argument('--fc-vel', choices=['ekf', 'vo', 'none'], default='vo')
    ap.add_argument('--fc-sacc', type=float, default=1.0)
    ap.add_argument('--fc-vlim', type=float, default=3.0)
    ap.add_argument('--fc-vlim-rel', type=float, default=0.3)
    ap.add_argument('--fc-vmax', type=float, default=15.0)
    a, rest = ap.parse_known_args()
    bad = [x for x in rest if x.startswith('--mp-') or x.startswith('--fc-') or x.startswith('--vo-to')]
    if bad:
        sys.exit(f"ERROR: unknown option: {bad}")
    if not 0 <= a.mp_gcs <= 255:
        sys.exit("ERROR: --mp-gcs must be 0..255")
    if not 0.2 <= a.mp_period_s <= 2.5:
        sys.exit("ERROR: --mp-period-s must be 0.2..2.5 (the plugin erases the line after 3 s)")
    if not 1 <= a.fc_rate <= 20:
        sys.exit("ERROR: --fc-rate must be 1..20 Hz")
    if not 1.2 <= a.fc_timeout_s <= 10:
        sys.exit("ERROR: --fc-timeout-s must be 1.2..10 s (photos come every ~1 s)")
    if not a.fc_timeout_s <= a.fc_obs_timeout_s <= 15:
        sys.exit("ERROR: --fc-obs-timeout-s must be --fc-timeout-s..15 s")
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
    sys.argv[1:] = rest                                # what is left belongs to vo_cap.py
    state = {'tx': None, 'fc': None, 'conn': None, 'params0': {}, 'gg': None}
    connect0, LiveVO0 = P.connect_pixhawk, P.LiveVO

    def connect(*args, **kw):
        conn = connect0(*args, **kw)
        if conn is not None:
            state['conn'] = lock_writes(conn)
            if a.vo_to_fc != 'off':
                state['params0'], ok = fc_check(conn, a.vo_to_fc)   # before GpsReader starts
                if not ok:
                    print(f"ERROR: FC: --vo-to-fc {a.vo_to_fc} switched OFF for this run: nothing is sent to the "
                          f"flight controller (photos, VO and the Mission Planner display go on)", flush=True)
                    a.vo_to_fc = 'off'
            state['tx'] = MpSender(conn, a.mp_gcs, a.mp_period_s, a.mp_hold_s)
            state['tx'].start()
            from pymavlink.dialects.v20 import ardupilotmega as mavlink2
            state['gg'] = Gps1Gyro(conn)                 # real GPS 1 (VO origin, reference) + gyro (yaw bridge)
            conn.mav.command_long_send(conn.target_system, conn.target_component,   # GPS 1 at >= 2 Hz
                                       mavlink2.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                       mavlink2.MAVLINK_MSG_ID_GPS_RAW_INT, 500000, 0, 0, 0, 0, 0)
        return conn

    class LiveVOtoMP(LiveVO0):
        def __init__(self, calibs, *args, **kw):
            super().__init__(calibs, *args, **kw)
            gg = state['gg']
            if gg is not None:                         # 20261219 fixes, see Gps1Gyro
                for core in self.core.values():
                    core._bridge_yaw = (lambda c: lambda out, att: bridge_yaw_gyro(c, gg, out, att))(core)
                print("VO: position of each photo = real GPS 1 (GPS_RAW_INT) when it has a 3D fix: VO origin and the "
                      "reference of vo_log.csv gps_* / step_err_m / cum_err_m (EKF position only without GPS 1); "
                      "failed-step yaw bridge = gyro integration (EKF yaw resets / lane switches ignored)")
            self._ref = {}                             # sid -> 'GPS 1' / 'EKF': the reference of the last photo
            self._origin_src = {}                      # sid -> 'GPS 1' / 'EKF': where the take-off origin came from
            if a.vo_to_fc == 'nav' and self.origin_reset_alt <= 0:
                print("WARNING: --vo-to-fc nav needs the take-off origin reset (--origin-reset-alt > 0): "
                      "navigation will NEVER switch to the VO")
            if a.mp_cam in calibs and state['tx'] is not None:
                print(f"Mission Planner: VO of CAM{a.mp_cam} -> system {state['tx'].mav.srcSystem} component "
                      f"{COMPANION_ID}, to GCS {a.mp_gcs} (display only)")
            else:
                print(f"WARNING: nothing will be shown in Mission Planner: CAM{a.mp_cam} has no VO "
                      f"(--calib{a.mp_cam} / --cam) or there is no Pixhawk")
            if a.vo_to_fc != 'off':
                if a.mp_cam in calibs and state['conn'] is not None:
                    out_dir = kw.get('out_dir')
                    log = None if not out_dir else f"{out_dir}/vo_fc_log.csv"
                    state['fc'] = FcGpsSender(state['conn'], a.vo_to_fc, a.fc_rate, a.fc_lag_s, a.fc_timeout_s,
                                              a.fc_hacc0, a.fc_hacc_per_m, a.fc_hacc_fill, a.fc_sats,
                                              a.fc_nav_after, params0=state['params0'], log_path=log, vel=a.fc_vel,
                                              sacc=a.fc_sacc, renav=a.fc_renav,
                                              wait_anchor=not a.fc_nav_before_anchor, vlim_abs=a.fc_vlim,
                                              vlim_rel=a.fc_vlim_rel, vmax=a.fc_vmax,
                                              obs_timeout_s=a.fc_obs_timeout_s)
                    state['fc'].start()
                    print(f"FC: VO of CAM{a.mp_cam} -> Pixhawk GPS 2 (GPS_INPUT, {a.fc_rate:g} Hz), mode "
                          f"{a.vo_to_fc}" + (f": navigation switches to the VO after take-off + {a.fc_nav_after} "
                                             f"good steps"
                                             + ("" if a.fc_nav_before_anchor else " + heading anchor lock")
                                             + ("; after a VO loss it is taken again" if a.fc_renav
                                                else "; after a VO loss GPS 1 for the rest of the run")
                                             if a.vo_to_fc == 'nav' else ": standby GPS"))
                else:
                    print(f"WARNING: --vo-to-fc {a.vo_to_fc}: nothing is sent to the flight controller (no VO on "
                          f"CAM{a.mp_cam}, or no Pixhawk)")

        def finish(self, *args, **kw):
            """vo_cap calls this BEFORE it stops GpsReader: put the Pixhawk's GPS selection back here, while the
            replies (PARAM_VALUE) can still be read (review 20261219 item 2)."""
            try:
                super().finish(*args, **kw)
            finally:
                if state['fc'] is not None:
                    state['fc'].stop()

        def _process(self, sid, shot, fname, gray, st, t_shot):
            """The photo's position (lat, lon) = the real GPS 1 at the photo time, heights unchanged (barometer):
            vo_cap.LiveVO uses it as the VO origin and as the reference of every gps_* / error column."""
            # review 20261219 item 3: vo_cap.GpsReader gives the NEAREST sample when it cannot interpolate (link
            # stall): a stale attitude / height makes a wrong step. Not used: the step fails (and is not filled
            # without a height). No age (replays): used as before.
            for k, k_age, lim in (('att', 'att_age', VO_ATT_MAX_AGE_S), ('pos', 'age', VO_POS_MAX_AGE_S)):
                age = st.get(k_age)
                if st.get(k) is not None and age is not None and abs(age) > lim:
                    print(f"   VO cam{sid} shot {shot}: {'attitude' if k == 'att' else 'position / height'} "
                          f"{abs(age):.2f} s old (> {lim:g} s): not used", flush=True)
                    st = dict(st, **{k: None})
            gg, pos = state['gg'], st.get('pos')
            ekf = pos
            if gg is not None and pos is not None:
                g = gg.gps1_at(None if st.get('shot_time_boot_ms') is None else st['shot_time_boot_ms'] / 1000.0)
                ref = 'EKF' if g is None else 'GPS 1'
                if ref != self._ref.get(sid):
                    print(f"   VO cam{sid} shot {shot}: position reference = "
                          + ("real GPS 1" if g else "EKF (no GPS 1 3D fix near the photo)"), flush=True)
                    self._ref[sid] = ref
                if g is not None:
                    st = dict(st, pos=(g[0], g[1]) + tuple(pos[2:]))
                # review 20261219 item 5: take-off origin from the EKF (no GPS 1 then) -> taken again from GPS 1 as
                # soon as it is back, as long as the Pixhawk is not (asked to be) on the VO
                fc = state['fc']
                if (g is not None and self._origin_src.get(sid) == 'EKF' and sid in self.origin_reset
                        and (fc is None or not (fc.nav_on or fc.engaged))):
                    print(f"   VO cam{sid} shot {shot}: GPS 1 is back: take-off origin taken again (it was the EKF "
                          f"position)", flush=True)
                    del self.origin_reset[sid]
            had = set(self.origin_reset), set(self.start_pos)
            super()._process(sid, shot, fname, gray, st, t_shot)
            if sid in self.origin_reset and sid not in had[0]:
                self._origin_src[sid] = self._ref.get(sid, 'EKF') if gg is not None and ekf is not None else 'EKF'
            if ekf is not None and ((sid in self.origin_reset and sid not in had[0])
                                    or (sid in self.start_pos and sid not in had[1])):
                p = st['pos']
                d = P.ne_from_latlon(ekf, p)
                print(f"   VO cam{sid} shot {shot}: VO origin = {self._ref.get(sid, 'EKF')} position"
                      + (f" (EKF position differs by {math.hypot(d[0], d[1]):.1f} m: N {d[0]:+.1f}, E {d[1]:+.1f})"
                         if p is not ekf else ""), flush=True)

        def _row(self, **kv):                          # called once per photo, with that photo's final VO result
            super()._row(**kv)
            first = not kv.get('prev_file')            # first photo: VO = GPS start point
            reset = kv.get('origin_reset') == 1          # take-off photo: VO = GPS there (new origin), even if its step failed
            filled = bool(kv.get('fill_north_m'))      # failed step moved at the recent mean velocity
            if kv.get('cam') != a.mp_cam or not kv.get('vo_lat') or not (kv.get('vo_ok') or first or reset or filled):
                return
            lat, lon = float(kv['vo_lat']), float(kv['vo_lon'])
            if state['tx'] is not None:
                state['tx'].update(lat, lon)
            if state['fc'] is not None and kv.get('t_shot') is not None:
                state['fc'].update(lat, lon, kv.get('alt_msl'), kv['t_shot'], kv.get('rel_alt'),
                                   good=bool(kv.get('vo_ok')) and not reset, filled=filled, reset=reset or first,
                                   takeoff=reset, anchor_locked=kv.get('anchor_locked'),
                                   origin_ok=(self._origin_src[a.mp_cam] == 'GPS 1')
                                   if a.mp_cam in self._origin_src else None)

    P.connect_pixhawk, P.LiveVO = connect, LiveVOtoMP
    try:
        P.main()
    finally:
        if state['fc'] is not None:
            state['fc'].stop()                         # normally already done in LiveVOtoMP.finish()
            print(f"FC: {state['fc'].n_sent} GPS_INPUT sent ({state['fc'].n_nocomp} without Pixhawk position "
                  f"history), {state['fc'].n_err} errors")
        if state['tx'] is not None:
            state['tx'].stop()
            print(f"Mission Planner: {state['tx'].n_sent} VO packets sent, {state['tx'].n_err} errors")


if __name__ == '__main__':
    main()
