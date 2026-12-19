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
    filled steps; no new VO position for --fc-timeout-s -> fix_type 0 (no fix): the Pixhawk then drops GPS2.
    Sending starts with the first photo on the ground (so GPS2 is present for the arming checks), the VO origin is
    moved once to the take-off GPS position (--origin-reset-alt), as in the display.

    gps2  VO is a STANDBY GPS. The Pixhawk's own GPS selection (GPS_AUTO_SWITCH, normally 1 = use best) keeps the
          real GPS (more satellites: VO reports --fc-sats, default 6) and switches to the VO only when the real GPS
          loses its fix. Nothing on the Pixhawk is changed.
    nav   VO is THE GPS once in the air: after the take-off origin reset (Pixhawk height >= 2 m; NOT on the ground:
          20261219 it switched on the ground because the first photo counted as take-off) and --fc-nav-after good
          VO steps the
          program sets GPS_AUTO_SWITCH = 0 and GPS_PRIMARY = 1 on the Pixhawk (navigation on the VO) -- and only
          once the image-heading anchor is LOCKED (--anchor-frames horizontal steps >= --anchor-min-alt), so its
          compass samples come from an EKF still on GPS 1 (--fc-nav-before-anchor: old behaviour). When VO is
          lost (--fc-timeout-s) it sets GPS_PRIMARY = 0 again (back to the real GPS, if there is one) and STAYS on
          GPS 1 for the rest of the run (20261219: retaking the VO during the pilot's recovery made the EKF jump
          63 m); --fc-renav: take the VO again after --fc-nav-after new good steps (old behaviour). At the end both parameters get their old values back.
          Check after the flight that GPS_PRIMARY / GPS_AUTO_SWITCH are back (Mission Planner, Full Parameter List).

    20261219 fixes (flight_analysis_20261219/): (1) nav never switches on on the ground (see nav above); (2) the VO
    ORIGIN (first photo, take-off) is the real GPS 1 (GPS_RAW_INT, fresh 3D fix), not GLOBAL_POSITION_INT = the EKF,
    which is the VO itself once nav is on (it was 9.8 m off); (3) the failed-step yaw bridge integrates the gyro
    (ATTITUDE body rates) instead of differencing the EKF yaw: an EKF emergency yaw reset (-47 deg) and lane
    switches (-31 / +34 deg) had gone into the VO heading as turns the drone never made. Class Gps1Gyro.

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


class FcGpsSender(threading.Thread):
    """VO position -> Pixhawk GPS 2 (MAVLink GPS_INPUT), and in 'nav' mode the GPS_PRIMARY switching.

    update() is called once per photo with that photo's VO position; run() sends at `rate_hz`, each time the newest
    position moved on with the smoothed VO velocity to (now - lag_s)."""

    def __init__(self, conn, mode, rate_hz=5.0, lag_s=0.2, timeout_s=2.5, hacc0=1.0, hacc_per_m=0.02,
                 hacc_fill=2.0, sats=None, nav_after=5, nav_min_alt=2.0, params0=None, log_path=None, vel='vo',
                 sacc=1.0, renav=False, wait_anchor=True):
        super().__init__(name='fc-gps', daemon=True)
        from pymavlink.dialects.v20 import ardupilotmega as mav2
        self.conn = lock_writes(conn)
        self.mav = mav2.MAVLink(conn, srcSystem=conn.mav.srcSystem, srcComponent=FC_COMP_ID)
        self.m2 = mav2
        self.mode, self.period = mode, 1.0 / rate_hz
        self.lag_s, self.timeout_s = lag_s, timeout_s
        self.hacc0, self.hacc_per_m, self.hacc_fill = hacc0, hacc_per_m, hacc_fill
        self.sats = sats if sats is not None else 6   # < real GPS: AUTO_SWITCH 1 keeps GPS 1 until the nav switch
        self.nav_after, self.nav_min_alt = nav_after, nav_min_alt
        # 20261219: after a VO loss the program took the VO again by itself (714 s, the pilot was bringing the drone
        # back: EKF jumped 63 m). Now, once navigation has gone back to GPS 1, it stays there (renav: old behaviour).
        self.renav, self.nav_dropped = renav, False
        # 20261219: nav started before the heading anchor was locked, so the anchor's compass samples were EKF yaws
        # already pulled by the VO velocity. Now nav waits for the anchor (taken while the EKF is on GPS 1).
        self.wait_anchor, self.anchor_ok, self.said_wait = wait_anchor, False, False
        self.vel, self.sacc = vel, sacc
        self.v_step = None                           # (vn, ve, t_mid): last VO step velocity and its time
        self.fc_hist = collections.deque()           # (receive time, lat, lon, vn, ve) from GLOBAL_POSITION_INT
        self.n_comp = self.n_nocomp = 0
        self.params0 = dict(params0 or {})          # values at start, put back at the end
        self.cond = threading.Condition()
        self.stopping = False
        # VO state (under cond)
        self.p = None                                # (lat, lon, alt_msl, t_shot)
        self.v = (0.0, 0.0)                          # smoothed VO velocity north, east (m/s)
        self.path_m, self.n_fill_row, self.n_good, self.in_air = 0.0, 0, 0, False
        self.took_off = False                        # the take-off origin reset has happened (not the first photo)
        # flight-controller state
        self.nav_on, self.lost = False, True
        self.pending = {}                            # param -> [value, t_last_sent, tries]
        self.confirmed = {}                          # param -> value from PARAM_VALUE
        self.n_sent = self.n_err = self.n_switch = 0
        self.t_say = 0.0
        conn.message_hooks.append(self._hook)
        self.log = None
        if log_path:
            self.log_f = open(log_path, 'w', newline='')
            self.log = csv.writer(self.log_f)
            self.log.writerow(['t', 'lat', 'lon', 'alt', 'fix', 'hacc_m', 'vn', 've', 'age_s', 'path_m', 'nav_on',
                               'comp_n_m', 'comp_e_m'])

    # ---- from the VO thread
    def update(self, lat, lon, alt_msl, t_shot, rel_alt=None, good=True, filled=False, reset=False, takeoff=False,
               anchor_locked=None):
        """reset: new VO origin (first photo or take-off); takeoff: it is the take-off origin reset.
        20261219 bug: the first photo (on the ground) used to set in_air, so nav switched on BEFORE take-off after
        5 still steps. Now nav needs the take-off reset AND the Pixhawk height >= nav_min_alt at that photo."""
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
            if takeoff:
                self.took_off = True
            if anchor_locked is not None:
                self.anchor_ok = bool(anchor_locked)
            if rel_alt is not None:                  # not latched: below nav_min_alt (ground, landing) -> no NEW nav
                self.in_air = self.took_off and rel_alt >= self.nav_min_alt
            self.n_fill_row = self.n_fill_row + 1 if filled else 0
            self.n_good = self.n_good + 1 if good else (self.n_good if filled else 0)
            if alt_msl is None and self.p is not None:
                alt_msl = self.p[2]
            self.p = (lat, lon, alt_msl, t_shot)
            self.cond.notify()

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
                self.confirmed[n] = float(msg.param_value)

    def _set_param(self, name, value):
        self.confirmed.pop(name, None)
        self.pending[name] = [float(value), 0.0, 0]

    def _params_tick(self, now):
        for n, st in list(self.pending.items()):
            if self.confirmed.get(n) == st[0]:
                del self.pending[n]
                print(f"   FC: {n} = {st[0]:g} confirmed")
            elif now - st[1] > 0.5:
                if st[2] >= 10:
                    print(f"WARNING: FC: no confirmation for {n} = {st[0]:g}")
                    del self.pending[n]
                    continue
                self.mav.param_set_send(self.conn.target_system, self.conn.target_component, n.encode(), st[0],
                                        self.m2.MAV_PARAM_TYPE_INT8)
                st[1], st[2] = now, st[2] + 1

    def _nav(self, on, why):
        if on == self.nav_on:
            return
        self.nav_on = on
        self.n_switch += 1
        if on:
            self._set_param('GPS_AUTO_SWITCH', 0)
            self._set_param('GPS_PRIMARY', 1)
        else:
            self._set_param('GPS_PRIMARY', 0)
        print(f"   FC: {'NAVIGATING ON VO (GPS_PRIMARY 1)' if on else 'back to GPS 1 (GPS_PRIMARY 0)'}: {why}",
              flush=True)
        if not on and not self.renav:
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
            if p is None:
                continue
            now = time.time()
            try:
                self._send(now, p, v, path, nfill, ngood, in_air, hist, v_step)
                self._params_tick(now)
            except Exception as e:                       # never stop photos / VO
                self.n_err += 1
                if self.n_err in (1, 10, 100):
                    print(f"WARNING: FC: sending failed ({self.n_err}x): {e}")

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
        lost = age > self.timeout_s
        if lost != self.lost:
            self.lost = lost
            if lost:                                 # after a loss: --fc-nav-after NEW good steps before nav again
                with self.cond:
                    if self.p is not None and self.p[3] == t_shot:
                        self.n_good = 0
                ngood = 0
            print(f"   FC: VO {'LOST: no new position for %.1f s -> GPS2 no fix' % age if lost else 'OK -> GPS2 3D fix'}",
                  flush=True)
        if self.mode == 'nav':
            if lost and self.nav_on:
                self._nav(False, f"no VO for {age:.1f} s")
            elif not lost and not self.nav_on and not self.nav_dropped and in_air and ngood >= self.nav_after:
                if self.wait_anchor and not self.anchor_ok:
                    if not self.said_wait:
                        self.said_wait = True
                        print("   FC: VO ready, navigation waits for the heading anchor lock (on GPS 1 until then)",
                              flush=True)
                else:
                    self._nav(True, f"{ngood} good VO steps after take-off"
                              + (", heading anchor locked" if self.wait_anchor else ""))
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
        if self.vel == 'ekf' and cur is not None:
            v = (cur[2], cur[3])
        elif self.vel == 'vo' and v_step is not None:
            mid = self._at(hist, v_step[2])
            if cur is not None and mid is not None:  # VO velocity at mid-step + the Pixhawk's change since
                v = (v_step[0] + cur[2] - mid[2], v_step[1] + cur[3] - mid[3])
            else:
                v = v_step[:2]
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
            self.log.writerow([f"{now:.3f}", f"{lat_x:.8f}", f"{lon_x:.8f}", f"{alt or 0:.2f}", fix, f"{hacc:.2f}",
                               f"{v[0]:.2f}", f"{v[1]:.2f}", f"{age:.2f}", f"{path:.1f}", int(self.nav_on),
                               f"{cn:.2f}", f"{ce:.2f}"])
        if now - self.t_say > 10:
            self.t_say = now
            print(f"   FC: GPS_INPUT #{self.n_sent} fix {fix} hacc {hacc:.1f} m age {age:.1f} s "
                  f"v {math.hypot(*v):.1f} m/s{'  [NAV ON VO]' if self.nav_on else ''}", flush=True)

    def stop(self):
        with self.cond:
            self.stopping = True
            self.cond.notify()
        self.join(timeout=2.0)
        if self.mode == 'nav' and self.n_switch:         # put the Pixhawk's GPS selection back
            back = {'GPS_PRIMARY': self.params0.get('GPS_PRIMARY', 0),
                    'GPS_AUTO_SWITCH': self.params0.get('GPS_AUTO_SWITCH', 1)}
            for _ in range(3):
                for n, val in back.items():
                    try:
                        self.mav.param_set_send(self.conn.target_system, self.conn.target_component, n.encode(),
                                                float(val), self.m2.MAV_PARAM_TYPE_INT8)
                    except Exception:
                        pass
                time.sleep(0.2)
            print(f"FC: sent GPS_PRIMARY {back['GPS_PRIMARY']:g}, GPS_AUTO_SWITCH {back['GPS_AUTO_SWITCH']:g} "
                  f"(old values) -- check them in Mission Planner")
        if self.log:
            self.log_f.close()
        try:
            self.conn.message_hooks.remove(self._hook)
        except ValueError:
            pass


# ----------------------------------------------------------------------------------------------- 20261219 fixes
class Gps1Gyro:
    """Pixhawk data the VO needs INDEPENDENT of the EKF, kept by a MAVLink message hook:
      * GPS_RAW_INT = the real GPS 1 (ArduPilot always sends instance 0 there; 20261219: 22-26 satellites all
        through the nav periods, while the EKF position followed the VO). Used as the VO ORIGIN, because
        GLOBAL_POSITION_INT is the EKF and is the VO itself once nav is on (20261219: origin 9.8 m off).
      * ATTITUDE body rates -> heading change by gyro integration, for the failed-step yaw bridge. The EKF yaw
        jumps on an emergency yaw reset / lane switch (20261219: -47, -31, +34 deg, the drone did not turn) and the
        old bridge (EKF yaw difference) put those jumps into the VO heading."""

    GYRO_KEEP_S, MAX_GAP_S, EDGE_S = 15.0, 0.5, 0.15
    GPS1_MAX_AGE_S = 1.5

    def __init__(self, conn):
        self.lock = threading.Lock()
        self.gps1 = None                             # (receive time, lat, lon, fix_type, satellites)
        self.gyro = collections.deque()              # (pixhawk s, roll rad, pitch rad, p, q, r rad/s)
        self.conn = conn
        conn.message_hooks.append(self._hook)

    def _hook(self, _conn, msg):
        t = msg.get_type()
        if t == 'GPS_RAW_INT':
            if msg.fix_type >= 3 and not (msg.lat == 0 and msg.lon == 0):
                with self.lock:
                    self.gps1 = (time.time(), msg.lat / 1e7, msg.lon / 1e7, msg.fix_type, msg.satellites_visible)
        elif t == 'ATTITUDE':
            tb = msg.time_boot_ms / 1000.0
            with self.lock:
                g = self.gyro
                if g and tb < g[-1][0] - 1.0:          # Pixhawk rebooted
                    g.clear()
                if not g or tb > g[-1][0]:
                    g.append((tb, msg.roll, msg.pitch, msg.rollspeed, msg.pitchspeed, msg.yawspeed))
                while g and g[0][0] < tb - self.GYRO_KEEP_S:
                    g.popleft()

    def gps1_now(self):
        """(lat, lon) of a fresh 3D fix of the real GPS 1, else None."""
        with self.lock:
            g = self.gps1
        if g is None or time.time() - g[0] > self.GPS1_MAX_AGE_S:
            return None
        return g[1], g[2]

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


EKF_BRIDGE_MAX_DPS = 20.0          # no gyro data: an EKF yaw change is used only up to this rate (a reset is faster)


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


class Gps1Origin(dict):
    """LiveVO.start_pos (sid -> (lat, lon, alt_msl, rel_alt) of the VO origin). Every time LiveVO sets an origin
    (first photo, take-off) the lat/lon are replaced by the real GPS 1, if it has a fresh 3D fix; the heights stay
    (barometer). Without GPS 1 the EKF position stays, as before."""

    def __init__(self, gg):
        super().__init__()
        self.gg = gg

    def __setitem__(self, sid, pos):
        g = self.gg.gps1_now() if pos is not None else None
        if g is None:
            print(f"   VO cam{sid}: origin = EKF position (no fresh GPS 1 3D fix)", flush=True)
        else:
            d = P.ne_from_latlon(pos, g)
            print(f"   VO cam{sid}: origin = real GPS 1 position (EKF position differs by "
                  f"{math.hypot(d[0], d[1]):.1f} m: N {d[0]:+.1f}, E {d[1]:+.1f})", flush=True)
            pos = (g[0], g[1]) + tuple(pos[2:])
        super().__setitem__(sid, pos)


def fc_check(conn, mode):
    """Read the GPS set-up of the Pixhawk (before GpsReader starts) and say what --vo-to-fc will do."""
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
    return got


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
    ap.add_argument('--fc-hacc0', type=float, default=1.0)
    ap.add_argument('--fc-hacc-per-m', type=float, default=0.02)
    ap.add_argument('--fc-hacc-fill', type=float, default=2.0)
    ap.add_argument('--fc-sats', type=int, default=None)
    ap.add_argument('--fc-nav-after', type=int, default=5)
    ap.add_argument('--fc-renav', action='store_true')
    ap.add_argument('--fc-nav-before-anchor', action='store_true')
    ap.add_argument('--fc-vel', choices=['ekf', 'vo', 'none'], default='vo')
    ap.add_argument('--fc-sacc', type=float, default=1.0)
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
                state['params0'] = fc_check(conn, a.vo_to_fc)   # before GpsReader starts
            state['tx'] = MpSender(conn, a.mp_gcs, a.mp_period_s, a.mp_hold_s)
            state['tx'].start()
            state['gg'] = Gps1Gyro(conn)                 # real GPS 1 (VO origin) + gyro (yaw bridge)
        return conn

    class LiveVOtoMP(LiveVO0):
        def __init__(self, calibs, *args, **kw):
            super().__init__(calibs, *args, **kw)
            gg = state['gg']
            if gg is not None:                         # 20261219 fixes, see Gps1Gyro
                self.start_pos = Gps1Origin(gg)
                for core in self.core.values():
                    core._bridge_yaw = (lambda c: lambda out, att: bridge_yaw_gyro(c, gg, out, att))(core)
                print("VO: origin = real GPS 1 (GPS_RAW_INT) when it has a 3D fix; failed-step yaw bridge = gyro "
                      "integration (EKF yaw resets / lane switches ignored)")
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
                                              wait_anchor=not a.fc_nav_before_anchor)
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
                                   takeoff=reset, anchor_locked=kv.get('anchor_locked'))

    P.connect_pixhawk, P.LiveVO = connect, LiveVOtoMP
    try:
        P.main()
    finally:
        if state['fc'] is not None:
            state['fc'].stop()
            print(f"FC: {state['fc'].n_sent} GPS_INPUT sent ({state['fc'].n_nocomp} without Pixhawk position "
                  f"history), {state['fc'].n_err} errors")
        if state['tx'] is not None:
            state['tx'].stop()
            print(f"Mission Planner: {state['tx'].n_sent} VO packets sent, {state['tx'].n_err} errors")


if __name__ == '__main__':
    main()
