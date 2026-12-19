#!/usr/bin/env python3
"""
sitl_vo_fc_AI.py -- AI (Claude) copy of sitl_vo_fc.py for review 20261219b: tests vo_fc_AI.py (default module) and
adds the scenarios the review asked for (sitl_vo_fc.py is unchanged). New options:
  --gps1-ref           pass the SITL GPS 1 (GPS_RAW_INT, 3D fix >= 6 sats) to FcGpsSender.update(gps1=...): drift
                       monitor on (as vo_fc_AI on the Jetson; GPS 1 off -> None)
  --keep-gps1          GPS 1 stays ON while navigating on the VO (needed for the drift / fallback / Lua tests)
  --drift-mps V --drift-start N   from denied photo N the VO drifts V m/s north (slow drift)
  --jump-at N --jump-m M          denied photo N: the VO position jumps M m north and STAYS (VO core offset)
  --jump-pre N                    the N-th photo after take-off (before nav): jump --jump-m
  --fill-steps a,b,..             those denied photos are FILLED steps (good=False, filled=True)
  --origin-ekf                    the take-off origin is the EKF (origin_ok=False): nav must never start
  --gpsinput-fail-at N --gpsinput-fail-s S   GPS_INPUT raises for S s from denied photo N
  --kill-companion-at N           denied photo N: the companion dies (no GPS_INPUT, no PARAM_SET, no restore)
  --fc-lua FILE                   install FILE (vo_failsafe.lua) in SITL (SCR_ENABLE 1)
  --drop-param-fallback-s S       vo_fc PARAM_SETs dropped for S s from its first nav-off request
  --drop-reply-fallback-s S       PARAM_VALUE / GPSPRI replies hidden from vo_fc for S s from its first nav-off
  --vo-step-gate / --vo-step-gate-rel / --fc-drift-m / --fc-drift-pct / --fc-drift-n  as vo_fc_AI
Events (nav requests with reasons, kills, injections) are printed with "EVENT" and saved to events.csv.

sitl_vo_fc.py -- ArduPilot SITL test of vo_fc.py --vo-to-fc (the real FcGpsSender class is used, unchanged).

The SITL drone flies a recorded route while its "VO" = SITL true position + the VO error recorded in a real flight
(a replay_vo_imghead.py --out CSV: per photo vo_north/east and gps_north/east from the take-off point), 1 photo/s,
delivered --vo-delay s after the photo, failed steps of the record not delivered (as on the Jetson).

Phases (nav mode):
  ground    VO = true position, GPS 1 normal; arm, take off to --alt in GUIDED. vo_fc must NOT switch to the
            VO on the ground (20261219 fix)
  climb     take-off origin reset at 2 m (takeoff=True); vo_fc must still wait: no heading anchor yet
  anchor    the route is flown on GPS 1 until the heading anchor locks (emulated like vo_core: --anchor-frames
            VO steps >= 10 m high and >= 1 m/s) and vo_fc switches GPS_PRIMARY to 1 (20261219 fix;
            --fc-nav-before-anchor: old behaviour, switches during the climb)
  denied    from that moment GPS 1 switched off (SIM_GPS1_ENABLE 0); the rest of the route on the VO alone
  home      back to the take-off point, hover: true distance to it = what VO navigation achieved
  fallback  GPS 1 on again, VO cut for --cut-s s: vo_fc must go back to GPS 1; VO back -> it must STAY on GPS 1
            (20261219 fix; --fc-renav: switches to the VO again)
  lost      GPS 1 off again and VO cut for good: the EKF failsafe must land the drone
Not tested here (no images): the VO origin from GPS 1 and the gyro yaw bridge of vo_fc.LiveVOtoMP.

Review 20261219 checks (review_1219/審查.md):
  start     vo_fc.fc_check() runs first, as on the Jetson: with --param GPS_PRIMARY 1 --param GPS_AUTO_SWITCH 0
            (left by a run that did not end normally) it must set them back to 0 / 1 before anything is sent
  --gps1-off-ground-s S  SITL boots with GPS 1 OFF (SIM_GPS1_ENABLE 0) and vo_fc sends the VO for S s on the
            ground before GPS 1 is switched on: the Pixhawk must NOT take the VO by itself (EKF horizontal
            position from GPS 2 = FAIL; GPS_AUTO_SWITCH 1 picks the better fix)
  --drop-param-s S  the PARAM_SETs of vo_fc are dropped for S s from its nav request on: vo_fc must keep retrying
            until the Pixhawk confirms (the old code gave up after 10 sends = 5 s)
  end       fc.stop() while the link is still read: SITL GPS_PRIMARY / GPS_AUTO_SWITCH must be back
  --fc-module FILE  test another vo_fc.py (e.g. the old version from git) with the same scenario

Output in --out: sitl_log.csv (5 Hz), statustext.txt, sitl_vo_fc.png, summary printed.
Usage:
  python3 sitl_vo_fc.py --track rv_c1_reset.csv --out sitl_out
  (track: python3 replay_vo_imghead.py photo_obtained/20261213A --cam 1 --out rv_c1_reset.csv)
"""
import argparse
import csv
import math
import os
import re
import subprocess
import sys
import threading
import time

from pymavlink import mavutil

import vo_fc_AI as vo_fc

EARTH_R = vo_fc.EARTH_R
VF = vo_fc                       # the vo_fc module tested (--fc-module)
SITL_EXE = os.environ.get('SITL_EXE') or os.path.expanduser(r'~\OneDrive\文件\Mission Planner\sitl\ArduCopter.exe')


def ne(lat0, lon0, lat, lon):
    return (math.radians(lat - lat0) * EARTH_R,
            math.radians(lon - lon0) * EARTH_R * math.cos(math.radians(lat0)))


def ll(lat0, lon0, n, e):
    return (lat0 + math.degrees(n / EARTH_R),
            lon0 + math.degrees(e / (EARTH_R * math.cos(math.radians(lat0)))))


def rdp(pts, eps):
    """Ramer-Douglas-Peucker: the corners of a route."""
    if len(pts) < 3:
        return pts
    (x0, y0), (x1, y1) = pts[0], pts[-1]
    L = math.hypot(x1 - x0, y1 - y0) or 1e-9
    d = [abs((y1 - y0) * x - (x1 - x0) * y + x1 * y0 - y1 * x0) / L for x, y in pts]
    i = max(range(len(pts)), key=d.__getitem__)
    if d[i] <= eps:
        return [pts[0], pts[-1]]
    return rdp(pts[:i + 1], eps)[:-1] + rdp(pts[i:], eps)


def load_track(path):
    rows = list(csv.DictReader(open(path)))
    i0 = next(i for i, r in enumerate(rows) if float(r['rel_alt_m']) >= 2.0)     # take-off photo (origin reset)
    m = re.search(r'_cam\d_(-?\d+\.\d+)_(-?\d+\.\d+)_', rows[i0]['file'])
    home = (float(m.group(1)), float(m.group(2)))
    air = rows[i0:]
    err = [((float(r['vo_north_m']) - float(r['gps_north_m'])), (float(r['vo_east_m']) - float(r['gps_east_m'])),
            r['vo_ok'] == '1') for r in air]
    route = [(float(r['gps_north_m']), float(r['gps_east_m'])) for r in air if float(r['rel_alt_m']) >= 40]
    return home, err, route


class Sim:
    def __init__(self, a):
        self.a = a
        self.home, self.err, route = load_track(a.track)
        self.wps = rdp(route, a.rdp_m)[1:]
        os.makedirs(a.out, exist_ok=True)
        self.start_sitl()
        self.c = mavutil.mavlink_connection(a.connect, source_system=255)
        self.c.wait_heartbeat(timeout=60)
        print(f"SITL heartbeat sys {self.c.target_system}", flush=True)
        for mid, hz in ((mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 10), (164, 10),   # 164 SIMSTATE
                        (mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, 5), (mavutil.mavlink.MAVLINK_MSG_ID_GPS2_RAW, 5),
                        (mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 2)):
            self.c.mav.command_long_send(self.c.target_system, self.c.target_component,
                                         mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, int(1e6 / hz),
                                         0, 0, 0, 0, 0)
        self.s = {}                      # latest message of each type
        self.params = {}
        self.t0 = time.time()
        self.phase = 'ground'
        self.vo_cut = False
        self.vo_first, self.reset_done, self.k = True, False, 0
        self.anc_n, self.vo_prev = 0, None    # emulated heading anchor: horizontal VO steps counted
        self.deny_sent = 0                    # anchor phase: SIM_GPS1_ENABLE 0 sends left once nav is on
        # --spike-steps: VO outliers in the denied phase (20261219 LAND 2: 3 single-photo outliers)
        self.spikes = {int(x) for x in a.spike_steps.split(',') if x.strip()}
        self.n_denied, self.spike_off = 0, (0.0, 0.0)
        self.t_shot_next = time.time() + 1.0
        self.pending = []                # (t_due, kwargs)
        self.vo_last = None
        self.t_log = 0.0
        self.log_f = open(os.path.join(a.out, 'sitl_log.csv'), 'w', newline='')
        self.log = csv.writer(self.log_f)
        self.log.writerow(['t', 'phase', 'true_n', 'true_e', 'ekf_n', 'ekf_e', 'rel_alt', 'gps1_fix', 'gps1_n', 'gps1_e',
                           'gps2_fix', 'gps2_n', 'gps2_e', 'vo_n', 'vo_e', 'target_n', 'target_e', 'mode', 'armed',
                           'gps_primary', 'ekf_flags', 'pos_var'])
        self.st_f = open(os.path.join(a.out, 'statustext.txt'), 'w', encoding='utf-8')
        self.target = None
        self.fc = None
        self.results = []
        self.t_drop, self.n_dropped = None, 0
        # review 20261219b scenarios
        self.fills = {int(x) for x in a.fill_steps.split(',') if x.strip()}
        self.drift_off, self.n_air = 0.0, 0
        self.killed, self.t_kill = False, None
        self.t_fb, self.n_fb_drop, self.n_reply_drop = None, 0, 0
        self.t_gi_fail, self.n_gi_fail = None, 0
        self.nav_prev, self.events = False, []
        self.ev_f = open(os.path.join(a.out, 'events.csv'), 'w', newline='')
        self.ev = csv.writer(self.ev_f)
        self.ev.writerow(['t', 'phase', 'event'])
        self.jump_err = []                    # (t, GPS2 - true m) after a jump

    def start_sitl(self):
        a = self.a
        if not a.sitl_exe:
            self.proc = None
            return
        d = os.path.join(a.out, 'sitl_run')
        os.makedirs(d, exist_ok=True)
        extra = os.path.join(d, 'vo_fc_test.parm')
        with open(extra, 'w') as f:
            f.write("GPS2_TYPE 14\nGPS_AUTO_SWITCH 1\nGPS_PRIMARY 0\nSIM_GPS2_ENABLE 0\n"
                    f"WPNAV_SPEED {a.speed * 100:.0f}\nFS_EKF_ACTION 1\nEK3_SRC1_POSXY 3\nEK3_SRC1_VELXY 3\n"
                    "EK3_SRC1_POSZ 1\nRTL_ALT 5000\n" + ("SCR_ENABLE 1\n" if a.fc_lua else "")
                    + "".join(f"{n} {v}\n" for n, v in a.param)
                    + ("SIM_GPS1_ENABLE 0\n" if a.gps1_off_ground_s > 0 else ""))
        if a.fc_lua:                                  # ArduPilot SITL loads ./scripts/*.lua (cwd = sitl_run)
            import shutil
            os.makedirs(os.path.join(d, 'scripts'), exist_ok=True)
            shutil.copy(a.fc_lua, os.path.join(d, 'scripts', os.path.basename(a.fc_lua)))
        base = os.path.join(os.path.dirname(a.sitl_exe), 'default_params', 'copter.parm')
        cmd = [a.sitl_exe, '-M', 'quad', '-O', f"{self.home[0]:.7f},{self.home[1]:.7f},5,250",
               '--defaults', f"{base},{extra}", '-w', '-s', '1', '-I', str(a.instance)]
        self.proc = subprocess.Popen(cmd, cwd=d, stdout=open(os.path.join(d, 'out.txt'), 'w'),
                                     stderr=open(os.path.join(d, 'err.txt'), 'w'))
        print(f"SITL started, PID {self.proc.pid}", flush=True)
        time.sleep(3)

    # ------------------------------------------------------------------ message pump + fake VO + log
    def pump(self, secs, until=None):
        t_end = time.time() + secs
        while time.time() < t_end:
            m = self.c.recv_match(blocking=True, timeout=0.05)
            if m is not None:
                t = m.get_type()
                self.s[t] = m
                if t == 'PARAM_VALUE':
                    self.params[m.param_id.strip('\x00')] = m.param_value
                elif t == 'STATUSTEXT':
                    line = f"{time.time() - self.t0:7.1f} [{self.phase}] {m.text}"
                    print("   SITL:", line, flush=True)
                    self.st_f.write(line + "\n"); self.st_f.flush()
            self.vo_tick()
            self.log_tick()
            self.anchor_tick()
            self.event_tick()
            if until is not None and until():
                return True
        return False

    def event(self, text):
        line = f"{time.time() - self.t0:7.1f} [{self.phase}] {text}"
        print("EVENT", line, flush=True)
        self.events.append((time.time() - self.t0, self.phase, text))
        self.ev.writerow([f"{time.time() - self.t0:.1f}", self.phase, text]); self.ev_f.flush()

    def event_tick(self):
        fc = self.fc
        if fc is None:
            return
        if fc.nav_on != self.nav_prev:
            self.nav_prev = fc.nav_on
            self.event(f"vo_fc nav {'ON' if fc.nav_on else 'OFF'}: {fc.nav_why}")
            if not fc.nav_on and self.t_fb is None:
                self.t_fb = time.time()
                if self.a.drop_param_fallback_s or self.a.drop_reply_fallback_s:
                    self.event(f"fallback drop starts (PARAM_SET {self.a.drop_param_fallback_s:g} s, replies "
                               f"{self.a.drop_reply_fallback_s:g} s)")
        g2, tp = self.s.get('GPS2_RAW'), self.true_pos()
        if self.jump_err is not None and getattr(self, 't_jump', None) and g2 is not None and tp is not None \
                and g2.fix_type >= 3 and time.time() - self.t_jump < 15:
            self.jump_err.append(math.dist(ne(*self.home, g2.lat / 1e7, g2.lon / 1e7), ne(*self.home, *tp)))

    def kill_companion(self):
        """The Jetson dies: vo_fc sends nothing more (no GPS_INPUT, no PARAM_SET, no restore at the end)."""
        fc = self.fc
        self.killed, self.t_kill = True, time.time()
        fc.mav.gps_input_send = lambda *x, **k: None
        fc.mav.param_set_send = lambda *x, **k: None
        fc.mav.param_request_read_send = lambda *x, **k: None
        with fc.cond:
            fc.stopping = True
            fc.cond.notify()
        self.vo_cut = True
        self.event("COMPANION KILLED: vo_fc stops sending anything")

    def gps1_ref(self):
        g = self.s.get('GPS_RAW_INT')
        if not self.a.gps1_ref or g is None or g.fix_type < 3 or g.satellites_visible < 6:
            return None
        return (g.lat / 1e7, g.lon / 1e7, True, 'GPS 1 trusted (SITL)')

    def true_pos(self):
        m = self.s.get('SIMSTATE')
        return None if m is None else (m.lat / 1e7, m.lng / 1e7)

    def vo_tick(self):
        now = time.time()
        if now >= self.t_shot_next:
            self.t_shot_next += 1.0
            tp, g = self.true_pos(), self.s.get('GLOBAL_POSITION_INT')
            if tp is not None and g is not None and not self.vo_cut:
                rel = g.relative_alt / 1000.0
                reset = False
                if not self.reset_done and rel >= 2.0:
                    self.reset_done, reset, self.k = True, True, 0
                if self.reset_done:
                    en, ee, ok = self.err[min(self.k, len(self.err) - 1)]
                    self.k += 1
                    if self.k >= len(self.err):
                        ok = True                          # past the record: last error, every step good
                else:
                    en, ee, ok = 0.0, 0.0, True
                filled = False
                a_ = self.a
                if self.reset_done and not reset:
                    self.n_air += 1
                    if a_.jump_pre and self.n_air == a_.jump_pre and self.phase in ('climb', 'anchor'):
                        self.spike_off = (self.spike_off[0] + a_.jump_m, self.spike_off[1])
                        self.t_jump = time.time()
                        self.event(f"JUMP before nav: photo {self.n_air} after take-off, VO + {a_.jump_m:g} m north")
                if self.phase == 'denied':
                    self.n_denied += 1
                    nd = self.n_denied
                    if a_.drift_mps and nd >= a_.drift_start:
                        self.drift_off += a_.drift_mps
                        if nd == a_.drift_start:
                            self.event(f"DRIFT starts: VO + {a_.drift_mps:g} m/s north")
                    if a_.jump_at and nd == a_.jump_at:
                        self.spike_off = (self.spike_off[0] + a_.jump_m, self.spike_off[1])
                        self.t_jump = time.time()
                        self.event(f"JUMP during nav: denied photo {nd}, VO + {a_.jump_m:g} m north")
                    if nd in self.fills:
                        ok, filled = False, True
                        if nd == min(self.fills):
                            self.event(f"FILLED steps: denied photos {sorted(self.fills)}")
                    if a_.gpsinput_fail_at and nd == a_.gpsinput_fail_at:
                        self.t_gi_fail = time.time()
                        send0 = self.fc.mav.gps_input_send

                        def gi(*x, **k):
                            if time.time() < self.t_gi_fail + a_.gpsinput_fail_s:
                                self.n_gi_fail += 1
                                raise OSError("injected GPS_INPUT failure")
                            return send0(*x, **k)
                        self.fc.mav.gps_input_send = gi
                        self.event(f"GPS_INPUT FAILS for {a_.gpsinput_fail_s:g} s")
                    if a_.kill_companion_at and nd == a_.kill_companion_at and not self.killed:
                        self.kill_companion()
                        return
                if self.phase == 'denied' and self.spikes:
                    if self.n_denied in self.spikes:    # this photo's step is wrong by --spike-m (kept: as VO)
                        a_ = self.a; b = math.radians(a_.spike_deg)
                        self.spike_off = (self.spike_off[0] + a_.spike_m * math.cos(b),
                                          self.spike_off[1] + a_.spike_m * math.sin(b))
                        print(f"   spike: denied photo {self.n_denied}: VO step + {a_.spike_m:g} m towards "
                              f"{a_.spike_deg:g} deg (VO offset now {math.hypot(*self.spike_off):.1f} m)", flush=True)
                en, ee = en + self.spike_off[0] + self.drift_off, ee + self.spike_off[1]
                n, e = ne(*self.home, *tp)
                lat, lon = ll(*self.home, n + en, e + ee)
                vo_ne = (n + en, e + ee)
                if ok and not reset and self.vo_prev is not None and rel >= 10.0 \
                        and math.dist(vo_ne, self.vo_prev) >= 1.0:
                    self.anc_n += 1               # as vo_core: VO step >= anchor_min_speed above anchor_min_alt
                self.vo_prev = vo_ne if ok else None
                if ok or filled or reset or self.vo_first:
                    self.pending.append((now + self.a.vo_delay, dict(
                        lat=lat, lon=lon, alt_msl=g.alt / 1000.0, t_shot=now, rel_alt=rel,
                        good=ok and not reset and not self.vo_first, filled=filled, reset=reset or self.vo_first,
                        takeoff=reset, anchor_locked=int(self.anc_n >= self.a.anchor_frames),
                        origin_ok=not self.a.origin_ekf, gps1=self.gps1_ref())))
                    self.vo_first = False
        while self.pending and self.pending[0][0] <= now:
            kw = self.pending.pop(0)[1]
            if self.fc is not None and not self.killed:
                self.fc.update(**kw)
            self.vo_last = (kw['lat'], kw['lon'])

    def anchor_tick(self):
        """anchor phase: as soon as vo_fc navigates on the VO, GPS 1 off (sent without waiting, inside pump)."""
        if self.phase == 'anchor' and self.fc is not None and self.fc.confirmed.get('GPS_PRIMARY') == 1:
            self.phase, self.deny_sent = 'denied', (0 if self.a.keep_gps1 else 5)
            print(f"anchor: vo_fc on the VO ({self.anc_n} anchor steps), GPS 1 "
                  f"{'kept ON (--keep-gps1)' if self.a.keep_gps1 else 'OFF from here'}", flush=True)
        if self.deny_sent and time.time() - getattr(self, 't_deny', 0) > 0.5:
            self.t_deny = time.time()
            self.deny_sent -= 1
            self.c.mav.param_set_send(self.c.target_system, self.c.target_component, b'SIM_GPS1_ENABLE', 0.0,
                                      mavutil.mavlink.MAV_PARAM_TYPE_INT8)

    def log_tick(self):
        now = time.time()
        if now - self.t_log < 0.2:
            return
        self.t_log = now
        s, h = self.s, self.home
        tp, g = self.true_pos(), s.get('GLOBAL_POSITION_INT')
        if tp is None or g is None:
            return
        g1, g2, hb, ek = s.get('GPS_RAW_INT'), s.get('GPS2_RAW'), s.get('HEARTBEAT'), s.get('EKF_STATUS_REPORT')
        f = lambda m: ('', '', '') if m is None or m.fix_type < 2 else (m.fix_type,) + tuple(
            f"{x:.2f}" for x in ne(*h, m.lat / 1e7, m.lon / 1e7))
        f1 = f(g1) if g1 is None or g1.fix_type >= 2 else (g1.fix_type, '', '')
        f2 = f(g2) if g2 is None or g2.fix_type >= 2 else (g2.fix_type, '', '')
        vo = ('', '') if self.vo_last is None else tuple(f"{x:.2f}" for x in ne(*h, *self.vo_last))
        tg = ('', '') if self.target is None else tuple(f"{x:.2f}" for x in self.target)
        mode = mavutil.mode_string_v10(hb) if hb is not None else ''
        armed = int(bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)) if hb is not None else 0
        prim = self.fc.confirmed.get('GPS_PRIMARY', '') if self.fc is not None else ''
        self.log.writerow([f"{now - self.t0:.2f}", self.phase, *(f"{x:.2f}" for x in ne(*h, *tp)),
                           *(f"{x:.2f}" for x in ne(*h, g.lat / 1e7, g.lon / 1e7)), f"{g.relative_alt / 1000:.1f}",
                           *f1, *f2, *vo, *tg, mode, armed, prim,
                           '' if ek is None else ek.flags, '' if ek is None else f"{ek.pos_horiz_variance:.3f}"])

    # ------------------------------------------------------------------ commands
    def set_param(self, name, value):
        for _ in range(5):
            self.c.mav.param_set_send(self.c.target_system, self.c.target_component, name.encode(), float(value),
                                      mavutil.mavlink.MAV_PARAM_TYPE_INT8)
            self.params.pop(name, None)
            if self.pump(1.0, lambda: name in self.params):
                print(f"   set {name} = {self.params[name]:g}", flush=True)
                return
        print(f"WARNING: {name} not confirmed", flush=True)

    def get_param(self, name):
        for _ in range(3):                    # a lost PARAM_VALUE must not read as "not restored" (20261219b)
            self.params.pop(name, None)
            self.c.mav.param_request_read_send(self.c.target_system, self.c.target_component, name.encode(), -1)
            if self.pump(1.5, lambda: name in self.params):
                break
        return self.params.get(name)

    def cmd(self, c, *p):
        p = list(p) + [0] * (7 - len(p))
        self.c.mav.command_long_send(self.c.target_system, self.c.target_component, c, 0, *p)

    def armed(self):
        hb = self.s.get('HEARTBEAT')
        return hb is not None and bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def mode(self):
        hb = self.s.get('HEARTBEAT')
        return mavutil.mode_string_v10(hb) if hb is not None else ''

    def goto(self, n, e, alt):
        self.target = (n, e)
        lat, lon = ll(*self.home, n, e)
        self.c.mav.set_position_target_global_int_send(0, self.c.target_system, self.c.target_component,
                                                       mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0b110111111000,
                                                       int(lat * 1e7), int(lon * 1e7), alt, 0, 0, 0, 0, 0, 0, 0, 0)

    def ekf_ne(self):
        g = self.s['GLOBAL_POSITION_INT']
        return ne(*self.home, g.lat / 1e7, g.lon / 1e7)

    def true_ne(self):
        return ne(*self.home, *self.true_pos())

    def fly_to(self, n, e, timeout=180):
        # GUIDED flies a position target at full speed (WPNAV_SPEED / DO_CHANGE_SPEED are ignored): move the
        # target along the leg at --speed instead
        s0 = self.target if self.target is not None else self.ekf_ne()
        L = math.dist(s0, (n, e))
        t0 = time.time()
        while L > 0.1 and time.time() - t0 < L / self.a.speed:
            w = (time.time() - t0) * self.a.speed / L
            self.goto(s0[0] + w * (n - s0[0]), s0[1] + w * (e - s0[1]), self.a.alt)
            self.pump(0.2)
            if self.mode() != 'GUIDED':
                return False
        self.goto(n, e, self.a.alt)
        t_end = time.time() + timeout
        while time.time() < t_end:
            if self.pump(1.0, lambda: math.dist(self.ekf_ne(), (n, e)) < 1.5):
                return True
            if self.mode() != 'GUIDED':
                return False
            self.goto(n, e, self.a.alt)
        return False

    # ------------------------------------------------------------------ test
    def run(self):
        a = self.a
        self.pump(5)
        p_start = {'GPS_AUTO_SWITCH': self.get_param('GPS_AUTO_SWITCH'), 'GPS_PRIMARY': self.get_param('GPS_PRIMARY')}
        print(f"SITL GPS2_TYPE {self.get_param('GPS2_TYPE')}, start {p_start}", flush=True)
        r = VF.fc_check(self.c, a.mode)                  # as vo_fc.main(): may correct leftovers
        p0, ok = r if isinstance(r, tuple) else (r, True)
        p0 = {n: p0.get(n) for n in ('GPS_AUTO_SWITCH', 'GPS_PRIMARY')}
        print(f"start: fc_check -> {p0}, ok {ok}; SITL now GPS_PRIMARY {self.get_param('GPS_PRIMARY')}, "
              f"GPS_AUTO_SWITCH {self.get_param('GPS_AUTO_SWITCH')}", flush=True)
        self.result('start: GPS_PRIMARY 0 on the Pixhawk before sending', self.params.get('GPS_PRIMARY') == 0)
        self.fc = VF.FcGpsSender(self.c, a.mode, a.fc_rate, a.fc_lag_s, a.fc_timeout_s, 1.0, 0.02, 2.0, None,
                                    a.fc_nav_after, params0=p0, log_path=os.path.join(a.out, 'vo_fc_log.csv'),
                                    vel=a.fc_vel, renav=a.fc_renav, wait_anchor=not a.fc_nav_before_anchor,
                                    vlim_abs=a.fc_vlim, vlim_rel=a.fc_vlim_rel, vmax=a.fc_vmax,
                                    gate_abs=a.vo_step_gate, gate_rel=a.vo_step_gate_rel, drift_m=a.fc_drift_m,
                                    drift_pct=a.fc_drift_pct, drift_n=a.fc_drift_n,
                                    **({} if a.fc_sacc is None else {'sacc': a.fc_sacc}))
        if a.drop_param_s > 0:                          # PARAM_SET lost on the link from the nav request on
            send0 = self.fc.mav.param_set_send

            def ps(*args):
                if self.fc.nav_on and self.t_drop is None:
                    self.t_drop = time.time()
                    print(f"drop: vo_fc PARAM_SETs dropped for {a.drop_param_s:g} s from now", flush=True)
                if self.t_drop is not None and time.time() < self.t_drop + a.drop_param_s:
                    self.n_dropped += 1
                    return None
                return send0(*args)
            self.fc.mav.param_set_send = ps
        def fb_window(secs):
            """True for secs s from vo_fc's first nav-off (n_switch 2), decided INSIDE vo_fc's own call: its
            first PARAM_SET goes out at that moment, before pump() would see nav_on change."""
            if self.fc.n_switch < 2:
                return False
            if self.t_fb_drop is None:
                self.t_fb_drop = time.time()
                print(f"   fallback drop window starts now ({secs:g} s)", flush=True)
            return time.time() < self.t_fb_drop + secs
        self.t_fb_drop = None
        if a.drop_param_fallback_s > 0:
            send1 = self.fc.mav.param_set_send

            def ps2(*args):
                if fb_window(a.drop_param_fallback_s):
                    self.n_fb_drop += 1
                    return None
                return send1(*args)
            self.fc.mav.param_set_send = ps2
        if a.drop_reply_fallback_s > 0:
            hook0 = self.fc._hook

            def hook2(conn, msg):
                if msg.get_type() in ('PARAM_VALUE', 'NAMED_VALUE_FLOAT') and fb_window(a.drop_reply_fallback_s):
                    self.n_reply_drop += 1
                    return
                return hook0(conn, msg)
            hooks = self.c.message_hooks
            hooks[hooks.index(hook0)] = hook2
        self.fc.start()
        if a.gps1_off_ground_s > 0:
            print(f"ground: GPS 1 OFF since boot, VO sent for {a.gps1_off_ground_s:g} s ...", flush=True)
            abs_pos = [False]

            def watch():
                ek, g = self.s.get('EKF_STATUS_REPORT'), self.s.get('GLOBAL_POSITION_INT')
                if (ek is not None and ek.flags & 16) or (g is not None and (g.lat or g.lon)):
                    abs_pos[0] = True
                return False
            self.pump(a.gps1_off_ground_s, watch)
            g2 = self.s.get('GPS2_RAW')
            print(f"ground: GPS 1 off: Pixhawk GPS2_RAW fix {None if g2 is None else g2.fix_type}, EKF horizontal "
                  f"position {'FROM THE VO (GPS 2)' if abs_pos[0] else 'none'}", flush=True)
            self.result('ground, GPS 1 off: the Pixhawk does not take the VO by itself', not abs_pos[0])
            self.set_param('SIM_GPS1_ENABLE', 1)
        print("ground: waiting for the EKF, arming ...", flush=True)
        self.pump(15)
        g2 = self.s.get('GPS2_RAW')
        print(f"ground: Pixhawk GPS2_RAW fix {None if g2 is None else g2.fix_type}", flush=True)
        print(f"ground: {'FAIL, vo_fc switched to the VO on the ground' if self.fc.nav_on else 'OK, still on GPS 1'}",
              flush=True)
        self.result('ground: no nav request', not self.fc.nav_on)
        self.c.set_mode('GUIDED')
        t_end = time.time() + 180
        while not self.armed() and time.time() < t_end:
            self.c.set_mode('GUIDED')
            self.cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            self.pump(3, self.armed)
        self.result('arming with vo_fc sending', self.armed())
        if not self.armed():
            sys.exit("could not arm")
        self.phase = 'climb'
        self.cmd(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, a.alt)
        self.pump(90, lambda: self.s['GLOBAL_POSITION_INT'].relative_alt / 1000 > a.alt - 1)
        if a.mode == 'nav':
            ok = self.pump(10, lambda: self.fc.confirmed.get('GPS_PRIMARY') == 1)
            print(f"climb done, GPS_PRIMARY {self.fc.confirmed.get('GPS_PRIMARY')} ({'on VO' if ok else 'NOT on VO'}), "
                  f"anchor steps {self.anc_n}/{a.anchor_frames}", flush=True)
        if a.mode == 'nav' and self.fc.confirmed.get('GPS_PRIMARY') != 1:
            self.phase = 'anchor'                 # route on GPS 1 until vo_fc takes the VO (anchor_tick)
            print("anchor: flying the route on GPS 1 until the heading anchor locks", flush=True)
        else:
            self.phase = 'denied'
            if not a.keep_gps1:
                self.set_param('SIM_GPS1_ENABLE', 0)
            self.pump(5)
        for i, (n, e) in enumerate(self.wps):
            ph = self.phase
            r = self.fly_to(n, e)
            tn, te = self.true_ne()
            print(f"   wp {i + 1}/{len(self.wps)} ({n:+.1f}, {e:+.1f}) [{ph}->{self.phase}] "
                  f"{'reached' if r else 'NOT reached'}: true {math.dist((tn, te), (n, e)):.2f} m away, "
                  f"mode {self.mode()}", flush=True)
            if not r and self.mode() != 'GUIDED':
                break
        if a.origin_ekf:
            self.result('origin from the EKF (origin_ok False): NO nav on the whole route', self.phase == 'anchor')
        else:
            if self.phase == 'anchor':
                print("anchor: FAIL, vo_fc never switched to the VO on the route", flush=True)
            self.result('nav on the VO confirmed by the Pixhawk on the route', self.phase != 'anchor')
        self.scenario_checks()
        if self.killed:
            self.phase = 'killed'
            self.pump(5)
            print(f"killed: mode {self.mode()}, landing", flush=True)
            self.c.set_mode('LAND')
            self.pump(150, lambda: not self.armed())
            return
        if a.drop_param_s > 0:
            print(f"drop: {self.n_dropped} PARAM_SETs dropped", flush=True)
        self.phase = 'home'
        self.fly_to(0.0, 0.0)
        self.pump(10)
        tn, te = self.true_ne()
        print(f"home: EKF at take-off point, TRUE {math.hypot(tn, te):.2f} m away", flush=True)

        if self.mode() == 'GUIDED' and a.mode == 'nav':
            self.phase = 'fallback'
            self.set_param('SIM_GPS1_ENABLE', 1)
            self.pump(10)
            self.vo_cut = True
            print(f"fallback: VO cut for {a.cut_s:g} s with GPS 1 on", flush=True)
            self.pump(a.cut_s)
            self.vo_cut = False
            ok = self.pump(20, lambda: self.fc.confirmed.get('GPS_PRIMARY') == 1)
            want = a.fc_renav
            print(f"fallback: VO back, GPS_PRIMARY {self.fc.confirmed.get('GPS_PRIMARY')} "
                  f"({'switched back to VO' if ok else 'still GPS 1'}) -> "
                  f"{'OK' if ok == want else 'FAIL'} (expected {'VO again (--fc-renav)' if want else 'GPS 1'})",
                  flush=True)
            self.result('fallback: GPS selection as expected after the VO is back', ok == want)
            if a.drop_param_fallback_s or a.drop_reply_fallback_s:
                print(f"fallback drop: {self.n_fb_drop} PARAM_SETs dropped, {self.n_reply_drop} replies hidden",
                      flush=True)
                self.result('fallback drop: GPS_PRIMARY 0 confirmed in the end', self.fc.confirmed.get('GPS_PRIMARY') == 0
                            and not self.fc.engaged)
                self.result('fallback drop: no LAND during the fallback', self.mode() == 'GUIDED')
            prim = self.get_param('GPS_PRIMARY')
            print(f"fallback: SITL GPS_PRIMARY {prim}", flush=True)
            if not want:
                self.result('fallback: SITL GPS_PRIMARY 0 (read from SITL)', prim == 0)

            self.phase = 'lost'
            self.set_param('SIM_GPS1_ENABLE', 0)
            self.pump(5)
            self.vo_cut = True
            t_cut = time.time()
            print("lost: GPS 1 off and VO cut for good -> expect EKF failsafe / LAND", flush=True)
            self.pump(60, lambda: self.mode() == 'LAND')
            print(f"lost: mode {self.mode()} after {time.time() - t_cut:.1f} s", flush=True)
            self.result('lost: EKF failsafe LAND', self.mode() == 'LAND')
            self.pump(120, lambda: not self.armed())
            tn, te = self.true_ne()
            print(f"lost: {'landed + disarmed' if not self.armed() else 'still armed'}; true {math.hypot(tn, te):.1f} m "
                  f"from the take-off point", flush=True)
        else:
            self.c.set_mode('LAND')
            self.pump(120, lambda: not self.armed())

    def nav_off_reason(self):
        return next((e[2] for e in self.events if 'nav OFF' in e[2]), '')

    def scenario_checks(self):
        a, off = self.a, self.nav_off_reason()
        mode_ok = self.mode() == 'GUIDED'
        if a.drift_mps:
            self.result('drift: nav OFF by the drift monitor (VO vs trusted GPS 1)', 'trusted GPS 1' in off)
            self.result('drift: SITL GPS_PRIMARY back to 0', self.get_param('GPS_PRIMARY') == 0)
            self.result('drift: no LAND, still GUIDED', mode_ok)
        if a.jump_at or a.jump_pre:
            e = max(self.jump_err) if self.jump_err else math.nan
            print(f"jump: {self.fc.n_reject} VO steps rejected, max GPS2(VO) - true in the 15 s after: {e:.1f} m "
                  f"(last reason {self.fc.__dict__.get('last_reject')})", flush=True)
            self.result('jump: step rejected by vo_fc (n_reject > 0)', self.fc.n_reject > 0)
            self.result('jump: GPS2(VO) sent stays < 10 m from the truth after the jump',
                        bool(self.jump_err) and e < 10.0)
            if a.jump_pre:
                self.result('jump before nav: no nav request at the jump photo',
                            not any('nav ON' in x[2] and abs(x[0] - (self.t_jump - self.t0)) < 1.5 for x in self.events))
            self.result('jump: no LAND, still GUIDED', mode_ok)
        if self.fills:
            self.result('filled: nav OFF (no real VO step for --fc-obs-timeout-s)', 'VO lost' in off)
            self.result('filled: no LAND, still GUIDED', mode_ok)
        if a.gpsinput_fail_at:
            self.result('GPS_INPUT failure: nav OFF requested', 'GPS_INPUT not sent' in off)
            self.result('GPS_INPUT failure: SITL GPS_PRIMARY back to 0', self.get_param('GPS_PRIMARY') == 0)
        if a.kill_companion_at:
            self.pump(8)
            prim = self.get_param('GPS_PRIMARY')
            print(f"killed: SITL GPS_PRIMARY {prim} {(time.time() - self.t_kill):.0f} s after the kill, mode "
                  f"{self.mode()}", flush=True)
            self.result('companion killed: Pixhawk back on GPS 1 by itself (GPS_PRIMARY 0)', prim == 0)
            self.result('companion killed: no EKF failsafe LAND (still GUIDED)', self.mode() == 'GUIDED')

    def result(self, name, ok):
        self.results.append((name, bool(ok)))
        print(f"CHECK {'PASS' if ok else 'FAIL'}: {name}", flush=True)

    def close(self):
        self.ev_f.close()
        if self.killed:
            print("end: companion was killed: no restore by vo_fc (as on a real crash)", flush=True)
        if self.fc is not None and not self.killed:
            # as on the Jetson (LiveVO.finish before GpsReader.stop): the link is still read while vo_fc restores
            th = threading.Thread(target=self.fc.stop)
            th.start()
            while th.is_alive():
                self.pump(0.2)
            want = self.fc.restore if hasattr(self.fc, 'restore') else \
                {'GPS_PRIMARY': self.fc.params0.get('GPS_PRIMARY', 0),
                 'GPS_AUTO_SWITCH': self.fc.params0.get('GPS_AUTO_SWITCH', 1)}
            got = {n: self.get_param(n) for n in want}
            print(f"end: SITL {got}, wanted {want}", flush=True)
            self.result('end: GPS selection restored on the Pixhawk',
                        all(got[n] == float(v) for n, v in want.items()))
        print("RESULTS: " + ", ".join(f"{n}: {'PASS' if ok else 'FAIL'}" for n, ok in self.results), flush=True)
        print(f"RESULTS: {sum(ok for _, ok in self.results)}/{len(self.results)} passed", flush=True)
        self.log_f.close()
        self.st_f.close()
        if getattr(self, 'proc', None) is not None:
            self.proc.terminate()
            print(f"SITL PID {self.proc.pid} stopped", flush=True)


def summarize(out, title=''):
    """Per phase: EKF error (EKF - true) and GPS2/VO error (GPS2_RAW - true); a plot sitl_vo_fc.png."""
    rows = list(csv.DictReader(open(os.path.join(out, 'sitl_log.csv'))))
    f = lambda x: float(x) if x not in ('', None) else math.nan
    res = {}
    for ph in ('climb', 'anchor', 'denied', 'home', 'fallback', 'lost'):
        rr = [r for r in rows if r['phase'] == ph and r['armed'] == '1']
        if not rr:
            continue
        ek = [math.hypot(f(r['ekf_n']) - f(r['true_n']), f(r['ekf_e']) - f(r['true_e'])) for r in rr]
        g2 = [math.hypot(f(r['gps2_n']) - f(r['true_n']), f(r['gps2_e']) - f(r['true_e'])) for r in rr]
        g2 = [x for x in g2 if not math.isnan(x)]
        rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v)) if v else math.nan
        res[ph] = (rms(ek), max(ek), rms(g2), max(g2) if g2 else math.nan,
                   sum(1 for r in rr if int(f(r['ekf_flags']) or 0) & 32768) / len(rr))
        print(f"  {ph:8s} EKF-true RMS {res[ph][0]:5.2f} max {res[ph][1]:5.2f} m | GPS2(VO)-true RMS {res[ph][2]:5.2f} "
              f"max {res[ph][3]:5.2f} m | GPS glitch {100 * res[ph][4]:3.0f}% of the time")
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return res
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(15, 6.5), gridspec_kw={'width_ratios': [1, 1.4]})
    col = lambda k, rr: [f(r[k]) for r in rr]
    air = [r for r in rows if r['armed'] == '1']
    a1.plot(col('true_e', air), col('true_n', air), 'k-', lw=1.6, label='true (SIMSTATE)')
    a1.plot(col('ekf_e', air), col('ekf_n', air), '-', color='tab:blue', lw=1, label='EKF')
    a1.plot(col('gps2_e', air), col('gps2_n', air), '.', color='tab:red', ms=2, label='GPS2 = VO sent')
    tg = [r for r in air if r['target_n']]
    a1.plot(col('target_e', tg), col('target_n', tg), 'g^', ms=7, label='targets')
    a1.set_aspect('equal'); a1.grid(alpha=.3); a1.legend(fontsize=8); a1.set_xlabel('east m'); a1.set_ylabel('north m')
    t = col('t', air)
    a2.plot(t, [math.hypot(f(r['ekf_n']) - f(r['true_n']), f(r['ekf_e']) - f(r['true_e'])) for r in air],
            color='tab:blue', label='EKF - true')
    a2.plot(t, [math.hypot(f(r['gps2_n']) - f(r['true_n']), f(r['gps2_e']) - f(r['true_e'])) for r in air],
            '.', color='tab:red', ms=2, label='GPS2(VO) - true')
    gl = [f(r['t']) for r in air if int(f(r['ekf_flags']) or 0) & 32768]
    if gl:
        a2.plot(gl, [0.2] * len(gl), '|', color='orange', label='EKF GPS glitch')
    ph0 = None
    for r in air:
        if r['phase'] != ph0:
            ph0 = r['phase']
            a2.axvline(f(r['t']), color='gray', lw=.6)
            a2.text(f(r['t']), a2.get_ylim()[1] if False else 0, ' ' + ph0, rotation=90, va='bottom', fontsize=8)
    a2.set_ylim(0, min(15, a2.get_ylim()[1])); a2.grid(alpha=.3); a2.legend(fontsize=8)
    a2.set_xlabel('s'); a2.set_ylabel('m')
    fig.suptitle(title or out)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'sitl_vo_fc.png'), dpi=110)
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--track', required=True, help='replay_vo_imghead.py --out CSV (VO error + route)')
    ap.add_argument('--out', default='sitl_vo_fc_out')
    ap.add_argument('--sitl-exe', default=SITL_EXE, help="ArduCopter SITL; '' = connect to a running one")
    ap.add_argument('--connect', default='tcp:127.0.0.1:5760')
    ap.add_argument('--mode', choices=['gps2', 'nav'], default='nav')
    ap.add_argument('--alt', type=float, default=50.0)
    ap.add_argument('--speed', type=float, default=1.5, help='m/s along the route, 20261213A flew ~1.5')
    ap.add_argument('--rdp-m', type=float, default=3.0, help='route simplification tolerance')
    ap.add_argument('--vo-delay', type=float, default=0.5, help='s from photo to VO result')
    ap.add_argument('--cut-s', type=float, default=6.0)
    ap.add_argument('--fc-rate', type=float, default=5.0)
    ap.add_argument('--fc-lag-s', type=float, default=0.2)
    ap.add_argument('--fc-timeout-s', type=float, default=2.5)
    ap.add_argument('--fc-nav-after', type=int, default=5)
    ap.add_argument('--fc-vel', choices=['ekf', 'vo', 'none'], default='vo')
    ap.add_argument('--fc-renav', action='store_true', help='vo_fc --fc-renav (take the VO again after a loss)')
    ap.add_argument('--fc-nav-before-anchor', action='store_true', help='vo_fc --fc-nav-before-anchor')
    ap.add_argument('--fc-vlim', type=float, default=3.0, help='vo_fc --fc-vlim (step speed limit, 0 = off)')
    ap.add_argument('--fc-vlim-rel', type=float, default=0.3, help='vo_fc --fc-vlim-rel')
    ap.add_argument('--fc-vmax', type=float, default=15.0, help='vo_fc --fc-vmax')
    ap.add_argument('--spike-steps', default='', help='VO outliers: denied-phase photo numbers, e.g. 20,21,23')
    ap.add_argument('--spike-m', type=float, default=5.0, help='outlier size: m added to that VO step')
    ap.add_argument('--spike-deg', type=float, default=270.0, help='outlier direction (deg from north)')
    ap.add_argument('--anchor-frames', type=int, default=20, help='emulated heading anchor: steps (vo_cap default)')
    ap.add_argument('--instance', type=int, default=0, help='SITL -I: ports 5760 + 10*N')
    ap.add_argument('--param', nargs=2, action='append', default=[], metavar=('NAME', 'VALUE'),
                    help='extra SITL parameter, e.g. --param EK3_SRC1_VELXY 0')
    ap.add_argument('--gps1-off-ground-s', type=float, default=0.0,
                    help='boot SITL with GPS 1 off and send the VO this long on the ground first (review item 1)')
    ap.add_argument('--drop-param-s', type=float, default=0.0,
                    help="drop vo_fc's PARAM_SETs this long from its nav request on (review item 2)")
    ap.add_argument('--fc-module', default='', help='vo_fc file to test (default: vo_fc_AI.py next to this script)')
    ap.add_argument('--fc-sacc', type=float, default=None, help='vo_fc --fc-sacc (default: the module default)')
    ap.add_argument('--vo-step-gate', type=float, default=3.0)
    ap.add_argument('--vo-step-gate-rel', type=float, default=0.3)
    ap.add_argument('--fc-drift-m', type=float, default=5.0)
    ap.add_argument('--fc-drift-pct', type=float, default=3.0)
    ap.add_argument('--fc-drift-n', type=int, default=3)
    ap.add_argument('--gps1-ref', action='store_true')
    ap.add_argument('--keep-gps1', action='store_true')
    ap.add_argument('--drift-mps', type=float, default=0.0)
    ap.add_argument('--drift-start', type=int, default=10)
    ap.add_argument('--jump-at', type=int, default=0)
    ap.add_argument('--jump-pre', type=int, default=0)
    ap.add_argument('--jump-m', type=float, default=111.0)
    ap.add_argument('--fill-steps', default='')
    ap.add_argument('--origin-ekf', action='store_true')
    ap.add_argument('--gpsinput-fail-at', type=int, default=0)
    ap.add_argument('--gpsinput-fail-s', type=float, default=5.0)
    ap.add_argument('--kill-companion-at', type=int, default=0)
    ap.add_argument('--fc-lua', default='')
    ap.add_argument('--drop-param-fallback-s', type=float, default=0.0)
    ap.add_argument('--drop-reply-fallback-s', type=float, default=0.0)
    ap.add_argument('--summary-only', action='store_true', help='only summarize / plot an existing --out')
    a = ap.parse_args()
    global VF
    if a.fc_module:
        import importlib.util
        spec = importlib.util.spec_from_file_location('vo_fc_tested', a.fc_module)
        VF = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(VF)
        print(f"testing {a.fc_module}", flush=True)
    if a.summary_only:
        summarize(a.out)
        return
    a.out = os.path.abspath(a.out)
    if a.fc_lua:
        a.fc_lua = os.path.abspath(a.fc_lua)        # SITL runs in <out>/sitl_run: a relative --defaults path would not load
    if a.instance and a.connect == 'tcp:127.0.0.1:5760':
        a.connect = f"tcp:127.0.0.1:{5760 + 10 * a.instance}"
    sim = Sim(a)
    try:
        sim.run()
    finally:
        sim.close()
    summarize(a.out, f"SITL --vo-to-fc {a.mode}, --fc-vel {a.fc_vel}" + "".join(f", {n} {v}" for n, v in a.param))


if __name__ == '__main__':
    main()
