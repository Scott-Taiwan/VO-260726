"""Mailbox 003 (ChatGPT, 2026-12-19 23:56): an UNTRUSTED GPS 1 must not make the take-off origin. Acceptance test
on the REAL path vo_fc_AI.main() -> LiveVOtoMP._process -> vo_cap_AI.LiveVO._process -> LiveVOtoMP._row ->
FcGpsSender.update: the real 20261219 CAM1 photos 96-150 (take-off = shot 105) and the flight's Pixhawk BIN, with
the GPS_RAW_INT messages altered per scenario (few satellites, bad h_acc, jump, loss / recovery, unknown fields).
FcGpsSender is not started (no thread, nothing sent); its update() calls are recorded and then replayed into a
synthetic-time sender with the heading anchor forced locked, to see whether nav (GPS_PRIMARY 1) would be asked
(it may be dropped again later by the VO-GPS 1 drift monitor: that is not what this test checks).
usage: python -B check_review3_origin.py <gpsless_VO_image dir> [run folder]
"""
import csv
import contextlib
import io
import math
import os
import sys

REPO = os.path.abspath(sys.argv[1])
RUN = sys.argv[2] if len(sys.argv) > 2 else os.path.join(REPO, 'photo_obtained', '20261219_093042_vo_camboth')
BIN = os.path.join(REPO, 'flight_analysis_20261219', 'pixhawk_log18_20261219.bin')
sys.path.insert(0, REPO)
import cv2
from pymavlink import mavutil
import vo_cap_AI as P
import vo_fc_AI as VF
import camera_calib

P.rename_photo = lambda folder, name, new: name           # never touch the photos
LIVE0 = P.LiveVO                                          # vo_fc_AI.main() replaces it by its subclass each run
SHOTS = range(96, 151)
T0 = 542.446                                              # Pixhawk time of the take-off photo (shot 105)


class Msg:
    def __init__(s, t, **k):
        s.t = t
        s.__dict__.update(k)

    def get_type(s):
        return s.t


class FakeMav:
    srcSystem = 1

    def __getattr__(self, n):                             # every *_send: nothing goes anywhere
        return lambda *a, **k: None


class FakeConn:
    def __init__(s):
        s.message_hooks, s.target_system, s.target_component, s.mav = [], 1, 1, FakeMav()

    def write(s, b):
        pass


base = []                                                 # (t, kind, fields) from the BIN, once
m = mavutil.mavlink_connection(BIN)
rp = (0.0, 0.0)
while True:
    x = m.recv_match(type=['ATT', 'IMU', 'GPS'], blocking=False)
    if x is None:
        break
    t = x.TimeUS / 1e6
    if t < T0 - 25 or t > T0 + 60:
        if x.get_type() == 'ATT':
            rp = (math.radians(x.Roll), math.radians(x.Pitch))
        continue
    if x.get_type() == 'ATT':
        rp = (math.radians(x.Roll), math.radians(x.Pitch))
    elif x.get_type() == 'IMU' and x.I == 0:
        base.append((t, 'ATTITUDE', dict(time_boot_ms=int(t * 1000), roll=rp[0], pitch=rp[1], rollspeed=x.GyrX,
                                         pitchspeed=x.GyrY, yawspeed=x.GyrZ)))
    elif x.get_type() == 'GPS' and x.I == 0:
        base.append((t + 0.1, 'GPS_RAW_INT', dict(time_usec=int(t * 1e6), fix_type=x.Status,
                                                  lat=int(round(x.Lat * 1e7)), lon=int(round(x.Lng * 1e7)),
                                                  vel=int(x.Spd * 100), cog=int(x.GCrs * 100),
                                                  satellites_visible=int(x.NSats), h_acc=800)))
base.sort(key=lambda z: z[0])
photos = [r for r in csv.DictReader(open(os.path.join(RUN, 'photo_log.csv'))) if r['cam'] == '1'
          and int(r['shot']) in SHOTS]
files = {r['shot']: r['file'] for r in csv.DictReader(open(os.path.join(RUN, 'vo_log.csv')))}
cal = os.path.join(RUN, 'calib_cam1_used.json')
print(f"{len(base)} Pixhawk messages, photos {SHOTS.start}-{SHOTS.stop - 1}, take-off shot 105 (t {T0})")


def run(alter):
    """one scenario through vo_fc_AI.main(); alter(t, fields) -> fields (changed) or 'drop'."""
    rec, logs = [], io.StringIO()
    upd0, start0, check0 = VF.FcGpsSender.update, VF.FcGpsSender.start, VF.fc_check

    def upd(self, *a, **k):
        rec.append((a, dict(k)))
        return upd0(self, *a, **k)
    VF.FcGpsSender.update, VF.FcGpsSender.start = upd, lambda self: None
    VF.fc_check = lambda conn, mode, vel='vo': ({'GPS2_TYPE': 14, 'GPS_AUTO_SWITCH': 1.0, 'GPS_PRIMARY': 0.0,
                                                 'EK3_SRC1_POSXY': 3, 'EK3_SRC1_VELXY': 3}, True)
    msgs = []
    for t, kind, fl in base:
        if kind == 'GPS_RAW_INT':
            fl = alter(t, dict(fl))
            if fl == 'drop':
                fl = dict(time_usec=int(t * 1e6), fix_type=1, lat=0, lon=0, vel=0, cog=0, satellites_visible=0)
        msgs.append((t, Msg(kind, **fl)))

    def driver():
        conn = P.connect_pixhawk('replay', 57600, 10, 20)
        c = camera_calib.load_calib(cal)
        c['path'] = cal
        out = os.path.join(os.environ.get('TEMP', '.'), 'check_review3_origin_out')
        os.makedirs(out, exist_ok=True)
        vo = P.LiveVO({1: c}, {0: 'body', 1: 'body'}, {0: -7.0, 1: -7.0}, 0.3, 2000, 70.0, 20,
                      os.path.join(out, 'vo_log.csv'), heading='image', anchor_frames=20, anchor_min_alt=10.0,
                      anchor_min_speed=1.0, out_dir=out, origin_reset_alt=2.0, fail_yaw_bridge=True,
                      fail_fill=True, fill_max_s=3.0)
        k = 0
        for r in photos:
            tb = int(r['shot_time_boot_ms']) / 1000.0
            while k < len(msgs) and msgs[k][0] <= tb + 0.6:
                for h in conn.message_hooks:
                    h(conn, msgs[k][1])
                k += 1
            att = {'roll': float(r['roll_deg']), 'pitch': float(r['pitch_deg']), 'yaw': float(r['yaw_deg']),
                   'rollspeed': float(r['rollspeed_dps']), 'pitchspeed': float(r['pitchspeed_dps']),
                   'yawspeed': float(r['yawspeed_dps']), 'time_boot_ms': int(r['shot_time_boot_ms'])}
            st = {'att': att, 'pos': (float(r['lat']), float(r['lon']), float(r['alt_msl_m']), float(r['rel_alt_m'])),
                  'gim': None, 'shot_time_boot_ms': int(r['shot_time_boot_ms'])}
            gray = cv2.imread(os.path.join(RUN, files[r['shot']]), cv2.IMREAD_GRAYSCALE)
            vo._process(1, int(r['shot']), os.path.basename(files[r['shot']]), gray, st, tb + 1.8e9)
        vo.fcsv.close()

    P.connect_pixhawk, P.main, P.LiveVO = (lambda *a, **k: FakeConn()), driver, LIVE0
    sys.argv = ['vo_fc_AI.py', '--vo-to-fc', 'nav', '--mp-cam', '1']
    try:
        with contextlib.redirect_stdout(logs):
            VF.main()
    finally:
        VF.FcGpsSender.update, VF.FcGpsSender.start, VF.fc_check = upd0, start0, check0
    return rec, logs.getvalue()


def nav_from(rec):
    """replay the recorded update() calls into a synthetic-time sender (anchor forced locked): nav asked?"""
    from types import SimpleNamespace
    c = SimpleNamespace(message_hooks=[], target_system=1, target_component=1, mav=SimpleNamespace(srcSystem=1),
                        write=lambda b: None)
    s = VF.FcGpsSender(c, 'nav', params0={'GPS_PRIMARY': 0, 'GPS_AUTO_SWITCH': 1})
    sets = []
    s.mav = SimpleNamespace(gps_input_send=lambda *a: None, param_request_read_send=lambda *a: None,
                            param_set_send=lambda ts, tc, n, v, t: sets.append((n.decode(), v)))
    s.confirmed.update(GPS_PRIMARY=0.0, GPS_AUTO_SWITCH=0.0)
    nav0 = s._nav

    def nav_rec(on, why, now):                     # the write itself goes out from _params_tick (not run here)
        sets.append(('GPS_PRIMARY', 1.0 if on else 0.0))
        return nav0(on, why, now)
    s._nav = nav_rec
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        for a, k in rec:
            k = dict(k, anchor_locked=1)
            s.update(*a, **k)
            t = a[3]
            for j in range(5):
                s._send(t + 0.6 + 0.2 * j, s.p, s.v, s.path_m, s.n_fill_row, s.n_good, s.in_air, [], s.v_step)
    if os.environ.get('NAVLOG'):
        print('\n'.join(l for l in buf.getvalue().splitlines() if 'FC:' in l and 'VO OK' not in l)[:3000])
    return s.nav_on, sets


res = []


def check(name, ok, info=''):
    res.append((name, bool(ok)))
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {info}", flush=True)


def origin_rows(rec):
    """[(t_shot_rel, origin_ok, gps1 state text)] of the take-off (origin) updates; and origin_ok of the last row"""
    o = [(round(a[3] - 1.8e9 - T0, 1), k.get('origin_ok'), (k.get('gps1') or (0, 0, None, 'no GPS 1'))[3])
         for a, k in rec if k.get('takeoff')]
    return o, rec[-1][1].get('origin_ok') if rec else None


SC = [
    ('normal', lambda t, f: f, True, True),
    ('4 satellites all the time', lambda t, f: dict(f, satellites_visible=4), False, False),
    ('h_acc 50 m all the time', lambda t, f: dict(f, h_acc=50000), False, False),
    ('GPS 1 jumps 30 m north 3 s before take-off (stays)',
     lambda t, f: dict(f, lat=f['lat'] + (int(30 / 111320 * 1e7) if t > T0 - 3 else 0)), False, False),
    ('satellites unknown (255)', lambda t, f: dict(f, satellites_visible=255), False, False),
    ('h_acc unknown (0): not used, trusted on the other criteria', lambda t, f: dict(f, h_acc=0), True, True),
    ('4 satellites until 8 s after take-off, then 12: origin taken again',
     lambda t, f: dict(f, satellites_visible=4 if t < T0 + 8 else 12), 'retake', True),
    ('GPS 1 lost T0-12..T0-2 s (take-off in the 10 s recovery), trusted 8 s later: origin taken again',
     lambda t, f: 'drop' if T0 - 12 < t < T0 - 2 else f, 'retake', True),
    ('trusted origin, then GPS 1 lost from 5 s after take-off: origin stays usable',
     lambda t, f: 'drop' if t > T0 + 5 else f, True, True),
]
if os.environ.get('ONLY'):
    SC = [SC[int(i)] for i in os.environ['ONLY'].split(',')]
for name, alter, want_first, want_nav in SC:
    rec, log = run(alter)
    o, last = origin_rows(rec)
    nav, sets = nav_from(rec)
    first = o[0][1] if o else None
    if want_first == 'retake':
        ok = len(o) >= 2 and o[0][1] is False and o[-1][1] is True and last is True
    else:
        ok = bool(o) and first is want_first and last is want_first
    asked = ('GPS_PRIMARY', 1.0) in sets           # nav may later be dropped again by the drift monitor (correct)
    ok = ok and asked == want_nav
    check(f"{name}: origin rows {o}, last origin_ok {last}, nav asked {asked} (on at end {nav})", ok,
          f"[{'; '.join(l.strip() for l in log.splitlines() if 'origin' in l.lower() or 'reference =' in l)[:400]}]")
print(f"{sum(ok for _, ok in res)}/{len(res)} passed")
