"""Offline checks of the review 20261219b items against vo_fc.py (fake Pixhawk, synthetic time).
usage: python check_review2.py <gpsless_VO_image dir>"""
import math
import sys
from types import SimpleNamespace
from unittest.mock import patch
sys.path.insert(0, sys.argv[1])
import vo_fc_AI as fc

R = fc.EARTH_R
LAT0, LON0 = 25.0, 121.0
res = []


def check(name, ok, info=''):
    res.append((name, bool(ok)))
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {info}", flush=True)


def ll(n, e):
    return LAT0 + math.degrees(n / R), LON0 + math.degrees(e / (R * math.cos(math.radians(LAT0))))


def ne(lat, lon):
    return math.radians(lat - LAT0) * R, math.radians(lon - LON0) * R * math.cos(math.radians(LAT0))


class Sink:
    def __init__(s):
        s.sets, s.inputs, s.fail = [], [], False
    def gps_input_send(s, *a):
        if s.fail:
            raise OSError('serial write failed')
        s.inputs.append(a); s.last = a
    def param_set_send(s, ts, tc, n, v, t):
        s.sets.append((n.decode(), v))
    def param_request_read_send(s, *a):
        pass


class Pix:
    """Fake Pixhawk: applies PARAM_SETs (unless dropped) and answers (unless the reply is dropped)."""
    def __init__(s, snd):
        s.snd, s.params = snd, {'GPS_PRIMARY': 0.0, 'GPS_AUTO_SWITCH': 0.0}
        s.drop_write = s.drop_reply = False
    def tick(s):
        for n, v in s.snd.mav.sets:
            if not s.drop_write:
                s.params[n] = v
                if not s.drop_reply:
                    s.snd._hook(None, SimpleNamespace(get_type=lambda: 'PARAM_VALUE', param_id=n, param_value=v))
        s.snd.mav.sets.clear()
    def readback(s):
        for n, v in s.params.items():
            s.snd._hook(None, SimpleNamespace(get_type=lambda: 'PARAM_VALUE', param_id=n, param_value=v))


def sender(**kw):
    c = SimpleNamespace(message_hooks=[], target_system=1, target_component=1, mav=SimpleNamespace(srcSystem=1),
                        write=lambda b: None)
    s = fc.FcGpsSender(c, 'nav', params0={'GPS_PRIMARY': 0, 'GPS_AUTO_SWITCH': 1}, **kw)
    s.mav = Sink()
    s.pix = Pix(s)
    s.confirmed.update(GPS_PRIMARY=0.0, GPS_AUTO_SWITCH=0.0)
    return s


class Flight:
    """Drone flying north at 2 m/s; VO = truth (+ injected errors); EKF history = truth; GPS 1 = truth."""
    def __init__(s, s_, v=2.0):
        s.s, s.v, s.t, s.n = s_, v, 100.0, 0.0
        s.vo_off = [0.0, 0.0]
        s.gps1_off = [0.0, 0.0]
        s.gps1_trusted, s.gps1_state = True, 'GPS 1 trusted'
    def hist(s, t):
        lat, lon = ll(s.v * (t - 100.0), 0)
        s.s.fc_hist.append((t, lat, lon, s.v, 0.0))
        while s.s.fc_hist and s.s.fc_hist[0][0] < t - 5:
            s.s.fc_hist.popleft()
    def photo(s, good=True, filled=False, reset=False, takeoff=False, anchor=True, gps1=True, origin_ok=None):
        for k in range(5):                           # 5 Hz EKF history and sends in the second before the photo
            tt = s.t + 0.2 * k
            s.hist(tt)
            s.tick(tt)
        s.t += 1.0
        s.hist(s.t)
        n = s.v * (s.t - 100.0)
        lat, lon = ll(n + s.vo_off[0], s.vo_off[1])
        g = None
        if gps1:
            glat, glon = ll(n + s.gps1_off[0], s.gps1_off[1])
            g = (glat, glon, s.gps1_trusted, s.gps1_state)
        s.s.update(lat, lon, 50, s.t, 40, good=good, filled=filled, reset=reset, takeoff=takeoff,
                   anchor_locked=anchor, origin_ok=origin_ok, gps1=g)
        s.tick(s.t + 0.01)
    def tick(s, t):
        snd = s.s
        if snd.p is None:
            return
        try:
            snd._send(t + 0.25, snd.p, snd.v, snd.path_m, snd.n_fill_row, snd.n_good, snd.in_air,
                      list(snd.fc_hist), snd.v_step)
        except OSError:
            snd.n_err += 1
        snd._params_tick(t + 0.25)
        snd.pix.tick()
    def sent_ne(s):
        a = s.s.mav.last
        return ne(a[6] / 1e7, a[7] / 1e7)
    def true_n(s):
        return s.v * (s.t - 100.0)


def airborne(nav=True, **kw):
    s = sender(**kw)
    f = Flight(s)
    f.photo(reset=True, takeoff=True, good=False)
    for _ in range(8 if nav else 3):
        f.photo(anchor=nav)
    return s, f


print("== P0-1 position jumps")
s, f = airborne(nav=False)                              # before nav: anchor not locked yet
f.vo_off[0] += 111.0
f.photo(anchor=True)                                    # 111 m jump, flagged good by the VO
n_err = f.sent_ne()[0] - f.true_n()
check('111 m jump before nav: rejected, sent position not shifted, no nav request',
      s.n_reject == 1 and abs(n_err) < 3 and not s.nav_on, f"sent N error {n_err:.1f} m, reject '{s.last_reject}'")
for _ in range(6):
    f.photo(anchor=True)                                # the VO track stays offset by 111 m (accumulated)
n_err = f.sent_ne()[0] - f.true_n()
check('  ... next good steps continue from the accepted position (offset of the VO track not taken over)',
      abs(n_err) < 3 and s.mav.last[5] == 3, f"sent N error {n_err:.1f} m, fix {s.mav.last[5]}, nav {s.nav_on}")
s, f = airborne(nav=True)
check('  nav on before the post-nav jump', s.nav_on and s.confirmed.get('GPS_PRIMARY') == 1)
f.vo_off[0] += 111.0
f.photo()
n_err = f.sent_ne()[0] - f.true_n()
check('111 m jump during nav: rejected, sent position not shifted, nav stays', s.n_reject == 1 and abs(n_err) < 3
      and s.nav_on, f"sent N error {n_err:.1f} m")
s, f = airborne(nav=True)
for k in range(3):
    f.vo_off[1] += 6.0
    f.photo()
e_err = f.sent_ne()[1]
check('3 x 6 m outliers in a row (same direction): all 3 rejected and logged, sent position not shifted',
      s.n_reject == 3 and abs(e_err) < 3, f"sent E error {e_err:.1f} m, last reason '{s.last_reject}'")
check('  ... 3 rejections in a row = 3 s without a real step: still nav (obs timeout 4 s)', s.nav_on)
f.vo_off[1] += 6.0
f.photo()
f.photo(good=False)
f.tick(f.t + 1.0)
check('  ... a 4th rejection + a failure: no real step for > 4 s -> VO lost, back to GPS 1', not s.nav_on
      and s.mav.last[5] == 0, f"nav {s.nav_on}, fix {s.mav.last[5]}")
print(f"   gate reason example: {s.last_reject}")
v_ok = fc.step_gate((2.0, 0.0), 1.0, (2.0, 0.0), 3, 0.3)
v_turn = fc.step_gate((0.0, 4.0), 1.0, (2.0, 2.0), 3, 0.3)
check('gate keeps normal steps (2 m/s vs 2 m/s; turning 4 m/s E vs 2.8 m/s NE)', v_ok is None and v_turn is None)

print("== P0-2 drift vs GPS 1")
s, f = airborne(nav=False)
f.vo_off[0] = 20.0                                       # VO 20 m off GPS 1 (accumulated before)
s.p = (ll(f.true_n() + 20, 0)) + (50, f.t)
for _ in range(5):
    f.photo(anchor=True)
check('before nav: VO 20 m from a trusted GPS 1 -> no nav request', not s.nav_on,
      f"difference {s.drift_d:.1f} / limit {s.drift_lim:.1f} m")
s, f = airborne(nav=True)
for k in range(40):                                      # slow drift 0.5 m/s east (each step consistent)
    f.vo_off[1] += 0.5
    f.photo()
    if not s.nav_on:
        break
check('during nav: VO drifting 0.5 m/s from a trusted GPS 1 -> back to GPS 1', not s.nav_on,
      f"after {k + 1} s, difference {s.drift_d:.1f} / limit {s.drift_lim:.1f} m, reason '{s.nav_why}'")
s, f = airborne(nav=True)
f.gps1_off[0] = 30.0                                     # GPS 1 jumps 30 m (Gps1Gyro marks it untrusted)
f.gps1_trusted, f.gps1_state = False, 'GPS 1 jumped 30.0 m'
for _ in range(10):
    f.photo()
check('during nav: GPS 1 jumps 30 m (untrusted) -> NOT blamed on the VO, nav stays', s.nav_on,
      f"state '{s.gps1_state}'")
f.gps1_off[0], f.gps1_trusted, f.gps1_state = 0.0, True, 'GPS 1 trusted'
for _ in range(5):
    f.photo()
check('  ... GPS 1 back to normal: trusted again, VO consistent, nav stays', s.nav_on and not s._drift_bad(),
      f"difference {s.drift_d:.1f} m")
s, f = airborne(nav=True)
for _ in range(10):
    f.photo(gps1=False)                                  # GPS 1 no fix
check('during nav: GPS 1 no fix -> no decision from the difference, nav stays', s.nav_on)
f.vo_off[1] = 2.0
for _ in range(5):
    f.photo()
check('  ... GPS 1 back, VO 2 m off: nav stays', s.nav_on, f"difference {s.drift_d:.1f} m")

print("== P0-3 fallback really done")
# (a) write lost: the Pixhawk never applies GPS_PRIMARY 0; then the VO comes back
s, f = airborne(nav=True)
s.pix.drop_write = True
f.t += 4.0                                               # VO lost (no photos for 4 s)
for k in range(20):
    f.tick(f.t + 0.2 * k)
check('write lost: nav off requested, NOT confirmed, still engaged, GPS 2 no fix', not s.nav_on and s.engaged
      and 'GPS_PRIMARY' in s.pending and s.mav.last[5] == 0 and s.fc_state(f.t + 4) == 'unknown',
      f"Pixhawk GPS_PRIMARY {s.pix.params['GPS_PRIMARY']:g}, state {s.fc_state(f.t + 4)}")
f.t += 4.0
for _ in range(6):
    f.photo()                                            # VO recovers
check('  ... VO recovers while the switch is unconfirmed: GPS 2 stays NO FIX (not fed again), no new nav request',
      s.mav.last[5] == 0 and not s.nav_on, f"fix {s.mav.last[5]}")
s.pix.drop_write = False
for _ in range(3):
    f.photo()
check('  ... write gets through: confirmed back on GPS 1, GPS 2 still no fix (rest of the run)',
      not s.engaged and s.pix.params['GPS_PRIMARY'] == 0 and s.mav.last[5] == 0)
# (b) only the reply lost
s, f = airborne(nav=True)
s.pix.drop_reply = True
f.t += 4.0
for k in range(30):
    f.tick(f.t + 0.2 * k)
check('reply lost: Pixhawk switched, program says unconfirmed (engaged, keeps retrying)',
      s.pix.params['GPS_PRIMARY'] == 0 and s.engaged and 'GPS_PRIMARY' in s.pending)
s.pix.drop_reply = False
for k in range(30, 50):
    f.tick(f.t + 0.2 * k)
check('  ... reply gets through: confirmed', not s.engaged and not s.pending)
# (c) the Pixhawk reports the real primary (vo_failsafe.lua) and switched by itself
s, f = airborne(nav=True)
s.pix.params['GPS_PRIMARY'] = 0.0                        # the Lua script set it
s._hook(None, SimpleNamespace(get_type=lambda: 'NAMED_VALUE_FLOAT', name='GPSPRI', value=0.0))
s.pix.readback()
for _ in range(7):
    f.photo()
check('Pixhawk went back by itself (Lua): program follows (nav off), does NOT ask for the VO again',
      not s.nav_on and s.nav_dropped and s.pix.params['GPS_PRIMARY'] == 0, f"reason '{s.nav_why}'")
# (d) retry target follows the current state
s, f = airborne(nav=False)
s.pix.drop_write = True
for _ in range(5):
    f.photo(anchor=True)                                 # nav request, write lost
f.t += 4.0
for k in range(10):
    f.tick(f.t + 0.2 * k)                                # VO lost -> back requested while the VO request pending
sent1 = [v for n, v in s.mav.sets if n == 'GPS_PRIMARY']
s.mav.sets.clear()
for k in range(10, 30):
    f.tick(f.t + 0.2 * k)
check('retry after the state changed sends the CURRENT target (GPS_PRIMARY 0), never the old 1',
      all(v == 0 for v in [v for n, v in s.pix.snd.mav.sets if n == 'GPS_PRIMARY']) and not s.nav_on
      and s.pending.get('GPS_PRIMARY', {}).get('v') == 0)
# (e) GPS_INPUT sending fails
s, f = airborne(nav=True)
s.mav.fail = True
for k in range(20):
    f.tick(f.t + 0.2 * k)
check('GPS_INPUT fails for > 2.5 s: nav off requested (the Pixhawk loses GPS 2 anyway), params still sent',
      not s.nav_on and s.pix.params['GPS_PRIMARY'] == 0, f"{s.n_err} send errors")

print("== P1 start-up")
params = {}
def read(c, names, *a):
    return {n: params[n] for n in names if n in params}
def write(c, vals, *a):
    out = {}
    for n, v in vals.items():
        if n in params.get('_fail', ()):
            continue
        params[n] = float(v); out[n] = float(v)
    return out
with patch.object(fc, 'read_params', side_effect=read), patch.object(fc, 'write_params', side_effect=write), \
        patch.object(fc, 'restore_params', side_effect=lambda why: write(None, fc.PARAM_GUARD['orig']) and
                     fc.PARAM_GUARD.update(restored=True)):
    base = dict(GPS_AUTO_SWITCH=1.0, GPS_PRIMARY=0.0, GPS2_TYPE=14.0, EK3_SRC1_POSXY=3.0, EK3_SRC1_VELXY=3.0)
    for name, change, want_ok in [('normal', {}, True), ('GPS2_TYPE 1', {'GPS2_TYPE': 1.0}, False),
                                  ('GPS2_TYPE unreadable', {'GPS2_TYPE': None}, False),
                                  ('EK3_SRC1_POSXY 0', {'EK3_SRC1_POSXY': 0.0}, False),
                                  ('GPS_PRIMARY unreadable', {'GPS_PRIMARY': None}, False)]:
        params.clear(); params.update(base); params.update(change)
        for k in [k for k, v in params.items() if v is None]:
            del params[k]
        p0, ok = fc.fc_check(None, 'nav')
        check(f"fc_check nav, {name}: allowed {ok}", ok == want_ok and (ok or params.get('GPS_AUTO_SWITCH') == 1.0),
              f"GPS_AUTO_SWITCH now {params.get('GPS_AUTO_SWITCH')}")
    params.clear(); params.update(base); params['GPS_PRIMARY'] = 1.0; params['GPS_AUTO_SWITCH'] = 0.0
    params['_fail'] = ('GPS_PRIMARY',)                    # partial write: AUTO_SWITCH ok, PRIMARY not confirmed
    p0, ok = fc.fc_check(None, 'nav')
    check('partial write (GPS_PRIMARY not confirmed): refused and the written GPS_AUTO_SWITCH put back',
          not ok and params['GPS_AUTO_SWITCH'] == 1.0, f"{ {k: v for k, v in params.items() if k.startswith('GPS_')} }")

print(f"\n{sum(ok for _, ok in res)}/{len(res)} passed")
for n, ok in res:
    if not ok:
        print("FAILED:", n)
