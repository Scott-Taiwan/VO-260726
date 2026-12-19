"""Offline acceptance tests of mailbox 002 (ChatGPT, 2026-12-19 23:55): two P0 against vo_fc_AI.FcGpsSender.
  A  final position compensation must not let a Pixhawk (EKF) position jump / reset through
  B  no nav request (GPS_PRIMARY 1) unless GPS_INPUT is really going out
Fake Pixhawk, synthetic time (harness of check_review2b.py). usage: python -B check_review2c.py <gpsless_VO_image dir>"""
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
src = (HERE / 'check_review2b.py').read_text(encoding='utf8').split('print("== P0-1')[0]
exec(compile(src, str(HERE / 'check_review2b.py'), 'exec'))      # check, ll, ne, Sink, Pix, sender, Flight, airborne


def record_sets(s):
    """keep every PARAM_SET of the run (the fake Pixhawk clears its list)."""
    s.all_sets = []
    f0 = s.mav.param_set_send

    def ps(ts, tc, n, v, t):
        s.all_sets.append((n.decode(), v))
        return f0(ts, tc, n, v, t)
    s.mav.param_set_send = ps


def sent_track(s, f, secs, step=0.2):
    """run secs of 5 Hz sends at the current photo; [(t, sent N - true N, fix)]"""
    out = []
    for k in range(int(secs / step)):
        t = f.t + step * (k + 1)
        f.hist(t)
        f.tick(t)
        a = s.mav.last
        out.append((t, ne(a[6] / 1e7, a[7] / 1e7)[0] - f.v * (t + 0.25 - 0.2 - 100.0), a[5]))
    return out


def ekf_reset(s, jump_n, at_t, vel_spike=False):
    """EKF position reset at at_t: every Pixhawk history sample from then on is jump_n m further north. The
    Flight keeps adding samples, so shift them as they come (patch Flight.hist)."""
    f0 = Flight.hist

    def hist(fl, t):
        f0(fl, t)
        if t >= at_t:
            tt, lat, lon, vn, ve = s.fc_hist[-1]
            lat2, lon2 = ll(ne(lat, lon)[0] + jump_n, ne(lat, lon)[1])
            spike = vel_spike and abs(t - at_t) < 1e-6
            s.fc_hist[-1] = (tt, lat2, lon2, (2.5 * jump_n / 0.2) if spike else vn, ve)
    return hist


print("== A  position compensation (EKF reset / glitch / gap)")
# A0: ChatGPT's reproduction (one sample 111 m ahead, velocity 2 m/s)
s, f = airborne()
s.fc_hist.append((f.t + .2, *ll(f.true_n() + 111.4, 0), 2., 0.))
f.tick(f.t + .15)
e = f.sent_ne()[0] - f.true_n() - .4
check("A0 002 reproduction: 111 m Pixhawk sample 0.2 s later -> NOT sent", abs(e) < 3 and s.nav_on,
      f"sent N error {e:.2f} m, fix {s.mav.last[5]}, nav {s.nav_on}, '{s.comp_why}'")

HIST0 = Flight.hist
for when in ('before nav', 'during nav'):
    Flight.hist = HIST0
    s, f = airborne(nav=(when == 'during nav'))
    record_sets(s)
    Flight.hist = ekf_reset(s, 111.0, f.t + 0.4)
    try:
        tr = []
        for i in range(6):
            tr += sent_track(s, f, 0.8)
            f.photo(anchor=True)
        tr += sent_track(s, f, 0.8)
    finally:
        Flight.hist = HIST0
    errs = [abs(x[1]) for x in tr if x[2] == 3]
    jumps = [abs(b[1] - a[1]) for a, b in zip(tr, tr[1:]) if a[2] == 3 and b[2] == 3]
    check(f"A1 EKF reset +111 m {when}: no sent jump, no reverse jump afterwards, fix 3 kept",
          errs and max(errs) < 3 and max(jumps) < 1.5,
          f"max |sent - true| {max(errs):.2f} m, max packet-to-packet change {max(jumps):.2f} m, "
          f"{s.n_comp_bad} compensations not from the Pixhawk, nav {s.nav_on}")
    if when == 'before nav':
        check("A1  ... nav still taken normally after the reset (GPS_PRIMARY 1 once)",
              s.nav_on and s.all_sets.count(('GPS_PRIMARY', 1)) == 1, f"sets {s.all_sets}")
    else:
        check("A1  ... nav stays (the VO is fine, only the EKF reset)", s.nav_on and s.all_sets == [], f"sets {s.all_sets}")
# restore the original Flight.hist
exec(compile(src, str(HERE / 'check_review2b.py'), 'exec'))

# A2: one-sample glitch (jumps 50 m and back) during nav
s, f = airborne()
f0 = Flight.hist
t_g = f.t + 0.4


def hist_glitch(fl, t):
    f0(fl, t)
    if abs(t - t_g) < 1e-6:
        tt, lat, lon, vn, ve = s.fc_hist[-1]
        s.fc_hist[-1] = (tt, *ll(ne(lat, lon)[0] + 50.0, 0), vn, ve)


Flight.hist = hist_glitch
tr = sent_track(s, f, 1.6)
f.photo()
tr += sent_track(s, f, 0.8)
Flight.hist = f0
errs = [abs(x[1]) for x in tr if x[2] == 3]
check("A2 one Pixhawk sample 50 m off and back (glitch): never sent", max(errs) < 3 and s.nav_on,
      f"max |sent - true| {max(errs):.2f} m")

# A3: gap in the Pixhawk history (link stall 1.2 s): VO velocity, no jump
s, f = airborne()
t0 = f.t
for k in range(1, 9):
    if not (0.2 < k * 0.2 < 1.4):
        f.hist(t0 + 0.2 * k)
    f.tick(t0 + 0.2 * k)
e = f.sent_ne()[0] - (f.v * (t0 + 1.6 + 0.25 - 0.2 - 100.0))
check("A3 Pixhawk history gap 1.2 s: VO velocity used, no jump", abs(e) < 3 and s.nav_on,
      f"sent N error {e:.2f} m, '{s.comp_why}'")

# A4: reset WITH a matching velocity spike (passes the history check): the final check stops it, no reverse jump
s, f = airborne()
Flight.hist = ekf_reset(s, 111.0, f.t + 0.4, vel_spike=True)
tr = sent_track(s, f, 0.8)
f.photo()
tr += sent_track(s, f, 1.0)
f.photo()
tr += sent_track(s, f, 0.6)
exec(compile(src, str(HERE / 'check_review2b.py'), 'exec'))
bad3 = [x for x in tr if x[2] == 3 and abs(x[1]) > 3]
check("A4 reset + velocity spike: final check -> those packets NO FIX, no 111 m with fix 3, nav stays",
      not bad3 and any(x[2] == 0 for x in tr) and s.nav_on and s.n_cont_bad > 0,
      f"{s.n_cont_bad} packets withheld, fix-3 packets > 3 m off: {len(bad3)}, last fix {tr[-1][2]}")
check("A4  ... afterwards fix 3 again and consistent (no reverse jump)", tr[-1][2] == 3 and abs(tr[-1][1]) < 3,
      f"last sent N error {tr[-1][1]:.2f} m")

# A5: inconsistency that does not go away (bad compensation source) -> nav off after --fc-timeout-s
s, f = airborne()
record_sets(s)
c0 = s._comp
k = [0]


def comp_bad(hist, t0, t1, lat):
    k[0] += 1
    r, w = c0(hist, t0, t1, lat)
    return ((r[0] + 20.0 * k[0], r[1]), '') if r else (r, w)


s._comp = comp_bad
i0 = len(s.mav.inputs)
for _ in range(4):
    f.photo()
p3 = [(a[0] / 1e6, ne(a[6] / 1e7, a[7] / 1e7)[0]) for a in s.mav.inputs[i0:] if a[5] == 3]
dmax = max([abs((n2 - n1) - f.v * (t2 - t1)) for (t1, n1), (t2, n2) in zip(p3, p3[1:])] or [0.0])
check("A5 sent position inconsistent for > --fc-timeout-s: nav OFF, GPS_PRIMARY 0 requested, no fix 3 jump sent",
      not s.nav_on and ('GPS_PRIMARY', 0) in s.all_sets and 'inconsistent' in s.nav_why and dmax < 3,
      f"reason '{s.nav_why}', sets {s.all_sets}, {len(p3)} fix-3 packets, max unexplained step {dmax:.2f} m")

print("== B  GPS_INPUT failures and the nav request")
# B1: every GPS_INPUT fails from the first packet
s = sender()
record_sets(s)
s.mav.fail = True
f = Flight(s)
f.photo(reset=True, takeoff=True, good=False, origin_ok=True)
for _ in range(12):
    f.photo()
check("B1 GPS_INPUT fails from the first packet: never GPS_PRIMARY 1, nav off",
      not s.nav_on and ('GPS_PRIMARY', 1) not in s.all_sets and s.pix.params['GPS_PRIMARY'] == 0,
      f"{s.n_err} errors, t_send_ok {s.t_send_ok}, sets {s.all_sets}")
s.mav.fail = False
for _ in range(3):
    f.photo()
check("B1  ... GPS_INPUT works again: nav after NAV_SEND_OK_N packets in a row, GPS_PRIMARY 1 once",
      s.nav_on and s.all_sets.count(('GPS_PRIMARY', 1)) == 1, f"sets {s.all_sets}")

# B2: exactly the packet that would take over fails
s = sender()
record_sets(s)
f = Flight(s)
f.photo(reset=True, takeoff=True, good=False, origin_ok=True)
for _ in range(7):
    f.photo(anchor=False)                            # ready except the anchor
n0 = [0]
send0 = s.mav.gps_input_send


def gi_once(*a):
    if s.n_good >= s.nav_after and s.anchor_ok and n0[0] == 0:
        n0[0] = 1
        raise OSError('serial write failed (the take-over packet)')
    return send0(*a)


s.mav.gps_input_send = gi_once
for k in range(5):                                   # anchor locks: the first send after it fails
    f.photo(anchor=True) if k == 0 else None
    if k == 0:
        nav_after_fail = s.nav_on
check("B2 the take-over packet fails: no nav request on it", n0[0] == 1 and not nav_after_fail,
      f"nav right after the failed packet: {nav_after_fail}")
f.photo()
f.photo()
check("B2  ... nav after the next packets went out, GPS_PRIMARY 1 sent once",
      s.nav_on and s.all_sets.count(('GPS_PRIMARY', 1)) == 1, f"sets {s.all_sets}")

# B3: GPS_INPUT fails after nav (longer than --fc-timeout-s), then recovers
s, f = airborne()
record_sets(s)
s.mav.fail = True
for _ in range(4):
    f.photo()
check("B3 GPS_INPUT fails 4 s after nav: nav OFF, GPS_PRIMARY 0 requested", not s.nav_on and
      ('GPS_PRIMARY', 0) in s.all_sets, f"reason '{s.nav_why}'")
s.mav.fail = False
for _ in range(6):
    f.photo()
check("B3  ... GPS_INPUT recovers: GPS 2 stays NO FIX, no new GPS_PRIMARY 1 (write sequence 0 only)",
      not s.nav_on and s.mav.last[5] == 0 and s.all_sets.count(('GPS_PRIMARY', 1)) == 0
      and s.pix.params['GPS_PRIMARY'] == 0, f"sets {s.all_sets}, fix {s.mav.last[5]}")

# B4: one failed packet during nav (shorter than the timeout): nav stays
s, f = airborne()
record_sets(s)
n1 = [0]
send1 = s.mav.gps_input_send


def gi_one(*a):
    if n1[0] == 0:
        n1[0] = 1
        raise OSError('one write failed')
    return send1(*a)


s.mav.gps_input_send = gi_one
f.photo()
f.photo()
check("B4 one GPS_INPUT failure during nav (< timeout): nav stays, no parameter write", s.nav_on and s.all_sets == [],
      f"sets {s.all_sets}")

print(f"{sum(ok for _, ok in res)}/{len(res)} passed")
