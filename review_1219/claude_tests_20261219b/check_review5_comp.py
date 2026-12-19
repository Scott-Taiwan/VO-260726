"""Offline acceptance tests of mailbox 005 (ChatGPT, 2026-12-20 00:29): FcGpsSender._comp() must check every raw
Pixhawk history segment that overlaps the interpolated interval, also the ones that cross its ends (outer point far
outside the old +-0.6 s selection window), with t1 < t0 too; when the history cannot be trusted the VO velocity
path is used, the final packet is right and the following packets recover without a jump.
Fake Pixhawk, synthetic time (harness of check_review2b.py). usage: python -B check_review5_comp.py <gpsless_VO_image dir>"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
src = (HERE / 'check_review2b.py').read_text(encoding='utf8').split('print("== P0-1')[0]
exec(compile(src, str(HERE / 'check_review2b.py'), 'exec'))      # check, ll, ne, Sink, Pix, sender, Flight, airborne

V = 2.0                                                          # Flight: north at 2 m/s, truth n = V * (t - 100)


def pt(f, t, jump=0.0, v=V):
    """one Pixhawk history sample at t: the truth (+ jump m north)"""
    return (t, *ll(V * (t - 100.0) + jump, 0), v, 0.0)


def dense(f, t_a, t_b, step=0.2, jump_from=None, jump=0.0):
    out, t = [], t_a
    while t <= t_b + 1e-9:
        out.append(pt(f, t, jump if jump_from is not None and t >= jump_from else 0.0))
        t = round(t + step, 6)
    return out


def comp_n(s, h, t0, t1):
    c, why = s._comp(h, t0, t1, 25.0)
    return (None if c is None else round(c[0], 3)), why


print("== _comp(): which raw segments are checked")
s, f = airborne()
t = f.t
cases = [
    # name, history, t0, t1, expect None (rejected), expected north m if accepted
    ("005 reproduction: left point 0.9 s before the interval, 22 m reset in the 1.1 s gap",
     [pt(f, t - .9, -0.0), pt(f, t + .2, 22.4 - 0.0)], t, t + .2, True, None),
    ("right end outside: point 0.8 s after the interval, gap 1.05 s",
     [pt(f, t - .05), pt(f, t + 1.0, 22.0)] + [pt(f, t + 1.2, 22.0)], t, t + .2, True, None),
    ("both ends outside: one segment t-0.7 .. t+0.9 spans the whole interval",
     [pt(f, t - .7), pt(f, t + .9, 22.0)], t, t + .2, True, None),
    ("left end outside, short segment (0.55 s) but 22 m reset inside it",
     [pt(f, t - .3), pt(f, t + .25, 22.0)], t, t + .2, True, None),
    ("dense 5 Hz normal history: Pixhawk displacement used",
     dense(f, t - 2, t + .4), t, t + .2, False, 0.4),
    ("dense history, reset 1.4 s BEFORE the interval (not overlapping): still used",
     dense(f, t - 2, t + .4, jump_from=t - 1.4, jump=22.0), t, t + .2, False, 0.4),
    ("t1 < t0 (photo newer than now - lag), dense normal: negative displacement used",
     dense(f, t - 2, t + .4), t + .2, t, False, -0.4),
    ("t1 < t0 with the 1.1 s gap and reset: rejected",
     [pt(f, t - .9), pt(f, t + .2, 22.4)], t + .2, t, True, None),
    ("history out of time order inside the interval: rejected",
     [pt(f, t - .2), pt(f, t + .15), pt(f, t + .05), pt(f, t + .4)], t, t + .2, True, None),
    ("interval exactly on samples (t0, t1 are history times), dense normal",
     dense(f, t - 1, t + 1), t - .2, t + .2, False, 0.8),
]
for name, h, t0, t1, rej, want in cases:
    c, why = comp_n(s, h, t0, t1)
    ok = (c is None) if rej else (c is not None and abs(c - want) < 0.02)
    check(name, ok, f"comp N {c}, '{why}'")

print("== end to end: final packet and recovery")
s, f = airborne()
t = f.t
h = [pt(f, t - .9), pt(f, t + .2, 22.4)]
s._send(t + .4, s.p, s.v, s.path_m, s.n_fill_row, s.n_good, s.in_air, h, s.v_step)
e = f.sent_ne()[0] - f.true_n()
check("005 reproduction through _send: about VO velocity x 0.2 s (0.4 m) sent, not 4.4 m",
      abs(e - 0.4) < 0.1 and s.mav.last[5] == 3, f"sent N - photo N {e:.3f} m, fix {s.mav.last[5]}, '{s.comp_why}'")
last = f.sent_ne()[0]
# the next packets: the normal (dense) Pixhawk history of the Flight comes back
steps, errs, fixes = [], [], []
for k in range(1, 11):
    tt = t + 0.2 * k
    f.hist(tt)
    f.tick(tt)
    n = f.sent_ne()[0]
    steps.append(n - last)
    last = n
    errs.append(n - V * (tt + 0.25 - 0.2 - 100.0))
    fixes.append(s.mav.last[5])
check("recovery: next 10 packets fix 3, sent within 0.3 m of the truth at now - lag",
      all(x == 3 for x in fixes) and max(abs(x) for x in errs) < 0.3,
      f"max error {max(abs(x) for x in errs):.2f} m, fixes {set(fixes)}")
check("recovery: no packet-to-packet jump (each step about V x 0.2 s = 0.4 m)",
      max(abs(x - 0.4) for x in steps[1:]) < 0.3 and abs(steps[0]) < 1.0,
      f"steps {[round(x, 2) for x in steps]}")
check("recovery: Pixhawk compensation used again (comp_why cleared)", s.comp_why == '', f"'{s.comp_why}'")
check("nav still on (one unusable compensation is not a VO failure)", s.nav_on, f"nav {s.nav_on}")

print(f"{sum(ok for _, ok in res)}/{len(res)} passed")
