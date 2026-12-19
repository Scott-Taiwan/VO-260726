"""ChatGPT review_1219/check.py scenarios, run against the modified vo_fc.FcGpsSender (no Pixhawk).
Sink records GPS_INPUT and PARAM_SET; ack() plays the Pixhawk's PARAM_VALUE reply."""
import sys
from types import SimpleNamespace
sys.path.insert(0, sys.argv[1])
import vo_fc_AI as fc


class Sink:
    def __init__(s): s.sets, s.reads = [], []
    def gps_input_send(s, *a): s.last = a
    def param_set_send(s, ts, tc, n, v, t): s.sets.append((n.decode(), v))
    def param_request_read_send(s, ts, tc, n, i): s.reads.append(n.decode())


def sender(**kw):
    c = SimpleNamespace(message_hooks=[], target_system=1, target_component=1, mav=SimpleNamespace(srcSystem=1),
                        write=lambda b: None)
    s = fc.FcGpsSender(c, 'nav', params0={'GPS_PRIMARY': 0, 'GPS_AUTO_SWITCH': 1}, **kw)
    s.mav = Sink()
    return s


def ack(s):                                   # the Pixhawk answers every PARAM_SET sent so far
    for n, v in s.mav.sets:
        s._hook(None, SimpleNamespace(get_type=lambda: 'PARAM_VALUE', param_id=n, param_value=v))
    s.mav.sets.clear()


def tick(s, t, h=(), acks=True):
    s._send(t, s.p, s.v, s.path_m, s.n_fill_row, s.n_good, s.in_air, list(h), s.v_step)
    s._params_tick(t)
    if acks:
        ack(s)


res = []
def check(name, ok, info=''):
    res.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {info}")


s = sender()
for i in range(7):
    s.update(25, 121, 10, 100 + i, 0, reset=i == 0, anchor_locked=False)
    tick(s, 100 + i)
check('1 ground: nav off, GPS2 fix 3 (arming), no param change', not s.nav_on and s.mav.last[5] == 3 and not s.mav.sets)
for i in range(7):
    s.update(25, 121, 13, 110 + i, 3, reset=i == 0, takeoff=i == 0, good=i != 0, anchor_locked=i == 6)
    tick(s, 110 + i, acks=False)
    if i == 5:
        check('1 before anchor: nav off', not s.nav_on)
check('2 nav request: PRIMARY 1 sent, not yet confirmed', s.nav_on and s.engaged and ('GPS_PRIMARY', 1.0) in s.mav.sets
      and 'GPS_PRIMARY' in s.pending, f"sets {s.mav.sets}")
ack(s); tick(s, 116.8)
check('2 nav on confirmed', s.confirmed.get('GPS_PRIMARY') == 1.0 and not s.pending, f"{s.confirmed}")
for i in range(1, 4):
    s.update(25, 121, 13, 116 + i, 3, good=False, filled=True)
    tick(s, 116 + i, acks=False)
tick(s, 120.5, acks=False)
check('3 fills only: no fix 4.5 s after the last real step (was fix 3 at 5.4 s)', s.mav.last[5] == 0 and not s.nav_on,
      f"fix {s.mav.last[5]}, nav {s.nav_on}")
# Pixhawk does NOT answer the back-to-GPS-1 request for 20 s
for i in range(100):
    tick(s, 121 + 0.2 * i, acks=False)
n_sets = len(s.mav.sets)
check('2 no ACK: still pending and engaged after 20 s, retried', bool(s.pending) and s.engaged and n_sets > 10,
      f"{n_sets} PARAM_SET, pending {list(s.pending)}")
ack(s); tick(s, 142)
check('2 ACK arrives: back on GPS 1 confirmed', not s.engaged and not s.pending, f"confirmed {s.confirmed}")
for i in range(7):
    s.update(25, 121, 13, 143 + i, 3, anchor_locked=True)
    tick(s, 143 + i)
check('1 VO back after the drop: nav stays off, PRIMARY 0', not s.nav_on and s.confirmed.get('GPS_PRIMARY') == 0)
# someone sets GPS_PRIMARY 1 behind the program's back -> read-back finds it
s._hook(None, SimpleNamespace(get_type=lambda: 'PARAM_VALUE', param_id='GPS_PRIMARY', param_value=1.0))
for i in range(30):
    tick(s, 150 + 0.5 * i)
check('2 read-back: outside change corrected', s.confirmed.get('GPS_PRIMARY') == 0 and not s.pending)

# 2: GPS_INPUT keeps failing -> parameter retries go on
s = sender()
s.p = (25, 121, 13, 0.0)
s._nav(True, 'test', 0.0)
def boom(*a): raise RuntimeError('serial write failed')
s.mav.gps_input_send = boom
s.start()
import time
time.sleep(1.5)
s.stopping = True
with s.cond:
    s.cond.notify()
s.join(1)
check('2 GPS_INPUT exceptions: PARAM_SET still sent', len(s.mav.sets) >= 2 and s.n_err > 0,
      f"{s.n_err} send errors, {len(s.mav.sets)} PARAM_SET")

# 4: speed limit on the final vector
s = sender()
for ref, cur, v, want in [(14, 17, 14, 15.0), (0, 0, 16, 15.0), (0, 0, 15, 15.0), (2, 2, 2, 2.0)]:
    h = [(100, 25, 121, ref, 0), (101, 25, 121, cur, 0)] if ref else []
    s._send(101.2, (25, 121, 13, 100.5), (0, 0), 0, 0, 0, False, h, (v, 0, 100))
    check(f"4 history {bool(h)} step {v} ref {ref} cur {cur}: sent {s.mav.last[11]:.1f}",
          abs(s.mav.last[11] - want) < 1e-6, f"want {want}")

# 5: EKF origin blocks nav
s = sender()
for i in range(8):
    s.update(25, 121, 13, 200 + i, 3, reset=i == 0, takeoff=i == 0, good=i != 0, anchor_locked=True,
             origin_ok=False)
    tick(s, 200 + i)
check('5 origin from the EKF: no nav', not s.nav_on)
s.update(25, 121, 13, 208, 3, reset=True, takeoff=True, good=False, anchor_locked=True, origin_ok=True)
for i in range(7):
    s.update(25, 121, 13, 209 + i, 3, anchor_locked=True)
    tick(s, 209 + i)
check('5 origin taken again from GPS 1: nav on', s.nav_on)
print(f"\n{sum(res)}/{len(res)} passed")
