"""Review 20261219b deliverable 2: the 300 CAM1 photos of 20261219 (replayed with vo_fc_AI -> vo_cap_AI -> vo_core_AI,
real VO + step gate, Pixhawk BIN log), then their vo_log.csv fed into vo_fc_AI.FcGpsSender in synthetic time (as
ChatGPT's nav_timing.py) WITH the GPS 1 reference (drift monitor), fake Pixhawk that confirms every parameter.
usage: python nav_timing_ai.py <repo> <run folder> <replay vo_log.csv> <out.csv>"""
import contextlib, csv, io, math, sys
REPO, RUN, VOLOG, OUT = sys.argv[1:5]
sys.path.insert(0, REPO)
import vo_fc_AI as fc

R = 6378137.0
photos = [r for r in csv.DictReader(open(RUN + '/photo_log.csv', encoding='utf-8-sig')) if r['cam'] == '1']
rows = list(csv.DictReader(open(VOLOG, encoding='utf-8-sig')))
assert len(rows) == len(photos) == 300, (len(rows), len(photos))
EPOCH = 1797643412.67
times = [EPOCH + int(p['shot_time_boot_ms']) / 1000 for p in photos]


def gps1_of(r):
    """real GPS 1 position at the photo = VO position moved by (GPS cum - VO cum)."""
    try:
        dn = float(r['gps_cum_north_m']) - float(r['vo_cum_north_m'])
        de = float(r['gps_cum_east_m']) - float(r['vo_cum_east_m'])
        lat, lon = float(r['vo_lat']), float(r['vo_lon'])
    except (ValueError, KeyError):
        return None
    return (lat + math.degrees(dn / R), lon + math.degrees(de / (R * math.cos(math.radians(lat))))), math.hypot(dn, de)


class Mav:
    def __init__(s, conn): s.conn = conn; s.srcSystem = 1; s.sent = []
    def gps_input_send(s, *a): s.sent.append(a)
    def param_request_read_send(s, *a): pass
    def param_set_send(s, ts, tc, name, val, typ):          # the fake Pixhawk confirms at once
        n = name.decode() if isinstance(name, bytes) else name
        m = type('M', (), {'get_type': lambda self: 'PARAM_VALUE', 'param_id': n, 'param_value': float(val)})()
        for h in list(s.conn.message_hooks):
            h(s.conn, m)


class Conn:
    def __init__(s): s.message_hooks = []; s.target_system = 1; s.target_component = 1; s.mav = Mav(s)
    def write(s, b): pass


for lag in (0.3, 0.6, 0.9):
    conn = Conn()
    s = fc.FcGpsSender(conn, 'nav', params0={'GPS_PRIMARY': 0, 'GPS_AUTO_SWITCH': 1})
    s.mav = conn.mav
    i, events, per_shot = 0, [], {}
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        for tick in range(int((times[-1] - times[0] + 3) * 5)):
            t = times[0] + tick / 5
            while i < len(rows) and times[i] + lag <= t:
                r = rows[i]
                ok, reset, fill = r['vo_ok'] == '1', r['origin_reset'] == '1', bool(r['fill_north_m'])
                g = gps1_of(r)
                gps1 = None if g is None else (g[0][0], g[0][1], True, 'GPS 1 trusted')
                if ok or reset or fill or not i:
                    s.update(float(r['vo_lat']), float(r['vo_lon']), float(photos[i]['alt_msl_m']), times[i],
                             float(r['h_m']), ok and not reset, fill, reset or not i, reset, int(r['anchor_locked']),
                             origin_ok=True, gps1=gps1)
                per_shot[int(r['shot'])] = (getattr(s, 'drift_d', None), getattr(s, 'drift_lim', None), s.nav_on)
                i += 1
            if not s.p:
                continue
            prev = s.nav_on
            s._send(t, s.p, s.v, s.path_m, s.n_fill_row, s.n_good, s.in_air, [], s.v_step)
            s._params_tick(t)
            if prev != s.nav_on:
                events.append((round(t - EPOCH, 2), int(rows[i - 1]['shot']), s.nav_on, s.nav_why))
    if lag == 0.6:
        drift06 = per_shot
    print(f"lag {lag}: nav requests (boot s, latest processed shot, nav, reason):")
    for e in events:
        print("   ", e)
    if lag == 0.6:
        log = [l for l in buf.getvalue().splitlines() if 'NAV REQUEST' in l or 'drift' in l.lower() or 'REJECT' in l]
        print("   FC lines (lag 0.6):")
        for l in log[:20]:
            print("     ", l.strip()[:220])

want = [105, 140, 147, 159, 250, 253, 254, 255, 256, 257, 258]
with open(OUT, 'w', newline='', encoding='utf-8') as f:
    w = csv.writer(f)
    w.writerow(['shot', 'vo_ok', 'reason', 'anchor_locked', 'step_err_m', 'cum_err_m (VO vs GPS1)', 'fill', 'inliers',
                'sender_drift_m (lag 0.6)', 'drift_limit_m', 'nav_on after this photo'])
    for r in rows:
        if int(r['shot']) in want:
            w.writerow([r['shot'], r['vo_ok'], r['reason'], r['anchor_locked'], r['step_err_m'], r['cum_err_m'],
                        'yes' if r['fill_north_m'] else '', r['inliers']]
                       + [('' if x is None else (round(x, 2) if isinstance(x, float) else x))
                          for x in drift06.get(int(r['shot']), (None, None, None))])
print(open(OUT, encoding='utf-8').read())
print("rejected steps:", [(r['shot'], r['reason']) for r in rows if r['reason'].startswith('rejected')])
