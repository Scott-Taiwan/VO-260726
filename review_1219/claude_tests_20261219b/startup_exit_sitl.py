"""End-to-end start-up / exit test of the REAL vo_fc.py main() against ArduCopter SITL (review 20261219b P1).
Cases: GPS wait timeout (GPS 1 off at boot), camera failure (no CSI camera on Windows), leftover parameters.
After each run the SITL GPS_PRIMARY / GPS_AUTO_SWITCH are read back.
usage: python startup_sitl.py <gpsless_VO_image dir> <out dir>"""
import os
import subprocess
import sys
import time
from pymavlink import mavutil

SRC, OUT = sys.argv[1], sys.argv[2]
EXE = os.path.expanduser(r'~\OneDrive\文件\Mission Planner\sitl\ArduCopter.exe')
BASE = os.path.join(os.path.dirname(EXE), 'default_params', 'copter.parm')
INST, PORT = 6, 5820
NEXT = [6]


def sitl(case, extra):
    global INST, PORT
    INST = NEXT[0]; NEXT[0] += 1; PORT = 5760 + 10 * INST
    d = os.path.join(OUT, case)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, 'p.parm'), 'w') as f:
        f.write("GPS2_TYPE 14\nGPS_AUTO_SWITCH 1\nGPS_PRIMARY 0\nSIM_GPS2_ENABLE 0\n" + extra)
    p = subprocess.Popen([EXE, '-M', 'quad', '-O', '25.0431,121.4739,5,250', '--defaults', f"{BASE},{d}/p.parm",
                          '-w', '-I', str(INST)], cwd=d, stdout=open(os.path.join(d, 'sitl.txt'), 'w'),
                         stderr=subprocess.STDOUT)
    time.sleep(4)
    return p, d


def params(c):
    out = {}
    for n in ('GPS_PRIMARY', 'GPS_AUTO_SWITCH'):
        for _ in range(5):
            c.mav.param_request_read_send(c.target_system, c.target_component, n.encode(), -1)
            m = c.recv_match(type='PARAM_VALUE', blocking=True, timeout=1.5)
            if m is not None and m.param_id.strip('\x00') == n:
                out[n] = m.param_value
                break
    return out


def run(case, extra, args, want, timeout=150):
    p, d = sitl(case, extra)
    mon = mavutil.mavlink_connection(f'tcp:127.0.0.1:{PORT}', source_system=250)  # watcher on SERIAL0 (SITL waits for it), open all run
    mon.wait_heartbeat(timeout=20)
    time.sleep(3)
    stop = [False]
    import threading
    def drain():
        while not stop[0]:
            mon.recv_match(blocking=True, timeout=0.5)
    th = threading.Thread(target=drain, daemon=True); th.start()
    try:
        log = os.path.join(d, 'vo_fc_console.txt')
        cmd = [sys.executable, '-u', os.path.join(SRC, 'vo_fc_AI.py'), '--vo-to-fc', 'nav', '--port',
               f'tcp:127.0.0.1:{PORT + 2}', '--cam', '1', '--calib1', os.path.join(SRC, 'calib_cam1.json'),
               '--out-dir', d] + args
        t0 = time.time()
        r = subprocess.run(cmd, cwd=SRC, stdout=open(log, 'w', encoding='utf-8'), stderr=subprocess.STDOUT,
                           timeout=timeout, env=dict(os.environ, PYTHONIOENCODING='utf-8'))
        txt = open(log, encoding='utf-8').read()
        stop[0] = True; th.join()
        got = params(mon)
        ok = all(got.get(n) == v for n, v in want.items())
        lines = [l for l in txt.splitlines() if 'FC:' in l or 'ERROR' in l or 'GPS' in l[:12]]
        print(f"\n=== {case}: exit {r.returncode} after {time.time() - t0:.0f} s; SITL now {got}, wanted {want} -> "
              f"{'PASS' if ok else 'FAIL'}")
        for l in lines[-12:]:
            print("   |", l[:200])
        return ok
    finally:
        try:
            mon.close()
        except Exception:
            pass
        p.kill()
        p.wait()


res = [
    run('gps_timeout', 'SIM_GPS1_ENABLE 0\n', ['--gps-wait-s', '8'], {'GPS_AUTO_SWITCH': 1, 'GPS_PRIMARY': 0}),
    run('camera_fail', '', ['--gps-wait-s', '90'], {'GPS_AUTO_SWITCH': 1, 'GPS_PRIMARY': 0}),
    run('leftover_then_camera_fail', 'GPS_PRIMARY 1\nGPS_AUTO_SWITCH 0\n', ['--gps-wait-s', '90'],
        {'GPS_AUTO_SWITCH': 1, 'GPS_PRIMARY': 0}),
    run('gps2_type_wrong', 'GPS2_TYPE 1\n', ['--gps-wait-s', '8'], {'GPS_AUTO_SWITCH': 1, 'GPS_PRIMARY': 0}),
]
print(f"\nRESULTS {sum(res)}/{len(res)} passed")
