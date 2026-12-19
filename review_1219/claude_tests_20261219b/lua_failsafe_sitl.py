"""SITL test of vo_failsafe.lua: GPS 2 (VO, GPS_INPUT) as primary, then the companion stops (timeout) or sends no fix."""
import os, shutil, subprocess, sys, time
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as m2
LUA, OUT = sys.argv[1], sys.argv[2]
EXE = os.path.expanduser(r'~\OneDrive\文件\Mission Planner\sitl\ArduCopter.exe')
BASE = os.path.join(os.path.dirname(EXE), 'default_params', 'copter.parm')

def run(case, inst, lua, mode):
    d = os.path.join(OUT, case); os.makedirs(os.path.join(d, 'scripts'), exist_ok=True)
    if lua: shutil.copy(LUA, os.path.join(d, 'scripts', 'vo_failsafe.lua'))
    open(d + '/p.parm', 'w').write("GPS2_TYPE 14\nGPS_AUTO_SWITCH 0\nGPS_PRIMARY 0\nSCR_ENABLE %d\n" % lua)
    p = subprocess.Popen([EXE, '-M', 'quad', '-O', '25.0431,121.4739,5,250', '--defaults', f"{BASE},{d}/p.parm",
                          '-w', '-I', str(inst)], cwd=d, stdout=open(d + '/sitl.txt', 'w'), stderr=subprocess.STDOUT)
    time.sleep(4)
    c = mavutil.mavlink_connection(f'tcp:127.0.0.1:{5760 + 10 * inst}', source_system=250)
    c.wait_heartbeat(timeout=30)
    c.mav.request_data_stream_send(c.target_system, c.target_component, 0, 4, 1)
    st = {'pri': None, 'gpspri': None, 'texts': []}
    def pump(t):
        te = time.time() + t
        while time.time() < te:
            m = c.recv_match(blocking=True, timeout=0.05)
            if m is None: continue
            ty = m.get_type()
            if ty == 'PARAM_VALUE' and m.param_id.strip('\x00') == 'GPS_PRIMARY': st['pri'] = m.param_value
            elif ty == 'NAMED_VALUE_FLOAT' and m.name.strip('\x00') == 'GPSPRI': st['gpspri'] = m.value
            elif ty == 'STATUSTEXT' and ('VOFS' in m.text or 'GPS' in m.text): st['texts'].append((round(time.time() - t0, 1), m.text))
    t0 = time.time()
    # wait for GPS 1 3D fix
    while time.time() - t0 < 90:
        g = c.recv_match(type='GPS_RAW_INT', blocking=True, timeout=1)
        if g and g.fix_type >= 3 and g.satellites_visible >= 6: break
    def gi(fix):
        tg = time.time() + 18 - 315964800
        c.mav.gps_input_send(int(time.time() * 1e6), 1, 0, int((tg % 604800) * 1000), int(tg // 604800), fix,
                             int(25.0431e7), int(121.4739e7), 5.0, 0.8, 0.8, 0, 0, 0, 0.5, 1.0, 1.0, 12)
    for _ in range(25): gi(3); pump(0.2)                         # GPS 2 healthy 5 s
    c.mav.param_set_send(c.target_system, c.target_component, b'GPS_PRIMARY', 1, m2.MAV_PARAM_TYPE_INT8)
    for _ in range(25): gi(3); pump(0.2)                         # on the VO 5 s
    before = dict(st); tf = time.time()
    t_sw = None
    for _ in range(50):                                          # failure 10 s
        if mode == 'nofix': gi(0)
        pump(0.2)
        if t_sw is None and st['pri'] == 0: t_sw = time.time() - tf
        if _ % 5 == 0:
            c.mav.param_request_read_send(c.target_system, c.target_component, b'GPS_PRIMARY', -1)
    p.kill(); p.wait()
    ok = (before['pri'] == 1 and before['gpspri'] == 1 and st['pri'] == 0 and st['gpspri'] == 0) if lua else \
         (before['pri'] == 1 and st['pri'] == 1)
    print(f"=== {case}: before failure GPS_PRIMARY {before['pri']} GPSPRI {before['gpspri']}; after 10 s GPS_PRIMARY "
          f"{st['pri']} GPSPRI {st['gpspri']}; switched after {None if t_sw is None else round(t_sw, 1)} s -> "
          f"{'PASS' if ok else 'FAIL'}")
    for t in st['texts']: print("   |", t)
    return ok

r = [run('lua_companion_stops', 21, 1, 'stop'), run('lua_vo_nofix', 22, 1, 'nofix'),
     run('nolua_companion_stops', 23, 0, 'stop')]
print(f"RESULTS {sum(r)}/{len(r)}")
