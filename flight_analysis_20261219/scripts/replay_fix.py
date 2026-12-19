"""Replay the 20261219 cam1 photos through vo_fc's LiveVOtoMP (real VO code) with the flight's Pixhawk data."""
import sys, os, csv, math
HERE = os.path.dirname(os.path.abspath(__file__)).replace('\\', '/')
SRC = os.path.dirname(os.path.dirname(HERE)) + '/'          # gpsless_VO_image/
OUT = os.path.dirname(HERE) + '/replay_out'                  # flight_analysis_20261219/replay_out (vo_log.csv
                                                              # = ../replay_newversion_vo_log.csv)
RUN = SRC + 'photo_obtained/20261219_093042_vo_camboth/'
sys.path.insert(0, SRC)
import cv2
from pymavlink import mavutil
import vo_cap as P, vo_fc, camera_calib

class Msg:
    def __init__(s, t, **k): s.t = t; s.__dict__.update(k)
    def get_type(s): return s.t
class FakeMav:
    srcSystem = 1
    def command_long_send(self, *a): pass
class FakeConn:
    def __init__(s): s.message_hooks = []; s.target_system = 1; s.target_component = 1; s.mav = FakeMav()
    def write(s, b): pass

# Pixhawk log -> fake MAVLink messages (time, msg), sorted
msgs = []
m = mavutil.mavlink_connection(SRC + 'flight_analysis_20261219/pixhawk_log18_20261219.bin'); rp = (0.0, 0.0)
while True:
    x = m.recv_match(type=['ATT', 'IMU', 'GPS'], blocking=False)
    if x is None: break
    t = x.TimeUS / 1e6
    if x.get_type() == 'ATT': rp = (math.radians(x.Roll), math.radians(x.Pitch))
    elif x.get_type() == 'IMU' and x.I == 0:
        msgs.append((t, Msg('ATTITUDE', time_boot_ms=int(t * 1000), roll=rp[0], pitch=rp[1], rollspeed=x.GyrX,
                            pitchspeed=x.GyrY, yawspeed=x.GyrZ)))
    elif x.get_type() == 'GPS' and x.I == 0:
        msgs.append((t + 0.1, Msg('GPS_RAW_INT', time_usec=int(t * 1e6), fix_type=x.Status, lat=int(round(x.Lat * 1e7)),
                                  lon=int(round(x.Lng * 1e7)), vel=int(x.Spd * 100), cog=int(x.GCrs * 100))))
msgs.sort(key=lambda z: z[0])
print('log messages', len(msgs))

def driver():
    conn = P.connect_pixhawk('fake', 57600, 10, 20)
    c = camera_calib.load_calib(RUN + 'calib_cam1_used.json'); c['path'] = RUN + 'calib_cam1_used.json'
    vo = P.LiveVO({1: c}, {0: 'body', 1: 'body'}, {0: -7.0, 1: -7.0}, 0.3, 2000, 70.0, 20,
                  OUT + '/vo_log.csv', heading='image', anchor_frames=20, anchor_min_alt=10.0,
                  anchor_min_speed=1.0, out_dir=OUT, origin_reset_alt=2.0, fail_yaw_bridge=True,
                  fail_fill=True, fill_max_s=3.0)
    files = {r['shot']: r['file'] for r in csv.DictReader(open(RUN + 'vo_log.csv'))}
    k, prev_t = 0, None
    for r in csv.DictReader(open(RUN + 'photo_log.csv')):
        if r['cam'] != '1': continue
        tb = int(r['shot_time_boot_ms']) / 1000.0
        while k < len(msgs) and msgs[k][0] <= tb + 0.6:          # what has arrived by the time VO runs
            for h in conn.message_hooks: h(conn, msgs[k][1])
            k += 1
        att = {'roll': float(r['roll_deg']), 'pitch': float(r['pitch_deg']), 'yaw': float(r['yaw_deg']),
               'rollspeed': float(r['rollspeed_dps']), 'pitchspeed': float(r['pitchspeed_dps']),
               'yawspeed': float(r['yawspeed_dps']), 'time_boot_ms': int(r['shot_time_boot_ms'])}
        state = {'att': att, 'pos': (float(r['lat']), float(r['lon']), float(r['alt_msl_m']), float(r['rel_alt_m'])),
                 'gim': None, 'shot_time_boot_ms': int(r['shot_time_boot_ms'])}
        gray = cv2.imread(RUN + files[r['shot']], cv2.IMREAD_GRAYSCALE)
        vo._process(1, int(r['shot']), os.path.basename(files[r['shot']]), gray, state, tb + 1797643412.67)
    vo.fcsv.close()
    vo.summary()

P.connect_pixhawk = lambda *a, **k: FakeConn()
P.main = driver
sys.argv = ['vo_fc.py']
vo_fc.main()
