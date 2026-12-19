#!/usr/bin/env python3
"""replay_vo_fc_AI.py -- re-run the live VO of a vo_fc run folder offline THROUGH THE NEW PROGRAM PATH
(vo_fc_AI.LiveVOtoMP -> vo_cap_AI.LiveVO -> vo_core_AI, with the 20261219b step gate, the GPS 1 origin and the
gyro yaw bridge), fed with the flight's Pixhawk data (DataFlash .BIN: ATT, IMU, GPS). Review 20261219b asked for
it: `run_vo_fc.sh replay` runs replay_vo_imghead.py, the OLD VO path. The photos are never renamed or changed.

usage:
  python3 replay_vo_fc_AI.py <run folder> --bin <pixhawk .BIN> [--out <dir>] [--cam 1]
  ./run_vo_fc_AI.sh replay <run folder> --bin <pixhawk .BIN>
Output: <out>/vo_log.csv (same columns as the live run; rejected steps: reason 'rejected: ...').
Default out: <run folder>/../<run folder name>_replay_AI/  (the run folder itself is not written).
Based on flight_analysis_20261219/scripts/replay_fix.py.
"""
import argparse
import csv
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', help='vo_fc run folder (photo_log.csv, vo_log.csv, calib_cam<N>_used.json, photos)')
    ap.add_argument('--bin', required=True, help='Pixhawk DataFlash log of the same flight (.BIN)')
    ap.add_argument('--out', default=None)
    ap.add_argument('--cam', type=int, default=1, choices=[0, 1])
    ap.add_argument('--vo-delay-s', type=float, default=0.6, help='Pixhawk data available this long after the photo')
    a = ap.parse_args()
    run = os.path.abspath(a.run)
    out = os.path.abspath(a.out or os.path.join(os.path.dirname(run), os.path.basename(run) + '_replay_AI'))
    os.makedirs(out, exist_ok=True)

    import cv2
    from pymavlink import mavutil
    import vo_cap_AI as P
    import vo_fc_AI
    import camera_calib
    P.rename_photo = lambda folder, name, new: name          # never touch the photos

    class Msg:
        def __init__(s, t, **k):
            s.t = t
            s.__dict__.update(k)

        def get_type(s):
            return s.t

    class FakeMav:
        srcSystem = 1

        def command_long_send(self, *x):
            pass

    class FakeConn:
        def __init__(s):
            s.message_hooks, s.target_system, s.target_component, s.mav = [], 1, 1, FakeMav()

        def write(s, b):
            pass

    msgs, rp = [], (0.0, 0.0)
    m = mavutil.mavlink_connection(a.bin)
    while True:
        x = m.recv_match(type=['ATT', 'IMU', 'GPS'], blocking=False)
        if x is None:
            break
        t = x.TimeUS / 1e6
        if x.get_type() == 'ATT':
            rp = (math.radians(x.Roll), math.radians(x.Pitch))
        elif x.get_type() == 'IMU' and x.I == 0:
            msgs.append((t, Msg('ATTITUDE', time_boot_ms=int(t * 1000), roll=rp[0], pitch=rp[1], rollspeed=x.GyrX,
                                pitchspeed=x.GyrY, yawspeed=x.GyrZ)))
        elif x.get_type() == 'GPS' and x.I == 0:
            msgs.append((t + 0.1, Msg('GPS_RAW_INT', time_usec=int(t * 1e6), fix_type=x.Status,
                                      lat=int(round(x.Lat * 1e7)), lon=int(round(x.Lng * 1e7)), vel=int(x.Spd * 100),
                                      cog=int(x.GCrs * 100), satellites_visible=getattr(x, 'NSats', 255))))
    msgs.sort(key=lambda z: z[0])
    print(f"Pixhawk log: {len(msgs)} ATTITUDE / GPS_RAW_INT messages from {a.bin}")
    cal = os.path.join(run, f'calib_cam{a.cam}_used.json')

    def driver():
        conn = P.connect_pixhawk('replay', 57600, 10, 20)
        c = camera_calib.load_calib(cal)
        c['path'] = cal
        vo = P.LiveVO({a.cam: c}, {0: 'body', 1: 'body'}, {0: -7.0, 1: -7.0}, 0.3, 2000, 70.0, 20,
                      os.path.join(out, 'vo_log.csv'), heading='image', anchor_frames=20, anchor_min_alt=10.0,
                      anchor_min_speed=1.0, out_dir=out, origin_reset_alt=2.0, fail_yaw_bridge=True,
                      fail_fill=True, fill_max_s=3.0)
        files = {r['shot']: r['file'] for r in csv.DictReader(open(os.path.join(run, 'vo_log.csv')))}
        k = 0
        for r in csv.DictReader(open(os.path.join(run, 'photo_log.csv'))):
            if r['cam'] != str(a.cam) or r['shot'] not in files:
                continue
            tb = int(r['shot_time_boot_ms']) / 1000.0
            while k < len(msgs) and msgs[k][0] <= tb + a.vo_delay_s:     # what has arrived by the time VO runs
                for h in conn.message_hooks:
                    h(conn, msgs[k][1])
                k += 1
            att = {'roll': float(r['roll_deg']), 'pitch': float(r['pitch_deg']), 'yaw': float(r['yaw_deg']),
                   'rollspeed': float(r['rollspeed_dps']), 'pitchspeed': float(r['pitchspeed_dps']),
                   'yawspeed': float(r['yawspeed_dps']), 'time_boot_ms': int(r['shot_time_boot_ms'])}
            state = {'att': att, 'pos': (float(r['lat']), float(r['lon']), float(r['alt_msl_m']),
                                         float(r['rel_alt_m'])),
                     'gim': None, 'shot_time_boot_ms': int(r['shot_time_boot_ms'])}
            gray = cv2.imread(os.path.join(run, files[r['shot']]), cv2.IMREAD_GRAYSCALE)
            vo._process(a.cam, int(r['shot']), os.path.basename(files[r['shot']]), gray, state, tb + 1.8e9)
        vo.fcsv.close()
        vo.summary()
        print(f"replay vo_log.csv: {os.path.join(out, 'vo_log.csv')}")

    P.connect_pixhawk = lambda *x, **k: FakeConn()
    P.main = driver
    sys.argv = ['vo_fc_AI.py', '--mp-cam', str(a.cam)]
    vo_fc_AI.main()


if __name__ == '__main__':
    main()
