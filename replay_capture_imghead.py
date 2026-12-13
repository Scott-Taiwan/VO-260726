#!/usr/bin/env python3
"""
replay_capture_imghead.py -- replay a recorded flight through the REAL live-VO thread of
photo_capture_dualcam_GPS_ATT_VO_imghead.py (class LiveVO), on a COPY of the photos, so the output looks
exactly like a flight run with the new program:

  1. copies every photo of <src> (from <src>/cam0, <src>/cam1 or <src> itself) to <dst>, flat, as the
     Jetson writes them, with the gimbal part (_GR.._GP.._GY.., _nogim, _gimstale, _glim..) removed from
     the name -- the new program no longer writes it;
  2. writes <dst>/photo_log.csv (same rows, new names) and copies the calibration as calib_cam<N>_used.json;
  3. feeds the camera-<N> photos in shot order, with the Pixhawk values of photo_log.csv (position,
     relative altitude, roll/pitch/yaw, shot time), into LiveVO -> the photos in <dst> are renamed
     ..._VO<lat>_<lon>_E<err>m[_VOfail].png and <dst>/vo_log.csv is written, heading anchor included
     (first --anchor-frames steps above --anchor-min-alt and faster than --anchor-min-speed).
The source folder is only read, never changed.

    python3 replay_capture_imghead.py photo_obtained/20261209B_result photo_obtained/20261209B_imghead_replay
"""
import argparse
import csv
import glob
import os
import re
import shutil
import sys
import time
from datetime import datetime

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import photo_capture_dualcam_GPS_ATT_VO_imghead as P  # noqa: E402

GIMBAL_PART = re.compile(r'_(?:GR[+-]?[\d.]+_GP[+-]?[\d.]+_GY[+-]?[\d.]+|nogim)(?:_gimstale)?(?:_glim[RP]+)?(?=\.png$)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('src', help='recorded flight folder (photo_log.csv + photos)')
    ap.add_argument('dst', help='new folder for the copy (must not exist yet)')
    ap.add_argument('--cam', type=int, default=1, help='camera with VO (default 1)')
    ap.add_argument('--calib', default=None, help='default <src>/calib_cam<N>_used.json')
    ap.add_argument('--mount-yaw', type=float, default=-7.0)
    ap.add_argument('--tilt', default='body', choices=['none', 'body'])
    ap.add_argument('--heading', default='image', choices=['image', 'compass'])
    ap.add_argument('--anchor-frames', type=int, default=20)
    ap.add_argument('--anchor-min-alt', type=float, default=10.0)
    ap.add_argument('--anchor-min-speed', type=float, default=1.0)
    ap.add_argument('--ground-offset-m', type=float, default=0.3)
    ap.add_argument('--origin-reset-alt', type=float, default=2.0,
                    help='VO origin moved to the first photo >= this relative altitude (default 2; 0 = never)')
    a = ap.parse_args()
    if os.path.exists(a.dst):
        sys.exit(f"ERROR: {a.dst} already exists -- give a new folder")
    calib_path = a.calib or os.path.join(a.src, f'calib_cam{a.cam}_used.json')
    calib = P.load_calib(calib_path)

    # 1-2. copy photos without the gimbal part, new photo_log.csv
    found, by_shot = {}, {}
    for d in (a.src, os.path.join(a.src, 'cam0'), os.path.join(a.src, 'cam1')):
        for f in glob.glob(os.path.join(d, 'PHOTO_*.png')):
            found[os.path.basename(f)] = f
            parts = os.path.basename(f).split('_')               # PHOTO_<time>_<shot>_cam<N>_...
            by_shot[(int(parts[2]), parts[3])] = f
    # a folder written by the imghead programs holds the photos renamed after VO (..._VO<lat>_<lon>_E<err>m.png),
    # photo_log.csv the name at save time: find those by shot + camera, copy them under the save-time name
    rows = list(csv.DictReader(open(os.path.join(a.src, 'photo_log.csv'), encoding='utf-8-sig')))
    os.makedirs(a.dst)
    kept = []
    for r in rows:
        if r['file'] not in found:
            f = by_shot.get((int(r['shot']), f"cam{r['cam']}"))
            if f is None:
                continue
            found[r['file']] = f
        new = GIMBAL_PART.sub('', r['file'])
        shutil.copy2(found[r['file']], os.path.join(a.dst, new))
        r['file'] = new
        kept.append(r)
    with open(os.path.join(a.dst, 'photo_log.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(kept)
    shutil.copy2(calib_path, os.path.join(a.dst, f'calib_cam{a.cam}_used.json'))
    with open(os.path.join(a.dst, 'run_args.txt'), 'w') as f:
        f.write(f"replay of {os.path.abspath(a.src)} by replay_capture_imghead.py\n")
        for k, v in sorted(vars(a).items()):
            f.write(f"{k}: {v}\n")
    print(f"copied {len(kept)} photos (of {len(rows)} photo_log rows) to {a.dst}, gimbal part removed from the names")

    # 3. live VO thread of the new program, frame by frame
    tilt = {0: a.tilt, 1: a.tilt}
    mount = {0: 0.0, 1: 0.0}
    mount[a.cam] = a.mount_yaw
    vo = P.LiveVO({a.cam: calib}, tilt, mount, a.ground_offset_m, 2000, 70.0, 20,
                  os.path.join(a.dst, 'vo_log.csv'), heading=a.heading, anchor_frames=a.anchor_frames,
                  anchor_min_alt=a.anchor_min_alt, anchor_min_speed=a.anchor_min_speed, out_dir=a.dst,
                  origin_reset_alt=a.origin_reset_alt)
    vo.start()
    cam_rows = sorted((r for r in kept if int(r['cam']) == a.cam), key=lambda r: int(r['shot']))
    print(f"live VO on cam{a.cam}: {len(cam_rows)} photos, mount yaw {a.mount_yaw:+.1f} deg, heading {a.heading}, "
          f"anchor {a.anchor_frames} steps above {a.anchor_min_alt:g} m at >= {a.anchor_min_speed:g} m/s")
    for r in cam_rows:
        g = cv2.imread(os.path.join(a.dst, r['file']), cv2.IMREAD_GRAYSCALE)
        pos = None if r['lat'] == '' else (float(r['lat']), float(r['lon']), float(r['alt_msl_m']), float(r['rel_alt_m']))
        att = None if r['roll_deg'] == '' else dict(roll=float(r['roll_deg']), pitch=float(r['pitch_deg']),
                                                    yaw=float(r['yaw_deg']))
        while vo.q.full():                       # offline: wait instead of dropping frames
            time.sleep(0.05)
        vo.submit(a.cam, int(r['shot']), r['file'], g, dict(pos=pos, att=att, gim=None),
                  datetime.fromisoformat(r['time']).timestamp())
    vo.finish()
    vo.summary()


if __name__ == '__main__':
    main()
