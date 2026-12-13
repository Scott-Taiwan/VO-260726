#!/usr/bin/env python3
"""
replay_vo_imghead.py -- run the live VO of photo_capture_dualcam_GPS_ATT_VO_imghead.py (vo_imghead.ImageHeadingVO)
offline over a recorded flight folder, frame by frame in shot order, exactly as the Jetson would see it
(photo + Pixhawk roll/pitch/yaw/relative altitude from photo_log.csv). GPS is used ONLY to score the result.

    python3 replay_vo_imghead.py photo_obtained/20261209A_result --cam 1 --calib photo_obtained/20261209A_result/calib_cam1_used.json
    python3 replay_vo_imghead.py photo_obtained/20261209A_result --mount-yaw 0 --heading compass   # old behaviour

Writes <folder>/vo_imghead_replay_cam<N>.csv and prints RMSE / max / end error vs GPS (track re-zeroed at the
first replayed photo) for the image heading and, for comparison, the compass heading.
"""
import argparse
import csv
import glob
import math
import os
import time
from datetime import datetime

import cv2
import numpy as np

from camera_calib import load_calib, pixels_to_rays
from vo_imghead import ImageHeadingVO


def ne(lat0, lon0, lat, lon):
    return np.array([(lat - lat0) * 111320.0, (lon - lon0) * 111320.0 * math.cos(math.radians(lat0))])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder')
    ap.add_argument('--cam', type=int, default=1)
    ap.add_argument('--calib', default=None, help='default <folder>/calib_cam<N>_used.json')
    ap.add_argument('--mount-yaw', type=float, default=-7.0)
    ap.add_argument('--tilt', default='body', choices=['none', 'body'])
    ap.add_argument('--heading', default='image', choices=['image', 'compass'])
    ap.add_argument('--anchor-frames', type=int, default=20)
    ap.add_argument('--anchor-min-alt', type=float, default=10.0)
    ap.add_argument('--anchor-min-speed', type=float, default=1.0)
    ap.add_argument('--origin-reset-alt', type=float, default=2.0,
                    help='as the live program: the first photo >= this relative altitude becomes the VO origin and '
                         'the scoring starts there (default 2; 0 = never, scored from the first photo)')
    ap.add_argument('--out', default=None)
    ap.add_argument('--quiet', action='store_true')
    a = ap.parse_args()
    calib = load_calib(a.calib or os.path.join(a.folder, f'calib_cam{a.cam}_used.json'))
    vo = ImageHeadingVO(calib, pixels_to_rays, tilt=a.tilt, mount_yaw=a.mount_yaw, heading=a.heading,
                        anchor_frames=a.anchor_frames, anchor_min_alt=a.anchor_min_alt,
                        anchor_min_speed=a.anchor_min_speed)
    rows = [r for r in csv.DictReader(open(os.path.join(a.folder, 'photo_log.csv'), encoding='utf-8-sig'))
            if int(r['cam']) == a.cam]
    # photos are either in <folder>/cam<N>/ (sorted by hand) or straight in <folder>/ (as the Jetson writes
    # them); the imghead program renames them after VO (..._VO<lat>_<lon>_E<err>m.png), so photo_log.csv may
    # hold the name at save time -> fall back to the shot number
    img_dir = os.path.join(a.folder, f'cam{a.cam}')
    if not os.path.isdir(img_dir):
        img_dir = a.folder
    by_shot = {}
    for fn in glob.glob(os.path.join(img_dir, f'PHOTO_*_cam{a.cam}_*.png')):
        by_shot.setdefault(int(os.path.basename(fn).split('_')[2]), os.path.basename(fn))
    for r in rows:
        if not os.path.isfile(os.path.join(img_dir, r['file'])):
            r['file'] = by_shot.get(int(r['shot']), r['file'])
    rows = [r for r in rows if os.path.isfile(os.path.join(img_dir, r['file']))]
    rows.sort(key=lambda r: int(r['shot']))
    out_path = a.out or os.path.join(a.folder, f'vo_imghead_replay_cam{a.cam}.csv')
    lat0 = lon0 = t_prev = None
    reset_done = False
    res, ms = [], []
    with open(out_path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['shot', 'file', 'rel_alt_m', 'compass_deg', 'vo_ok', 'reason', 'inliers', 'rot_deg',
                    'heading_deg', 'anchor_deg', 'anchor_n', 'anchor_locked',
                    'vo_north_m', 'vo_east_m', 'vo_cmp_north_m', 'vo_cmp_east_m', 'gps_north_m', 'gps_east_m', 'err_m'])
        for r in rows:
            g = cv2.imread(os.path.join(img_dir, r['file']), cv2.IMREAD_GRAYSCALE)
            att = dict(roll=float(r['roll_deg']), pitch=float(r['pitch_deg']), yaw=float(r['yaw_deg']))
            t0 = time.time()
            t_s = datetime.fromisoformat(r['time']).timestamp()
            o = vo.process(g, float(r['rel_alt_m']), att, dt=(t_s - t_prev) if t_prev else 1.0)
            t_prev = t_s
            ms.append((time.time() - t0) * 1000)
            lat, lon = float(r['lat']), float(r['lon'])
            if lat0 is None:
                lat0, lon0 = lat, lon
            if a.origin_reset_alt > 0 and not reset_done and float(r['rel_alt_m']) >= a.origin_reset_alt:
                reset_done = True                         # take-off: new origin, scoring restarts here
                vo.reset_origin()
                o.update(cum_ne=np.zeros(2), cum_ne_image=np.zeros(2), cum_ne_compass=np.zeros(2))
                lat0, lon0 = lat, lon
                res.clear()
                if not a.quiet:
                    print(f"shot {r['shot']:>3}: take-off ({float(r['rel_alt_m']):.1f} m) -> VO origin reset, scoring starts here")
            gp = ne(lat0, lon0, lat, lon)
            e = float(np.linalg.norm(o['cum_ne'] - gp))
            res.append((int(r['shot']), float(r['rel_alt_m']), o['cum_ne_image'], o['cum_ne_compass'], gp, o))
            w.writerow([r['shot'], r['file'], r['rel_alt_m'], r['yaw_deg'], int(o['ok']), o['reason'], o['inliers'],
                        f"{o.get('rot_deg', float('nan')):.2f}", f"{o['heading_deg']:.2f}", f"{o['anchor_deg']:.2f}",
                        o['anchor_n'], int(o['anchor_locked']),
                        f"{o['cum_ne'][0]:.2f}", f"{o['cum_ne'][1]:.2f}",
                        f"{o['cum_ne_compass'][0]:.2f}", f"{o['cum_ne_compass'][1]:.2f}",
                        f"{gp[0]:.2f}", f"{gp[1]:.2f}", f"{e:.2f}"])
            if not a.quiet:
                print(f"shot {r['shot']:>3}  h {float(r['rel_alt_m']):5.1f}  {'OK ' if o['ok'] else 'FAIL'} "
                      f"hdg {o['heading_deg']:6.1f} (compass {float(r['yaw_deg']):6.1f})  "
                      f"anchor {o['anchor_deg']:+7.2f} n={o['anchor_n']}{' LOCK' if o['anchor_locked'] else ''}  err {e:5.2f} m")
    gps = np.array([x[4] for x in res])
    for name, k in (('image heading  ', 2), ('compass heading', 3)):
        v = np.array([x[k] for x in res]); e = np.linalg.norm(v - gps, axis=1)
        path = np.linalg.norm(np.diff(v, axis=0), axis=1).sum()
        print(f"{name}: RMSE {np.sqrt(np.mean(e ** 2)):.2f} m  max {e.max():.2f} m  end {e[-1]:.2f} m  "
              f"path {path:.1f} m (GPS {np.linalg.norm(np.diff(gps, axis=0), axis=1).sum():.1f} m)")
    o = res[-1][5]
    nfail = sum(1 for x in res[1:] if not x[5]['ok'])
    print(f"frames {len(res)}, VO failed {nfail}, anchor {o['anchor_deg']:+.2f} deg from {o['anchor_n']} samples "
          f"({'locked' if o['anchor_locked'] else 'NOT locked'}), median {np.median(ms):.0f} ms/frame on this PC  -> {out_path}")


if __name__ == '__main__':
    main()
