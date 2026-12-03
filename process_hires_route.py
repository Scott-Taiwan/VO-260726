#!/usr/bin/env python3
"""
VO route for a high-resolution DJI sequence (e.g. DJI-drone/Hi_Reso-1, 4032x2268),
run twice and overlaid:
  - all features (central 80% crop, as in the standard pipeline)
  - land-only (water/surf masked out, see water_mask_vo.py)

Reuses process_dji_sequence.process_sequence(); only the file listing, the
matcher and the water mask scale are adapted. Altitude / FOV are assumptions
(no EXIF) -- the FOV is applied to the full 16:9 frame here.

Usage:
    python process_hires_route.py DJI-drone/Hi_Reso-1 --altitude 60
"""
import argparse
import csv
import math

import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import config
import process_dji_sequence as pds
import process_dji_640x480_plot as base
import water_mask_vo as wm

MASK_W = 640  # water mask is computed at this width, then upscaled


def full_res_mask(path, use_water):
    bgr = cv2.imread(path)
    h, w = bgr.shape[:2]
    ok = np.full((h, w), 255, np.uint8)
    if use_water:
        s = MASK_W / w
        small = cv2.resize(bgr, (MASK_W, int(h * s)), interpolation=cv2.INTER_AREA)
        wmask = cv2.resize(wm.water_mask(small), (w, h), interpolation=cv2.INTER_NEAREST)
        ok[wmask > 0] = 0
    # same central 80% crop as the standard pipeline
    f = config.CENTRAL_CROP_FRACTION
    cw, ch = int(w * f), int(h * f)
    x0, y0 = (w - cw) // 2, (h - ch) // 2
    crop = np.zeros_like(ok)
    crop[y0:y0 + ch, x0:x0 + cw] = 255
    return cv2.bitwise_and(ok, crop)


def run(directory, altitude, fov, use_water):
    masks, keep = {}, []
    real_imread = cv2.imread

    def hook(path, flags=cv2.IMREAD_COLOR):
        g = real_imread(path, flags)
        if flags == cv2.IMREAD_GRAYSCALE and g is not None:
            masks[id(g)] = full_res_mask(path, use_water)
            keep.append(g)
        return g

    import visual_odometry as vo
    pds.cv2.imread = hook
    pds.list_dji_sequence = base.list_sequence
    vo.detect_and_match = wm.make_matcher(masks)
    try:
        return pds.process_sequence(directory, altitude, fov)
    finally:
        pds.cv2.imread = real_imread


def save_csv(rows, path):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def xy(rows):
    return [0.0] + [r['traj_x_m'] for r in rows], [0.0] + [-r['traj_y_m'] for r in rows]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('directory')
    ap.add_argument('--altitude', type=float, default=60.0)
    ap.add_argument('--fov', type=float, default=84.0)
    ap.add_argument('--prefix', default='hires')
    a = ap.parse_args()

    print('=== run 1: all features ===')
    r_all = run(a.directory, a.altitude, a.fov, use_water=False)
    save_csv(r_all, f'{a.prefix}_vo_results.csv')
    print('\n=== run 2: land-only (water masked) ===')
    r_land = run(a.directory, a.altitude, a.fov, use_water=True)
    save_csv(r_land, f'{a.prefix}_vo_landonly_results.csv')

    ax_, ay_ = xy(r_all)
    lx_, ly_ = xy(r_land)
    fig, ax = plt.subplots(1, 2, figsize=(15, 7.5), gridspec_kw={'width_ratios': [1.6, 1]})
    ax[0].plot(ax_, ay_, '-', color='#9aa5b1', lw=1.6, label='all features')
    ax[0].plot(lx_, ly_, '-', color='#1f77b4', lw=1.8, label='land-only (water masked)')
    ax[0].scatter(ax_[1:], ay_[1:], s=8, color='#9aa5b1', zorder=3)
    ax[0].scatter(lx_[1:], ly_[1:], s=8, color='#1f77b4', zorder=3)
    ax[0].scatter(0, 0, s=110, color='#2ca02c', zorder=5, label='Start')
    ax[0].scatter(lx_[-1], ly_[-1], s=130, color='#d62728', marker='*', zorder=5, label='End (land-only)')
    ax[0].scatter(ax_[-1], ay_[-1], s=90, color='#7f7f7f', marker='*', zorder=5, label='End (all features)')
    ax[0].set_aspect('equal', adjustable='datalim')
    ax[0].grid(alpha=0.3)
    ax[0].set_xlabel('X (m)  [right of first frame]')
    ax[0].set_ylabel('Y (m)  [toward top of first frame]')
    plen = sum(r['magnitude_m'] for r in r_land if r['confident'])
    ax[0].set_title(f'High-res VO route ({len(r_land) + 1} frames)\n'
                    f'assumed altitude {a.altitude:g} m, FOV {a.fov:g} deg | land-only: path {plen:.0f} m, '
                    f'end offset {math.hypot(lx_[-1], ly_[-1]):.1f} m')
    ax[0].legend(loc='best')
    ax[1].plot(range(1, len(r_land) + 1), [r['n_inliers'] for r in r_land], color='#1f77b4', label='land-only')
    ax[1].plot(range(1, len(r_all) + 1), [r['n_inliers'] for r in r_all], color='#9aa5b1', label='all features')
    ax[1].set_xlabel('frame pair #')
    ax[1].set_ylabel('inlier count')
    ax[1].grid(alpha=0.3)
    ax[1].legend()
    fig.tight_layout()
    png = f'{a.prefix}_vo_route.png'
    fig.savefig(png, dpi=150)

    d = math.hypot(lx_[-1] - ax_[-1], ly_[-1] - ay_[-1])
    plen_all = sum(r['magnitude_m'] for r in r_all if r['confident'])
    print(f"\nall-features: path {plen_all:.0f} m, end ({ax_[-1]:+.1f},{ay_[-1]:+.1f}), "
          f"confident {sum(r['confident'] for r in r_all)}/{len(r_all)}")
    print(f"land-only:    path {plen:.0f} m, end ({lx_[-1]:+.1f},{ly_[-1]:+.1f}), "
          f"confident {sum(r['confident'] for r in r_land)}/{len(r_land)}")
    print(f"end points differ by {d:.1f} m. PNG: {png}")


if __name__ == '__main__':
    main()
