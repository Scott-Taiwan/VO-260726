#!/usr/bin/env python3
"""
Land-only VO for the seashore DJI sequence: same pipeline as
process_dji_640x480_plot.py, but features on water/surf are masked out so
moving waves cannot bias the motion estimate.

Water mask (per frame, colour based, no ML):
  1. teal/blue-green hue with some saturation  -> sea water
  2. drop small blobs (blue roofs, pools)       -> keep only large regions
  3. close + dilate                             -> swallows white foam/surf edges
Everything under the mask is excluded from SIFT detection. Black letterbox
bars are excluded too.

Usage:
    python water_mask_vo.py DJI-drone/640x480 --altitude 60
"""
import argparse
import csv
import math
import os

import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import config
import process_dji_sequence as pds
import visual_odometry as vo
import process_dji_640x480_plot as base


def water_mask(bgr):
    """uint8 mask, 255 = water/foam (to be excluded)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    water = ((h >= 75) & (h <= 115) & (s >= 45) & (v >= 25)).astype(np.uint8) * 255
    water = cv2.morphologyEx(water, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    # keep only large regions (roofs/pools are small blobs)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(water)
    keep = np.zeros_like(water)
    min_area = 0.02 * bgr.shape[0] * bgr.shape[1]
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] >= min_area:
            keep[lab == i] = 255
    keep = cv2.morphologyEx(keep, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (41, 41)))
    keep = cv2.dilate(keep, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (31, 31)))
    return keep


def valid_mask(bgr):
    """255 where features are allowed: not water, not black letterbox bars."""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    ok = np.full(gray.shape, 255, np.uint8)
    ok[water_mask(bgr) > 0] = 0
    rows = np.where(gray.mean(axis=1) > 12)[0]
    if len(rows):
        ok[:rows[0] + 4] = 0
        ok[rows[-1] - 3:] = 0
    return ok


_cache = {}


def _frame_data(gray_key_bgr):
    pass


def make_matcher(path_to_bgr):
    """path_to_bgr: dict gray-array-id -> BGR. We key masks by the id of the
    grayscale array process_sequence passes in."""
    def detect_and_match_masked(gray1, gray2):
        m1, m2 = path_to_bgr[id(gray1)], path_to_bgr[id(gray2)]
        det = cv2.SIFT_create(nfeatures=config.SIFT_N_FEATURES)
        kp1, d1 = det.detectAndCompute(gray1, m1)
        kp2, d2 = det.detectAndCompute(gray2, m2)
        if d1 is None or d2 is None or len(kp1) < 4 or len(kp2) < 4:
            return np.empty((0, 2)), np.empty((0, 2))
        raw = cv2.BFMatcher(cv2.NORM_L2).knnMatch(d1, d2, k=2)
        good = [a for a, b in raw if b is not None and a.distance < config.MATCH_RATIO * b.distance]
        return (np.float32([kp1[m.queryIdx].pt for m in good]),
                np.float32([kp2[m.trainIdx].pt for m in good]))
    return detect_and_match_masked


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('directory')
    ap.add_argument('--altitude', type=float, default=60.0)
    ap.add_argument('--fov', type=float, default=84.0)
    ap.add_argument('--out', default='dji_640x480_vo_landonly_results.csv')
    ap.add_argument('--png', default='dji_640x480_vo_landonly_route.png')
    ap.add_argument('--baseline', default='dji_640x480_vo_results.csv')
    ap.add_argument('--mask-preview', default='water_mask_preview.png')
    a = ap.parse_args()

    # grayscale array id -> feature mask; imread is wrapped so each frame's
    # gray array is registered with its mask as process_sequence loads it.
    masks = {}
    real_imread = cv2.imread

    def imread_hook(path, flags=cv2.IMREAD_COLOR):
        g = real_imread(path, flags)
        if flags == cv2.IMREAD_GRAYSCALE and g is not None:
            masks[id(g)] = valid_mask(real_imread(path))
            imread_hook.keep.append(g)  # keep arrays alive so ids stay unique
        return g
    imread_hook.keep = []

    cv2.imread = imread_hook
    pds.cv2.imread = imread_hook
    pds.list_dji_sequence = base.list_sequence
    vo.detect_and_match = make_matcher(masks)

    rows = pds.process_sequence(a.directory, a.altitude, a.fov)
    cv2.imread = real_imread

    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    # ---- overlay with the all-features baseline run ----
    base_rows = []
    if os.path.exists(a.baseline):
        with open(a.baseline) as f:
            base_rows = list(csv.DictReader(f))
    bx = [0.0] + [float(r['traj_x_m']) for r in base_rows]
    by = [0.0] + [-float(r['traj_y_m']) for r in base_rows]
    lx = [0.0] + [r['traj_x_m'] for r in rows]
    ly = [0.0] + [-r['traj_y_m'] for r in rows]

    fig, ax = plt.subplots(1, 2, figsize=(15, 7.5), gridspec_kw={'width_ratios': [1.6, 1]})
    if base_rows:
        ax[0].plot(bx, by, '-', color='#9aa5b1', lw=1.6, label='all features (first run)')
    ax[0].plot(lx, ly, '-', color='#1f77b4', lw=1.8, label='land-only (water masked)')
    ax[0].scatter(0, 0, s=110, color='#2ca02c', zorder=5, label='Start')
    ax[0].scatter(lx[-1], ly[-1], s=130, color='#d62728', marker='*', zorder=5, label='End (land-only)')
    if base_rows:
        ax[0].scatter(bx[-1], by[-1], s=90, color='#7f7f7f', marker='*', zorder=5, label='End (all features)')
    ax[0].set_aspect('equal', adjustable='datalim')
    ax[0].grid(alpha=0.3)
    ax[0].set_xlabel('X (m)  [right of first frame]')
    ax[0].set_ylabel('Y (m)  [toward top of first frame]')
    plen = sum(r['magnitude_m'] for r in rows if r['confident'])
    ax[0].set_title(f'VO route: land-only vs all features\nassumed altitude {a.altitude:g} m, FOV {a.fov:g} deg  '
                    f'| land-only: path {plen:.0f} m, end offset {math.hypot(lx[-1], ly[-1]):.1f} m')
    ax[0].legend(loc='best')

    idx = list(range(1, len(rows) + 1))
    ax[1].plot(idx, [r['n_inliers'] for r in rows], color='#1f77b4', label='land-only inliers')
    if base_rows:
        ax[1].plot(range(1, len(base_rows) + 1), [int(r['n_inliers']) for r in base_rows],
                   color='#9aa5b1', label='all-features inliers')
    ax[1].set_xlabel('frame pair #')
    ax[1].set_ylabel('inlier count')
    ax[1].grid(alpha=0.3)
    ax[1].legend()
    fig.tight_layout()
    fig.savefig(a.png, dpi=150)

    # ---- mask preview montage ----
    items, _ = base.list_sequence(a.directory)
    picks = [items[i][4] for i in (0, 9, len(items) // 3, len(items) // 2, 2 * len(items) // 3, len(items) - 1)]
    tiles = []
    for p in picks:
        img = real_imread(p)
        vm = valid_mask(img)
        ov = img.copy()
        ov[vm == 0] = (ov[vm == 0] * 0.35 + np.array([0, 0, 255]) * 0.65).astype(np.uint8)
        cv2.putText(ov, os.path.basename(p)[-12:-4], (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        tiles.append(ov)
    montage = np.vstack([np.hstack(tiles[:3]), np.hstack(tiles[3:])])
    cv2.imwrite(a.mask_preview, montage)

    if base_rows:
        d = math.hypot(lx[-1] - bx[-1], ly[-1] - by[-1])
        print(f"\nEnd points differ by {d:.1f} m between land-only and all-features runs")
    n_ok = sum(r['confident'] for r in rows)
    print(f"Done: {len(rows)} pairs, {n_ok} confident. CSV: {a.out}  PNG: {a.png}  mask preview: {a.mask_preview}")


if __name__ == '__main__':
    main()
