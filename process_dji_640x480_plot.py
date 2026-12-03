#!/usr/bin/env python3
"""
VO route for the DJI-drone/640x480 sequence (DJI_yyyymmddhhmmss_NNNN_D.JPG).

Reuses process_dji_sequence.process_sequence() unchanged; only the file
listing is replaced because these filenames have no _WxH suffix (size is read
from the image). Altitude and FOV are ASSUMPTIONS (photos carry no EXIF):
defaults match the earlier DJ_photo run (60 m, 84 deg diagonal FOV), so the
metric scale is an estimate, not a calibrated measurement.

Usage:
    python process_dji_640x480_plot.py DJI-drone/640x480 --altitude 60 \
        --out dji_640x480_vo_results.csv --png dji_640x480_vo_route.png
"""
import argparse
import csv
import math
import os
import re

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import process_dji_sequence as pds

NAME_RE = re.compile(r'^DJI_(\d{14})_(\d{4})_D\.JPG$', re.IGNORECASE)


def list_sequence(directory):
    items, skipped = [], []
    for name in os.listdir(directory):
        m = NAME_RE.match(name)
        if not m:
            skipped.append(name)
            continue
        path = os.path.join(directory, name)
        img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        if img is None:
            skipped.append(name)
            continue
        h, w = img.shape
        items.append((int(m.group(2)), m.group(1), w, h, path))
    items.sort(key=lambda x: x[0])
    return items, skipped


def plot(rows, png, altitude, fov):
    xs = [0.0] + [r['traj_x_m'] for r in rows]
    # image-frame y points down; flip so "up" on the plot = toward top of frame 0
    ys = [0.0] + [-r['traj_y_m'] for r in rows]
    bad = [i + 1 for i, r in enumerate(rows) if not r['confident']]

    fig = plt.figure(figsize=(13, 7.5))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.5, 1])
    ax = fig.add_subplot(gs[:, 0])
    ax.plot(xs, ys, '-', color='#1f77b4', lw=1.6, label='VO estimated route')
    ax.scatter(xs[1:], ys[1:], s=9, color='#1f77b4', zorder=3)
    if bad:
        ax.scatter([xs[i] for i in bad], [ys[i] for i in bad], s=40, facecolors='none',
                   edgecolors='#d62728', lw=1.3, zorder=4, label=f'low-confidence / failed pair ({len(bad)})')
    ax.scatter(xs[0], ys[0], s=110, color='#2ca02c', marker='o', zorder=5, label='Start')
    ax.scatter(xs[-1], ys[-1], s=130, color='#d62728', marker='*', zorder=5, label='End')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(alpha=0.3)
    ax.set_xlabel('X (m)  [right of first frame]')
    ax.set_ylabel('Y (m)  [toward top of first frame]')
    ax.set_title(f'VO estimated route  ({len(rows) + 1} frames)\n'
                 f'assumed altitude {altitude:g} m, diagonal FOV {fov:g} deg')
    ax.legend(loc='best')
    total = sum(r['magnitude_m'] for r in rows if r['confident'])
    ax.text(0.01, 0.01, f'End offset: {math.hypot(xs[-1], ys[-1]):.1f} m   Path length: {total:.1f} m',
            transform=ax.transAxes, fontsize=9, bbox=dict(fc='white', ec='0.7'))

    idx = list(range(1, len(rows) + 1))
    a2 = fig.add_subplot(gs[0, 1])
    a2.bar(idx, [r['magnitude_m'] for r in rows], color=['#1f77b4' if r['confident'] else '#d62728' for r in rows])
    a2.set_ylabel('step (m)')
    a2.set_title('Per-step displacement (red = low confidence)')
    a2.grid(alpha=0.3)
    a3 = fig.add_subplot(gs[1, 1])
    a3.plot(idx, [r['n_inliers'] / max(r['n_matches'], 1) for r in rows], color='#ff7f0e')
    a3.set_ylabel('inlier ratio')
    a3.set_xlabel('frame pair #')
    a3.set_ylim(0, 1.05)
    a3.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(png, dpi=150)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('directory')
    ap.add_argument('--altitude', type=float, default=60.0)
    ap.add_argument('--fov', type=float, default=84.0)
    ap.add_argument('--out', default='dji_640x480_vo_results.csv')
    ap.add_argument('--png', default='dji_640x480_vo_route.png')
    a = ap.parse_args()

    pds.list_dji_sequence = list_sequence
    rows = pds.process_sequence(a.directory, a.altitude, a.fov)

    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    plot(rows, a.png, a.altitude, a.fov)
    n_ok = sum(r['confident'] for r in rows)
    print(f"\nDone: {len(rows)} pairs, {n_ok} confident. CSV: {a.out}  PNG: {a.png}")


if __name__ == '__main__':
    main()
