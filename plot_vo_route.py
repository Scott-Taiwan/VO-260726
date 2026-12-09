#!/usr/bin/env python3
"""
plot_vo_route.py -- route map of a flight folder written by photo_capture_dualcam_GPS_ATT_VO_imghead.py
(or replay_capture_imghead.py): real GPS vs the VO position, read straight from the photo FILE NAMES

    PHOTO_<time>_<nn>_cam1_<lat>_<lon>_<relalt>m_R<roll>_P<pitch>_Y<yaw>_VO<vo_lat>_<vo_lon>_E<err>m[_VOfail].png

    python3 plot_vo_route.py photo_obtained/20261209B_imghead_replay
    python3 plot_vo_route.py <folder> --cam 1 --label-every 30 --out route.png

Output (default <folder>/VO_route_cam<N>.png):
  left : map in metres from the first photo -- GPS (black/grey), VO (red), start / end markers,
         error lines GPS<->VO every --label-every shots with the error value, the largest error,
         VO failures (x), the shot where the heading anchor locked (from vo_log.csv, if present)
  right: position error vs shot, with the relative altitude underneath; summary box
         (RMSE, max, end, path lengths, failures).
No GPS / VO data outside the file names is needed; vo_log.csv is only used for the anchor shot.
"""
import argparse
import csv
import glob
import math
import os
import re

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

NUM = r'[+-]?\d+(?:\.\d+)?'
NAME = re.compile(rf'^PHOTO_(\d{{14}})_(\d+)_cam(\d)_({NUM})_({NUM})_({NUM})m(?:_stale)?'
                  rf'_R({NUM})_P({NUM})_Y({NUM})(?:_attstale)?'
                  rf'(?:_VO({NUM})_({NUM})|_VOnogps)?(?:_E({NUM})m|_Enogps)?(_VOfail)?(_VOskip)?\.png$')

# Chinese labels if a CJK font is installed (Windows: Microsoft JhengHei; Jetson: fonts-noto-cjk), else English
CJK = [f for f in ('Microsoft JhengHei', 'Noto Sans CJK TC', 'Noto Sans CJK JP', 'Noto Sans CJK SC',
                   'WenQuanYi Zen Hei', 'Droid Sans Fallback')
       if any(x.name == f for x in font_manager.fontManager.ttflist)]
ZH = bool(CJK)
T = (lambda zh, en: zh) if ZH else (lambda zh, en: en)


def parse(folder, cam):
    files = set()
    for d in (folder, os.path.join(folder, f'cam{cam}')):
        files |= set(glob.glob(os.path.join(d, f'PHOTO_*_cam{cam}_*.png')))
    recs, skipped = [], 0
    for f in files:
        m = NAME.match(os.path.basename(f))
        if not m:
            skipped += 1
            continue
        g = m.groups()
        recs.append(dict(shot=int(g[1]), time=g[0], lat=float(g[3]), lon=float(g[4]), alt=float(g[5]),
                         yaw=float(g[8]),
                         vlat=float(g[9]) if g[9] else None, vlon=float(g[10]) if g[10] else None,
                         err=float(g[11]) if g[11] else None, fail=bool(g[12]), skip=bool(g[13])))
    recs.sort(key=lambda r: r['shot'])
    return recs, skipped


def anchor_shot(folder, cam):
    p = os.path.join(folder, 'vo_log.csv')
    if not os.path.isfile(p):
        return None, None
    try:
        rows = [r for r in csv.DictReader(open(p, encoding='utf-8-sig')) if r.get('cam') == str(cam)]
        lock = next((int(r['shot']) for r in rows if r.get('anchor_locked') == '1'), None)
        first = next((int(r['shot']) for r in rows if r.get('anchor_n') and int(r['anchor_n']) > 0), None)
        return first, lock
    except (KeyError, ValueError):
        return None, None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder')
    ap.add_argument('--cam', type=int, default=1)
    ap.add_argument('--label-every', type=int, default=0,
                    help='draw + label the GPS-VO error every N shots (default: about 15 over the flight)')
    ap.add_argument('--out', default=None, help='default <folder>/VO_route_cam<N>.png')
    a = ap.parse_args()

    recs, skipped = parse(a.folder, a.cam)
    recs = [r for r in recs if r['vlat'] is not None]
    if not recs:
        raise SystemExit(f"no cam{a.cam} photo with a _VO<lat>_<lon> part in {a.folder} "
                         f"({skipped} names not recognised) -- was it recorded with the imghead program?")
    lat0, lon0 = recs[0]['lat'], recs[0]['lon']
    kx = 111320.0 * math.cos(math.radians(lat0))
    ne = lambda la, lo: np.array([(lo - lon0) * kx, (la - lat0) * 111320.0])     # x = east, y = north
    gps = np.array([ne(r['lat'], r['lon']) for r in recs])
    vo = np.array([ne(r['vlat'], r['vlon']) for r in recs])
    shot = np.array([r['shot'] for r in recs])
    alt = np.array([r['alt'] for r in recs])
    err = np.array([r['err'] if r['err'] is not None else np.nan for r in recs])
    fail = np.array([r['fail'] for r in recs])
    ok = ~np.isnan(err)
    rmse = float(np.sqrt(np.nanmean(err ** 2)))
    imax = int(np.nanargmax(err))
    path = lambda p: float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())
    first_anc, lock = anchor_shot(a.folder, a.cam)
    every = a.label_every or max(5, int(round(len(recs) / 15 / 5.0)) * 5)

    plt.rcParams.update({'font.family': CJK + ['DejaVu Sans'], 'axes.unicode_minus': False, 'font.size': 11,
                         'axes.grid': True, 'grid.alpha': 0.3})
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(17, 8.2), gridspec_kw=dict(width_ratios=[1.15, 1]))

    # ── map ──
    ax.plot(*gps.T, '-', color='0.35', lw=4, alpha=0.45, zorder=1,
            label=T(f'實際 GPS（航程 {path(gps):.1f} m）', f'real GPS (path {path(gps):.1f} m)'))
    ax.plot(*vo.T, '-', color='#d62728', lw=2.2, zorder=3,
            label=T(f'VO 演算（航程 {path(vo):.1f} m）', f'VO estimate (path {path(vo):.1f} m)'))
    # error labels every `every` shots, but only where the drone is somewhere new (take-off / landing /
    # hover shots all sit on one spot) and not on top of an earlier label
    lab = []
    for i in range(0, len(recs), every):
        if (not ok[i] or i == 0 or np.linalg.norm(gps[i] - gps[imax]) < 18.0
                or any(np.linalg.norm(gps[i] - gps[j]) < 10.0 for j in lab + [0, len(recs) - 1])):
            continue
        lab.append(i)
    for i in lab:
        ax.plot([gps[i, 0], vo[i, 0]], [gps[i, 1], vo[i, 1]], '-', color='#1f77b4', lw=1.1, zorder=2)
        ax.plot(*gps[i], 'o', ms=4, color='0.25', zorder=4)
        ax.annotate(f"#{shot[i]}\n{err[i]:.1f} m", vo[i], xytext=(6, 6), textcoords='offset points', fontsize=8.5,
                    color='#1f77b4', bbox=dict(boxstyle='round,pad=0.2', fc='white', ec='none', alpha=0.75), zorder=6)
    ax.plot([gps[imax, 0], vo[imax, 0]], [gps[imax, 1], vo[imax, 1]], '-', color='#ff7f0e', lw=2.2, zorder=5)
    ax.annotate(T(f"最大誤差 {err[imax]:.2f} m\n(#{shot[imax]})", f"max error {err[imax]:.2f} m\n(#{shot[imax]})"),
                vo[imax], xytext=(12, -26), textcoords='offset points', fontsize=9.5, color='#ff7f0e', fontweight='bold',
                arrowprops=dict(arrowstyle='-', color='#ff7f0e'), zorder=7,
                bbox=dict(boxstyle='round,pad=0.25', fc='white', ec='#ff7f0e', alpha=0.85))
    if fail.any():
        ax.plot(*vo[fail].T, 'x', color='k', ms=7, mew=1.6, zorder=6,
                label=T(f'VO 失敗（{int(fail.sum())} 張）', f'VO failed ({int(fail.sum())})'))
    if lock is not None and lock in shot:
        i = int(np.where(shot == lock)[0][0])
        ax.plot(*vo[i], '*', ms=17, mfc='gold', mec='k', zorder=8,
                label=T(f'航向定向鎖定（#{lock}）', f'heading anchor locked (#{lock})'))
    ax.plot(*gps[0], 'o', ms=14, mfc='limegreen', mec='k', zorder=9, label=T(f'起點（#{shot[0]}）', f'start (#{shot[0]})'))
    ax.plot(*gps[-1], 'D', ms=10, mfc='0.3', mec='k', zorder=9, label=T(f'GPS 終點（#{shot[-1]}）', f'GPS end (#{shot[-1]})'))
    ax.plot(*vo[-1], 's', ms=10, mfc='#d62728', mec='k', zorder=9,
            label=T(f'VO 終點（誤差 {err[-1]:.2f} m）', f'VO end (error {err[-1]:.2f} m)'))
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_xlabel(T('東 (m)', 'East (m)')); ax.set_ylabel(T('北 (m)', 'North (m)'))
    ax.legend(fontsize=9.5, loc='upper center', bbox_to_anchor=(0.5, -0.08), ncol=2)
    ax.set_title(T(f'路線圖 cam{a.cam}：GPS 與 VO（藍線 = 每 {every} 張的誤差）',
                   f'Route cam{a.cam}: GPS vs VO (blue = error every {every} shots)'), fontsize=13, fontweight='bold')

    # ── error vs shot ──
    ax2.plot(shot, err, '-', color='#d62728', lw=2, label=T('VO 位置誤差', 'VO position error'))
    if fail.any():
        ax2.plot(shot[fail], err[fail], 'x', color='k', ms=7, mew=1.6, label=T('VO 失敗', 'VO failed'))
    ax2.plot(shot[imax], err[imax], 'o', ms=9, mfc='none', mec='#ff7f0e', mew=2)
    ax2.axhline(rmse, color='#d62728', ls=':', lw=1.2)
    ax2.text(shot[0], rmse, f'RMSE {rmse:.2f} m', va='bottom', ha='left', color='#d62728', fontsize=9,
             bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=0.8))
    if first_anc is not None and lock is not None:
        ax2.axvspan(first_anc, lock, color='gold', alpha=0.25,
                    label=T(f'航向取樣區間 #{first_anc}–#{lock}', f'heading anchor window #{first_anc}-#{lock}'))
    ax2.set_ylim(0, max(np.nanmax(err) * 1.25, 1.0))
    ax2.set_xlabel(T('相片序號 (shot)', 'shot')); ax2.set_ylabel(T('與 GPS 的距離 (m)', 'distance to GPS (m)'))
    a3 = ax2.twinx(); a3.fill_between(shot, alt, color='0.6', alpha=0.15); a3.grid(False)
    a3.set_ylim(0, max(alt.max() * 2.2, 1)); a3.set_ylabel(T('相對高度 (m)', 'relative altitude (m)'), color='0.45')
    ax2.legend(fontsize=9.5, loc='upper left')
    ax2.set_title(T('位置誤差（灰色 = 高度）', 'Position error (grey = altitude)'), fontsize=13, fontweight='bold')
    txt = T(f"照片 {len(recs)} 張（#{shot[0]}–#{shot[-1]}）\nRMSE {rmse:.2f} m\n最大 {err[imax]:.2f} m（#{shot[imax]}）\n"
            f"終點 {err[-1]:.2f} m\n航程 VO {path(vo):.1f} m / GPS {path(gps):.1f} m（{(path(vo) / path(gps) - 1) * 100:+.1f}%）\n"
            f"VO 失敗 {int(fail.sum())} 張",
            f"photos {len(recs)} (#{shot[0]}-#{shot[-1]})\nRMSE {rmse:.2f} m\nmax {err[imax]:.2f} m (#{shot[imax]})\n"
            f"end {err[-1]:.2f} m\npath VO {path(vo):.1f} m / GPS {path(gps):.1f} m ({(path(vo) / path(gps) - 1) * 100:+.1f}%)\n"
            f"VO failed {int(fail.sum())}")
    ax2.text(0.98, 0.97, txt, transform=ax2.transAxes, ha='right', va='top', fontsize=10,
             bbox=dict(boxstyle='round', fc='white', ec='0.6', alpha=0.9))
    name = os.path.basename(os.path.normpath(a.folder))
    fig.suptitle(T(f'{name} – VO 路線與誤差', f'{name} - VO route and error'), fontsize=14, fontweight='bold')
    fig.tight_layout()
    out = a.out or os.path.join(a.folder, f'VO_route_cam{a.cam}.png')
    fig.savefig(out, dpi=140, bbox_inches='tight')
    print(f"{len(recs)} photos (#{shot[0]}-#{shot[-1]}), RMSE {rmse:.2f} m, max {err[imax]:.2f} m at #{shot[imax]}, "
          f"end {err[-1]:.2f} m, VO failed {int(fail.sum())}" + (f", {skipped} names skipped" if skipped else '')
          + f"\n-> {out}")


if __name__ == '__main__':
    main()
