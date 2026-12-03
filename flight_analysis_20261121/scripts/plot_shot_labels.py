"""Re-plot one VO trajectory from VO_result_20261121.csv with photo shot numbers on the path.

usage: python plot_shot_labels.py <result_csv> <flight> <camera> <out_png> [label_every]
"""
import csv, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

src, fl, cam, out = sys.argv[1:5]
every = int(sys.argv[5]) if len(sys.argv) > 5 else 5
rows = [r for r in csv.DictReader(open(src, encoding="utf-8-sig")) if r["flight"] == fl and r["camera"] == cam]
xy = np.array([[float(r["x_m"]), float(r["y_m"])] for r in rows])
shots = [int(r["shot"]) for r in rows]
fails = [i for i, r in enumerate(rows) if r["status"].startswith("FAIL")]

err = float(np.linalg.norm(xy[-1] - xy[0]))
# zoom panel: the landing-area cluster = frames from zoom_from to end (default last 40%)
zoom_from = int(sys.argv[6]) if len(sys.argv) > 6 else shots[int(len(shots) * 0.6)]
zi = [i for i, s in enumerate(shots) if s >= zoom_from]


def draw(ax, idx_label, fs, show_legend):
    seg = np.stack([xy[:-1], xy[1:]], axis=1)
    lc = LineCollection(seg, cmap="viridis", linewidths=2)
    lc.set_array(np.array(shots[:-1], float)); ax.add_collection(lc)
    ax.scatter(xy[:, 0], xy[:, 1], c=shots, cmap="viridis", s=14, zorder=3, edgecolors="k", linewidths=0.3)
    if fails:
        ax.scatter(xy[fails, 0], xy[fails, 1], marker="x", c="red", s=70, zorder=4, label=f"配對失敗 ({len(fails)})")
    for i in sorted(idx_label):
        ax.annotate(str(shots[i]), xy[i], fontsize=fs, color="red" if i in fails else "0.1", xytext=(4, 4),
                    textcoords="offset points", zorder=6,
                    bbox=dict(boxstyle="round,pad=0.1", fc="white", ec="none", alpha=0.75))
    ax.plot(*xy[0], "o", ms=13, mfc="limegreen", mec="k", zorder=5, label=f"起點 Home (shot {shots[0]})")
    ax.plot(*xy[-1], "s", ms=12, mfc="orange", mec="k", zorder=5, label=f"終點 降落 (shot {shots[-1]})")
    ax.plot([xy[0, 0], xy[-1, 0]], [xy[0, 1], xy[-1, 1]], "r--", lw=1, label=f"閉合誤差 {err:.2f} m")
    ax.set_aspect("equal"); ax.grid(alpha=0.3)
    ax.set_xlabel("X (m)  → 起始影像右方"); ax.set_ylabel("Y (m)  → 起始影像上方 (機頭)")
    if show_legend: ax.legend(loc="upper right", fontsize=9)
    return lc


fig, (ax, axz) = plt.subplots(1, 2, figsize=(19, 12), gridspec_kw=dict(width_ratios=[1, 1.15]))
lc = draw(ax, set(range(0, len(rows), every)) | set(fails) | {len(rows) - 1}, 8.5, True)
ax.autoscale(); ax.margins(0.05)
zx, zy = xy[zi, 0], xy[zi, 1]; pad = 2
ax.add_patch(plt.Rectangle((zx.min() - pad, zy.min() - pad), np.ptp(zx) + 2 * pad, np.ptp(zy) + 2 * pad,
                           fill=False, ec="0.3", ls=":", lw=1.2, zorder=2))
name = {"F1_50m": "航班1  50 m", "F2_60m": "航班2  60 m"}[fl]
camn = {"cam0": "cam0 (166° 廣角)", "cam1": "cam1 (77°)"}[cam]
ax.set_title(f"{name} — {camn}  VO 估算航跡\n相片序號：每 {every} 張 + 所有配對失敗(紅)", fontsize=13)

draw(axz, set(zi) | set(fails), 8, False)
axz.set_xlim(zx.min() - pad, zx.max() + pad); axz.set_ylim(zy.min() - pad, zy.max() + pad)
axz.set_title(f"放大：降落區 (shot {shots[zi[0]]}–{shots[-1]})，每張皆標示", fontsize=13)
cb = fig.colorbar(lc, ax=[ax, axz], fraction=0.02, pad=0.02); cb.set_label("相片序號 (shot)")
fig.savefig(out, dpi=160, bbox_inches="tight")
print(out, len(rows), "frames,", len(fails), "fails")
