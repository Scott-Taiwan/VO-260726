"""Animate one VO trajectory (path grows shot by shot) next to the actual photo + altitude profile.

usage: python animate_vo.py <result_csv> <photo_dir> <flight> <camera> <out_basename> [fps]
writes <out_basename>.mp4 (OpenCV) and <out_basename>.gif (Pillow, smaller)
"""
import csv, os, sys
import numpy as np
import cv2
from PIL import Image
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

src, photo_dir, fl, cam, out = sys.argv[1:6]
fps = float(sys.argv[6]) if len(sys.argv) > 6 else 4
rows = [r for r in csv.DictReader(open(src, encoding="utf-8-sig")) if r["flight"] == fl and r["camera"] == cam]
n = len(rows)
xy = np.array([[float(r["x_m"]), float(r["y_m"])] for r in rows])
shots = np.array([int(r["shot"]) for r in rows])
alt = np.array([float(r["altitude_est_m"]) for r in rows])
spd = np.array([float(r["speed_mps"]) for r in rows])
cum = np.array([float(r["cum_dist_m"]) for r in rows])
fail = np.array([r["status"].startswith("FAIL") for r in rows])
name = {"F1_50m": "航班1  50 m", "F2_60m": "航班2  60 m"}[fl]
camn = {"cam0": "cam0 (166° 廣角)", "cam1": "cam1 (77°)"}[cam]
cmap = plt.get_cmap("viridis")
norm = plt.Normalize(shots.min(), shots.max())

W, H, DPI = 1600, 900, 100
fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI)
span = np.ptp(xy, axis=0) + 10
if span[0] / span[1] > 1.6:   # wide path: trajectory across the top, photo + profile below
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.15], height_ratios=[1, 1], left=0.05, right=0.95,
                          top=0.92, bottom=0.07, wspace=0.18, hspace=0.22)
    ax = fig.add_subplot(gs[0, :]); axi = fig.add_subplot(gs[1, 0]); axa = fig.add_subplot(gs[1, 1])
else:                         # tall/square path: trajectory on the left
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.25], height_ratios=[1.55, 1], left=0.05, right=0.95,
                          top=0.91, bottom=0.07, wspace=0.12, hspace=0.25)
    ax = fig.add_subplot(gs[:, 0]); axi = fig.add_subplot(gs[0, 1]); axa = fig.add_subplot(gs[1, 1])
fig.suptitle(f"{name} — {camn}  VO 估算航跡動畫", fontsize=16, fontweight="bold")

# trajectory panel: faint full path as context, growing coloured path on top
ax.plot(xy[:, 0], xy[:, 1], "-", color="0.85", lw=1.2, zorder=1)
ax.plot(*xy[0], "o", ms=12, mfc="limegreen", mec="k", zorder=6, label=f"起點 Home (shot {shots[0]})")
ax.plot(*xy[-1], "s", ms=11, mfc="orange", mec="k", zorder=6, alpha=0.5, label=f"終點 (shot {shots[-1]})")
lc = LineCollection([], cmap=cmap, norm=norm, linewidths=2.4, zorder=3); ax.add_collection(lc)
dots = ax.scatter([], [], s=12, c=[], cmap=cmap, norm=norm, zorder=4, edgecolors="k", linewidths=0.3)
fx = ax.scatter([], [], marker="x", c="red", s=60, zorder=5, label="配對失敗")
cur, = ax.plot([], [], "o", ms=16, mfc="none", mec="red", mew=2.5, zorder=7)
cur_lbl = ax.text(0, 0, "", fontsize=12, fontweight="bold", color="red", zorder=8,
                  bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="red", alpha=0.85))
pad = 5
ax.set_xlim(xy[:, 0].min() - pad, xy[:, 0].max() + pad); ax.set_ylim(xy[:, 1].min() - pad, xy[:, 1].max() + pad)
ax.set_aspect("equal"); ax.grid(alpha=0.3)
ax.set_xlabel("X (m)  → 起始影像右方"); ax.set_ylabel("Y (m)  → 起始影像上方 (機頭)")
ax.legend(loc="upper right", fontsize=9)

# photo panel
axi.set_axis_off()
im0 = cv2.cvtColor(cv2.imread(os.path.join(photo_dir, rows[0]["file"])), cv2.COLOR_BGR2RGB)
img = axi.imshow(im0)
img_title = axi.set_title("", fontsize=12)

# altitude / speed panel
axa.plot(shots, alt, "-", color="tab:blue", lw=1, alpha=0.3)
alt_ln, = axa.plot([], [], "-", color="tab:blue", lw=2.2, label="估算高度 (m)")
axa.set_xlim(shots.min(), shots.max()); axa.set_ylim(0, alt.max() * 1.1)
axa.set_xlabel("相片序號 (shot)"); axa.set_ylabel("高度 (m)", color="tab:blue"); axa.grid(alpha=0.3)
axs = axa.twinx(); axs.set_ylim(0, max(spd.max() * 1.1, 1))
spd_ln, = axs.plot([], [], "-", color="tab:orange", lw=1.2, alpha=0.85)
axs.set_ylabel("地速 (m/s)", color="tab:orange")
vline = axa.axvline(shots[0], color="red", lw=1.5)
info = axa.text(0.01, 0.97, "", transform=axa.transAxes, va="top", fontsize=10.5,
                bbox=dict(boxstyle="round", fc="white", ec="0.6", alpha=0.9))


def render(k):
    r = rows[k]
    if k > 0:
        seg = np.stack([xy[:k], xy[1:k + 1]], axis=1)
        lc.set_segments(seg); lc.set_array(shots[:k].astype(float))
    dots.set_offsets(xy[:k + 1]); dots.set_array(shots[:k + 1].astype(float))
    fk = np.where(fail[:k + 1])[0]
    fx.set_offsets(xy[fk] if len(fk) else np.empty((0, 2)))
    cur.set_data([xy[k, 0]], [xy[k, 1]])
    cur_lbl.set_position((xy[k, 0] + 1.5, xy[k, 1] + 1.5)); cur_lbl.set_text(str(shots[k]))
    im = cv2.imread(os.path.join(photo_dir, r["file"]))
    img.set_data(cv2.cvtColor(im, cv2.COLOR_BGR2RGB))
    img_title.set_text(f"{r['file']}   {r['time'][11:19]}")
    img_title.set_color("red" if fail[k] else "black")
    alt_ln.set_data(shots[:k + 1], alt[:k + 1]); spd_ln.set_data(shots[:k + 1], spd[:k + 1])
    vline.set_xdata([shots[k], shots[k]])
    st = "配對失敗(沿用前位置)" if fail[k] else r["status"]
    ph = {"climb": "爬升", "cruise": "巡航", "descent": "下降"}.get(r["phase"], r["phase"])
    info.set_text(f"shot {shots[k]}  ({k + 1}/{n})   階段 {ph}\n"
                  f"高度 {alt[k]:5.1f} m   地速 {spd[k]:4.1f} m/s\n"
                  f"累積路徑 {cum[k]:6.1f} m   離家 {np.hypot(*xy[k]):5.1f} m\n"
                  f"狀態 {st}")
    fig.canvas.draw()
    return np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()


frames_gif = []
vw = None
for fourcc in ("avc1", "mp4v"):
    vw = cv2.VideoWriter(out + ".mp4", cv2.VideoWriter_fourcc(*fourcc), fps, (W, H))
    if vw.isOpened():
        print("mp4 codec:", fourcc); break
for k in range(n):
    rgb = render(k)
    vw.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    frames_gif.append(Image.fromarray(rgb).resize((W // 2, H // 2), Image.LANCZOS))
# hold the final frame ~3 s
for _ in range(int(fps * 3)):
    vw.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
vw.release()
dur = [int(1000 / fps)] * (n - 1) + [3000]
frames_gif[0].save(out + ".gif", save_all=True, append_images=frames_gif[1:], duration=dur, loop=0, optimize=True)
cv2.imwrite(out + "_last_frame.png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
print("done", n, "frames")
