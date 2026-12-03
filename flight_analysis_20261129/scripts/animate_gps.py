"""Animate VO (calibrated, Pixhawk altitude, start-aligned) against the GPS ground truth, shot by shot.

usage: python animate_gps.py <variant> [fps]      variant e.g. cam1_baro_calib / cam0_baro_calib / fused_baro_calib
writes ../VO_anim_F3_<cam>.mp4 / .gif / _last_frame.png
"""
import json, os, sys
import numpy as np
import cv2
from PIL import Image
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
PH = "C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/photo_obtained/20261129_result"

var = sys.argv[1]; fps = float(sys.argv[2]) if len(sys.argv) > 2 else 4
key = var.split("_")[0]
T = json.load(open(os.path.join(HERE, "traj.json")))
S = {s["variant"]: s for s in T["summ"]}[var]
r = T["res"][var]; meta = T["meta"]; n = len(meta)
vo = np.array(r["vo_init"]); gps = np.array(T["gps"]); err = np.array(r["err_init"])
baro = np.array(T["baro"]); shots = np.array([m["shot"] for m in meta]); src = r["src"]
fail = np.array([s == "FAIL" for s in src])
sp_g = np.r_[0, np.linalg.norm(np.diff(gps, axis=0), axis=1)]
cams = ["cam0", "cam1"] if key == "fused" else [key]
NAME = {"cam0": "cam0 (166° 廣角)", "cam1": "cam1 (77°)", "fused": "雙鏡頭融合"}[key]
cmap = plt.get_cmap("viridis"); norm = plt.Normalize(shots.min(), shots.max())


def photo(k):
    ims = [cv2.cvtColor(cv2.imread(f"{PH}/{c}/{meta[k]['file'].replace('_cam0_', f'_{c}_')}"), cv2.COLOR_BGR2RGB) for c in cams]
    return ims[0] if len(ims) == 1 else np.hstack([ims[0], np.full((720, 20, 3), 255, np.uint8), ims[1]])


W, H, DPI = 1600, 900, 100
fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI)
gs = fig.add_gridspec(2, 2, width_ratios=[1.25, 1], height_ratios=[1.1, 1], left=0.045, right=0.95, top=0.91, bottom=0.07,
                      wspace=0.16, hspace=0.28)
ax = fig.add_subplot(gs[:, 0]); axi = fig.add_subplot(gs[0, 1]); axe = fig.add_subplot(gs[1, 1])
fig.suptitle(f"2026-11-29  50 m — {NAME}  VO 航跡 vs GPS 真值", fontsize=16, fontweight="bold")

ax.plot(*gps.T, "-", color="0.85", lw=4, zorder=1)                      # full GPS route preview
ax.plot(*vo.T, "-", color="0.9", lw=1, zorder=1)
g_ln, = ax.plot([], [], "-", color="black", lw=3, alpha=0.6, zorder=2, label="GPS 真值 (Pixhawk)")
lc = LineCollection([], cmap=cmap, norm=norm, linewidths=2.2, zorder=3); ax.add_collection(lc)
fx = ax.scatter([], [], marker="x", c="red", s=60, zorder=5, label="配對失敗")
link, = ax.plot([], [], "-", color="red", lw=1.5, zorder=6, label="目前誤差")
g_cur, = ax.plot([], [], "D", ms=10, mfc="white", mec="black", mew=2, zorder=7, label="GPS 目前位置")
v_cur, = ax.plot([], [], "o", ms=14, mfc="none", mec="red", mew=2.5, zorder=7, label="VO 目前位置")
lbl = ax.text(0, 0, "", fontsize=12, fontweight="bold", color="red", zorder=8,
              bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="red", alpha=0.85))
ax.plot(0, 0, "o", ms=12, mfc="limegreen", mec="k", zorder=6, label="起點 Home")
allp = np.vstack([vo, gps]); pad = 6
ax.set_xlim(allp[:, 0].min() - pad, allp[:, 0].max() + pad); ax.set_ylim(allp[:, 1].min() - pad, allp[:, 1].max() + pad)
ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.set_xlabel("東 E (m)"); ax.set_ylabel("北 N (m)")
ax.legend(loc="lower left", fontsize=8.5, ncol=2)

axi.set_axis_off(); img = axi.imshow(photo(0)); ttl = axi.set_title("", fontsize=11)

axe.plot(shots, err, "-", color="tab:red", lw=1, alpha=0.25)
e_ln, = axe.plot([], [], "-", color="tab:red", lw=2, label="VO 與 GPS 距離 (m)")
axe.set_xlim(shots[0], shots[-1]); axe.set_ylim(0, err.max() * 1.1)
axe.set_xlabel("相片序號 (shot)"); axe.set_ylabel("位置誤差 (m)", color="tab:red"); axe.grid(alpha=0.3)
axa = axe.twinx(); axa.plot(shots, baro, "-", color="tab:blue", lw=1, alpha=0.25)
a_ln, = axa.plot([], [], "-", color="tab:blue", lw=1.8); axa.set_ylim(0, 60); axa.set_ylabel("Pixhawk 高度 (m)", color="tab:blue")
vline = axe.axvline(shots[0], color="0.3", lw=1.2)
info = axe.text(0.01, 0.97, "", transform=axe.transAxes, va="top", fontsize=10.5, zorder=10,
                bbox=dict(boxstyle="round", fc="white", ec="0.6", alpha=0.92))


def render(k):
    g_ln.set_data(gps[:k + 1, 0], gps[:k + 1, 1])
    if k > 0:
        lc.set_segments(np.stack([vo[:k], vo[1:k + 1]], axis=1)); lc.set_array(shots[:k].astype(float))
    fk = np.where(fail[:k + 1])[0]; fx.set_offsets(vo[fk] if len(fk) else np.empty((0, 2)))
    link.set_data([vo[k, 0], gps[k, 0]], [vo[k, 1], gps[k, 1]])
    g_cur.set_data([gps[k, 0]], [gps[k, 1]]); v_cur.set_data([vo[k, 0]], [vo[k, 1]])
    lbl.set_position((vo[k, 0] + 2, vo[k, 1] + 2)); lbl.set_text(str(shots[k]))
    img.set_data(photo(k))
    names = "   ".join(meta[k]["file"].replace("_cam0_", f"_{c}_").split("_" + c)[0] + f"_{c}" for c in cams)
    ttl.set_text(f"{names}   {meta[k]['time'][11:19]}"); ttl.set_color("red" if fail[k] else "black")
    e_ln.set_data(shots[:k + 1], err[:k + 1]); a_ln.set_data(shots[:k + 1], baro[:k + 1]); vline.set_xdata([shots[k]] * 2)
    info.set_text(f"shot {shots[k]}  ({k + 1}/{n})   高度 {baro[k]:.1f} m\n"
                  f"GPS 地速 {sp_g[k]:.1f} m/s   離家 {np.hypot(*gps[k]):.1f} m\n"
                  f"VO 誤差 {err[k]:.1f} m   {'配對失敗(沿用前位置)' if fail[k] else '配對 OK'}")
    fig.canvas.draw()
    return np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()


base = os.path.join(OUT, f"VO_anim_F3_{key}")
vw = cv2.VideoWriter(base + ".mp4", cv2.VideoWriter_fourcc(*"avc1"), fps, (W, H))
if not vw.isOpened(): vw = cv2.VideoWriter(base + ".mp4", cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
gif = []
for k in range(n):
    rgb = render(k); vw.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    gif.append(Image.fromarray(rgb).resize((W // 2, H // 2), Image.LANCZOS))
for _ in range(int(fps * 3)): vw.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
vw.release()
gif[0].save(base + ".gif", save_all=True, append_images=gif[1:], duration=[int(1000 / fps)] * (n - 1) + [3000], loop=0, optimize=True)
cv2.imwrite(base + "_last_frame.png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
print("done", var, n)
