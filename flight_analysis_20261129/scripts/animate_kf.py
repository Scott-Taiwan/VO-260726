"""Animate the causal keyframe VO (cam1, GPS lost from take-off) against the GPS ground truth.
usage: python animate_kf.py [fps]   -> ../KF_VO_anim_cam1.mp4 / .gif / _last_frame.png
"""
import os, sys
import numpy as np
import cv2
from PIL import Image
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
fps = float(sys.argv[1]) if len(sys.argv) > 1 else 4
sys.argv = sys.argv[:1]
from kf_eval import load, heading_rot, evaluate  # noqa: E402

plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]; plt.rcParams["axes.unicode_minus"] = False
PH = "C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/photo_obtained/20261129_result/cam1"
J, F, shots, G, V = load("final")
M, E, e = evaluate(V, G, shots, heading_rot(V, G, shots))
n = len(F); baro = np.array([r["rel_alt"] for r in F]); tilt = np.array([r["tilt_deg"] for r in F])
age = np.array([r["oldest_ref_age"] for r in F]); hacc = np.array([r["hacc"] for r in F])
gs_ = np.r_[0, np.abs(np.diff(G))]
cmap = plt.get_cmap("viridis"); norm = plt.Normalize(shots.min(), shots.max())

W, H, DPI = 1600, 900, 100
fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI)
gs = fig.add_gridspec(2, 2, width_ratios=[1.25, 1], height_ratios=[1.1, 1], left=0.045, right=0.95, top=0.91, bottom=0.07,
                      wspace=0.16, hspace=0.28)
ax = fig.add_subplot(gs[:, 0]); axi = fig.add_subplot(gs[0, 1]); axe = fig.add_subplot(gs[1, 1])
fig.suptitle(f"2026-11-29  cam1 (77° 雲台)  即時關鍵幀 VO vs GPS — GPS 從起飛即失效", fontsize=16, fontweight="bold")

ax.plot(G.real, G.imag, "-", color="0.86", lw=4, zorder=1)
g_ln, = ax.plot([], [], "-", color="black", lw=3, alpha=0.6, zorder=2, label="GPS 真值（僅比對，未輸入）")
lc = LineCollection([], cmap=cmap, norm=norm, linewidths=2.3, zorder=3); ax.add_collection(lc)
lcs = ax.scatter([], [], s=30, facecolors="none", edgecolors="tab:red", lw=1.3, zorder=4, label="迴圈閉合（比對到 40 張以前的關鍵幀）")
link, = ax.plot([], [], "-", color="red", lw=1.5, zorder=6, label="目前誤差")
g_cur, = ax.plot([], [], "D", ms=10, mfc="white", mec="black", mew=2, zorder=7, label="GPS 目前位置")
v_cur, = ax.plot([], [], "o", ms=14, mfc="none", mec="red", mew=2.5, zorder=7, label="VO 目前位置")
lbl = ax.text(0, 0, "", fontsize=12, fontweight="bold", color="red", zorder=8, bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="red", alpha=0.85))
ax.plot(0, 0, "o", ms=12, mfc="limegreen", mec="k", zorder=6, label="起飛點 Home")
allp = np.r_[E, G]; pad = 6
ax.set_xlim(allp.real.min() - pad, allp.real.max() + pad); ax.set_ylim(allp.imag.min() - pad, allp.imag.max() + pad)
ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.set_xlabel("東 E (m)"); ax.set_ylabel("北 N (m)")
ax.legend(loc="lower left", fontsize=8.5)

axi.set_axis_off(); img = axi.imshow(cv2.cvtColor(cv2.imread(f"{PH}/{F[0]['file']}"), cv2.COLOR_BGR2RGB)); ttl = axi.set_title("", fontsize=11)

axe.plot(shots, e, "-", color="tab:red", lw=1, alpha=0.25)
e_ln, = axe.plot([], [], "-", color="tab:red", lw=2)
axe.set_xlim(shots[0], shots[-1]); axe.set_ylim(0, e.max() * 1.6)
axe.set_xlabel("相片序號 (shot)"); axe.set_ylabel("位置誤差 (m)", color="tab:red"); axe.grid(alpha=0.3)
axa = axe.twinx(); axa.plot(shots, baro, "-", color="tab:blue", lw=1, alpha=0.25)
a_ln, = axa.plot([], [], "-", color="tab:blue", lw=1.8); axa.set_ylim(0, 60); axa.set_ylabel("Pixhawk 高度 (m)", color="tab:blue")
vline = axe.axvline(shots[0], color="0.3", lw=1.2)
info = axe.text(0.01, 0.97, "", transform=axe.transAxes, va="top", fontsize=10, zorder=10, bbox=dict(boxstyle="round", fc="white", ec="0.6", alpha=0.92))
axe.set_zorder(axa.get_zorder() + 1); axe.patch.set_visible(False)
STAT = {"WAIT_ALT": "等待離地 (高度 < 3 m)", "INIT": "初始化（第一張關鍵幀）", "OK": "配對 OK", "ON_GROUND": "已著地"}


def render(k):
    r = F[k]
    g_ln.set_data(G[:k + 1].real, G[:k + 1].imag)
    if k > 0:
        P = np.c_[E.real, E.imag]
        lc.set_segments(np.stack([P[:k], P[1:k + 1]], 1)); lc.set_array(shots[:k].astype(float))
    lk = np.where(age[:k + 1] > 40)[0]
    lcs.set_offsets(np.c_[E[lk].real, E[lk].imag] if len(lk) else np.empty((0, 2)))
    link.set_data([E[k].real, G[k].real], [E[k].imag, G[k].imag])
    g_cur.set_data([G[k].real], [G[k].imag]); v_cur.set_data([E[k].real], [E[k].imag])
    lbl.set_position((E[k].real + 2, E[k].imag + 2)); lbl.set_text(str(shots[k]))
    img.set_data(cv2.cvtColor(cv2.imread(f"{PH}/{r['file']}"), cv2.COLOR_BGR2RGB))
    ttl.set_text(f"{r['file'].split('_cam1')[0]}_cam1   參考影像 {r['refs'] if r['refs'] else '-'}")
    ttl.set_color("tab:red" if age[k] > 40 else ("red" if r["status"].startswith("FAIL") else "black"))
    e_ln.set_data(shots[:k + 1], e[:k + 1]); a_ln.set_data(shots[:k + 1], baro[:k + 1]); vline.set_xdata([shots[k]] * 2)
    lc_txt = f"   ← 迴圈閉合（{age[k]} 張前）" if age[k] > 40 else ""
    info.set_text(f"shot {shots[k]}  ({k + 1}/{n})   高度 {baro[k]:.1f} m   {STAT.get(r['status'], r['status'])}\n"
                  f"VO 誤差 {e[k]:.1f} m   VO 自估精度 hacc {hacc[k]:.1f} m\n"
                  f"相機傾斜 {tilt[k]:.1f}°   配對點 {r['n_points']}{lc_txt}\n"
                  f"GPS 地速 {gs_[k]:.1f} m/s   計算時間 {r['ms']:.0f} ms")
    fig.canvas.draw()
    return np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()


base = os.path.join(OUT, "KF_VO_anim_cam1")
vw = cv2.VideoWriter(base + ".mp4", cv2.VideoWriter_fourcc(*"avc1"), fps, (W, H))
if not vw.isOpened(): vw = cv2.VideoWriter(base + ".mp4", cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
gif = []
for k in range(n):
    rgb = render(k); vw.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    gif.append(Image.fromarray(rgb).resize((W // 2, H // 2), Image.LANCZOS))
    if k == 150: cv2.imwrite(base + "_frame150.png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
for _ in range(int(fps * 3)): vw.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
vw.release()
gif[0].save(base + ".gif", save_all=True, append_images=gif[1:], duration=[int(1000 / fps)] * (n - 1) + [3000], loop=0, optimize=True)
cv2.imwrite(base + "_last_frame.png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
print("done", n)
