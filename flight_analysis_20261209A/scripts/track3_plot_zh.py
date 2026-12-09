"""fig6_track_vo_gps_h_zh.png: one clean track plot for 20261209A - actual GPS, the VO the Jetson computed live
(cam1, vo_log.csv, raw output re-zeroed at take-off) and approach H (cam1, image heading, red)."""
import os, io, time, pickle
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
plt.rcParams.update({"font.family": ["Microsoft JhengHei", "DejaVu Sans"], "axes.unicode_minus": False, "font.size": 11, "axes.grid": True, "grid.alpha": 0.3})
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb")); gps, res = T["gps"], T["res"]
S = {s["variant"]: s for s in T["summ"]}
J = pickle.load(open(os.path.join(HERE, "onboard.pkl"), "rb")); js = J["summ"]
H = res["H_cam1"]

fig, ax = plt.subplots(figsize=(10, 8.4))
ax.plot(*gps.T, "-", color="k", lw=4, alpha=0.5, label=f"實際 GPS（Pixhawk，航程 {S['H_cam1']['gps_path_m']} m）", zorder=1)
ax.plot(*J["raw"].T, "--", color="#1f77b4", lw=2.0, zorder=2,
        label=f"VO 計算（Jetson 機上即時，cam1）  RMSE {js['rmse_raw_m']} m，終點 {js['end_raw_m']} m")
ax.plot(*H["vo"].T, "-", color="#d62728", lw=2.2, zorder=3,
        label=f"H（cam1，機身姿態＋影像航向）  RMSE {S['H_cam1']['rmse_m']} m，終點 {S['H_cam1']['end_m']} m")
for v, c, mk in ((gps, "k", "D"), (J["raw"], "#1f77b4", "s"), (H["vo"], "#d62728", "s")):
    ax.plot(*v[-1], mk, color=c, ms=9, mec="k", zorder=5)
ax.plot(0, 0, "o", ms=13, mfc="limegreen", mec="k", zorder=6, label="起飛點")
ax.plot([], [], "s", color="0.5", mec="k", ms=8, label="終點（shot %d，下降中 %.0f m）" % (T["meta"][-1]["shot"], T["meta"][-1]["alt"]))
ax.set_aspect("equal"); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)")
ax.legend(fontsize=10, loc="upper center", bbox_to_anchor=(0.5, -0.09), ncol=1)
ax.set_title("2026-12-09 第 A 趟 – VO 計算 vs 實際 GPS vs 方法 H", fontsize=14, fontweight="bold")
ax.text(0.01, 0.01, "VO 計算：Jetson 原始輸出，只在起飛點歸零，未做任何對齊\nH：以第 1 段直線航段對齊一次方向", transform=ax.transAxes,
        fontsize=9, color="0.35", va="bottom")
fig.tight_layout()
buf = io.BytesIO(); fig.savefig(buf, dpi=150, format="png", bbox_inches="tight", pad_inches=0.08)
for i in range(20):
    try:
        open(os.path.join(OUT, "fig6_track_vo_gps_h_zh.png"), "wb").write(buf.getvalue()); break
    except OSError:
        time.sleep(0.5)
print("ok")
