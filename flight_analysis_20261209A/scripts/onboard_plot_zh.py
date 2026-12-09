"""fig5_onboard_zh.png: Jetson onboard cam1 VO (raw + leg-1 aligned) vs GPS and the offline B / H results."""
import os, io, time, pickle
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
plt.rcParams.update({"font.family": ["Microsoft JhengHei", "DejaVu Sans"], "axes.unicode_minus": False, "font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb")); gps, alt, res = T["gps"], T["alt"], T["res"]
S = {s["variant"]: s for s in T["summ"]}; sh = np.array([m["shot"] for m in T["meta"]])
J = pickle.load(open(os.path.join(HERE, "onboard.pkl"), "rb")); js = J["summ"]
runs = [(f"Jetson 即時 VO，原始輸出（RMSE {js['rmse_raw_m']} m）", J["raw"], J["err_raw"], "#8c564b", "--", 1.8),
        (f"Jetson 即時 VO，第 1 段對齊（RMSE {js['rmse_m']} m）", J["vo"], J["err"], "#e377c2", "-", 1.6),
        (f"離線 B +機身姿態（RMSE {S['B_cam1']['rmse_m']} m）", res["B_cam1"]["vo"], res["B_cam1"]["err"], "#ff7f0e", "-", 1.0),
        (f"離線 H 影像航向（RMSE {S['H_cam1']['rmse_m']} m）", res["H_cam1"]["vo"], res["H_cam1"]["err"], "#d62728", "-", 1.6)]
fig, axs = plt.subplots(1, 2, figsize=(14, 6.0), gridspec_kw=dict(width_ratios=[1, 1.15]))
ax = axs[0]; ax.plot(*gps.T, "-", color="k", lw=3.5, alpha=0.5, label="GPS 真值")
for nm, v, e, c, ls, lw in runs:
    ax.plot(*v.T, ls, color=c, lw=lw, label=nm); ax.plot(*v[-1], "s", color=c, ms=6)
ax.plot(0, 0, "o", ms=11, mfc="limegreen", mec="k", label="起飛點")
ax.set_aspect("equal"); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)"); ax.legend(fontsize=8.3, loc="upper center", bbox_to_anchor=(0.5, -0.12))
ax.set_title("cam1：Jetson 機上即時 VO vs 離線分析", fontweight="bold")
ax = axs[1]
for nm, v, e, c, ls, lw in runs:
    ax.plot(sh, e, ls, color=c, lw=lw, label=nm.split("（")[0])
a2 = ax.twinx(); a2.fill_between(sh, alt, color="0.6", alpha=0.12); a2.set_ylim(0, 60); a2.grid(False); a2.set_ylabel("相對高度 (m)", color="0.4")
ax.set_ylim(0, None); ax.set_xlabel("相片序號 (shot)"); ax.set_ylabel("與 GPS 位置誤差 (m)"); ax.legend(fontsize=8.3, loc="upper left")
ax.set_title(f"位置誤差（Jetson 每張處理 {js['ms_median']:.0f} ms 中位數）", fontweight="bold")
fig.suptitle("2026-12-09 第 A 趟 – Jetson 即時 VO（cam1，逐張，機身姿態＋羅盤，安裝 yaw = 0）", fontsize=13, fontweight="bold")
fig.tight_layout()
buf = io.BytesIO(); fig.savefig(buf, dpi=150, format="png", bbox_inches="tight", pad_inches=0.08)
for i in range(20):
    try:
        open(os.path.join(OUT, "fig5_onboard_zh.png"), "wb").write(buf.getvalue()); break
    except OSError:
        time.sleep(0.5)
print("ok")
