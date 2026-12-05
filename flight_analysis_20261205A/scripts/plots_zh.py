"""Figures (Traditional Chinese labels) for the 20261205A report -> ../figN_*_zh.png"""
import os, pickle
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
gps, alt, M, res = T["gps"], T["alt"], T["meta"], T["res"]
S = {s["variant"]: s for s in T["summ"]}
shot = np.array([m["shot"] for m in M])
COL = {"A": "#1f77b4", "B": "#ff7f0e", "C": "#2ca02c"}
LAB = {"A": "A 純影像", "B": "B +機身姿態", "C": "C +機身+雲台"}
import io, time


def save(fig, name):
    """savefig via memory + retry: something on this PC briefly locks freshly written PNGs."""
    buf = io.BytesIO(); fig.savefig(buf, dpi=150, format="png", bbox_inches="tight", pad_inches=0.08); plt.close(fig)
    for i in range(20):
        try:
            open(os.path.join(OUT, name), "wb").write(buf.getvalue()); return
        except OSError:
            time.sleep(0.5)
    raise OSError(name)


plt.rcParams.update({"font.family": ["Microsoft JhengHei", "DejaVu Sans"], "axes.unicode_minus": False, "font.size": 10, "axes.grid": True, "grid.alpha": 0.3})

# 1. tracks
fig, axs = plt.subplots(1, 2, figsize=(13, 6.2))
for ax, cam, models in ((axs[0], "cam0", "AB"), (axs[1], "cam1", "ABC")):
    ax.plot(*gps.T, "-", color="k", lw=3.5, alpha=0.55, label="GPS 真值 (Pixhawk)")
    for mdl in models:
        v = res[f"{mdl}_{cam}"]["vo"]; s = S[f"{mdl}_{cam}"]
        ax.plot(*v.T, "-", color=COL[mdl], lw=1.6, label=f"{LAB[mdl]}  (RMSE {s['rmse_m']} m，終點 {s['end_m']} m)")
        ax.plot(*v[-1], "s", color=COL[mdl], ms=7)
    ax.plot(0, 0, "o", ms=11, mfc="limegreen", mec="k", label="起飛點")
    ax.set_aspect("equal"); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)")
    ax.set_title({"cam0": "cam0 – 166° 魚眼（f 610 px），固定安裝（無雲台）", "cam1": "cam1 – 77°（f 1211 px），裝在雲台上"}[cam], fontweight="bold")
    ax.legend(fontsize=8.3, loc="lower left")
fig.suptitle("2026-12-05 第 A 趟 – VO 航跡 vs GPS（50 m，只用第一段直線航段對齊方向）", fontsize=13, fontweight="bold")
fig.tight_layout(); save(fig, "fig1_tracks_zh.png")

# 2. position error vs shot
fig, ax = plt.subplots(figsize=(13, 4.3))
for name, r in res.items():
    mdl, cam = name.split("_")
    ax.plot(shot, r["err"], "-" if cam == "cam1" else "--", color=COL[mdl], lw=1.5, label=f"{mdl} {cam}")
ax.set_xlabel("相片序號 (shot)"); ax.set_ylabel("與 GPS 位置誤差 (m)")
a2 = ax.twinx(); a2.fill_between(shot, alt, color="0.6", alpha=0.15, step="mid"); a2.set_ylabel("相對高度 (m)", color="0.4")
a2.set_ylim(0, 60); a2.grid(False)
ax.legend(ncol=5, fontsize=9, loc="upper left"); ax.set_title("位置誤差隨飛行變化（虛線 = cam0，實線 = cam1；灰色 = 高度）")
fig.tight_layout(); save(fig, "fig2_error_zh.png")

# 3. per-step error (frame-to-frame noise) + attitude
fig, axs = plt.subplots(3, 1, figsize=(13, 8.6), sharex=True)
ax = axs[0]
for name in ("A_cam0", "B_cam0"):
    ax.plot(shot, res[name]["step_err"], color=COL[name[0]], lw=1.2, label=f"{name}  (巡航 RMS {S[name]['step_err_rms_m']} m)")
ax.set_ylabel("每步誤差 (m)"); ax.set_ylim(0, 6); ax.legend(fontsize=9, loc="upper right")
ax.set_title("每秒位移誤差（與 GPS 每步比較）– cam0（固定安裝）：加入機身姿態後雜訊大幅下降")
ax = axs[1]
for name in ("A_cam1", "B_cam1", "C_cam1"):
    ax.plot(shot, res[name]["step_err"], color=COL[name[0]], lw=1.2, label=f"{name}  (巡航 RMS {S[name]['step_err_rms_m']} m)")
ax.set_ylabel("每步誤差 (m)"); ax.set_ylim(0, 10); ax.legend(fontsize=9, loc="upper right")
ax.set_title("cam1（雲台）：三種方法都有約 3 m 的每步雜訊 – 鏡頭晃動沒有反映在記錄的機身/雲台角度中")
ax = axs[2]
g = lambda k: np.array([m[k] for m in M])
ax.plot(shot, g("roll"), color="tab:red", lw=1.2, label="機身 roll")
ax.plot(shot, g("pitch"), color="tab:purple", lw=1.2, label="機身 pitch")
ax.plot(shot, g("gr"), ":", color="tab:red", lw=1.2, label="雲台 roll")
ax.plot(shot, g("gp"), ":", color="tab:purple", lw=1.2, label="雲台 pitch")
ax.plot(shot, g("roll") + g("gr"), color="k", lw=0.9, alpha=0.7, label="機身+雲台 roll")
ax.plot(shot, g("pitch") + g("gp"), color="0.5", lw=0.9, alpha=0.7, label="機身+雲台 pitch")
ax.set_ylabel("角度 (°)"); ax.set_xlabel("相片序號 (shot)"); ax.legend(ncol=6, fontsize=8.5, loc="lower left"); ax.set_ylim(-26, 24)
ax.set_title("記錄的姿態：雲台 roll 幾乎正好等於 −機身 roll（看起來是補償指令值，而非實測指向）")
fig.tight_layout(); save(fig, "fig3_step_attitude_zh.png")

# 4. heading: compass vs image-integrated (approach A)
fig, ax = plt.subplots(figsize=(13, 3.6))
ax.plot(shot, g("yaw"), "k-", lw=2, alpha=0.6, label="羅盤航向（B / C 使用）")
for name in ("A_cam0", "A_cam1"):
    ax.plot(shot, res[name]["head"], "--" if "cam0" in name else "-", color=COL["A"], lw=1.3,
            label=f"{name} 累積航向（終點漂移 {S[name]['head_drift_end_deg']}°）")
ax.set_xlabel("相片序號 (shot)"); ax.set_ylabel("航向 (°)"); ax.legend(fontsize=9)
ax.set_title("航向：A 由影像旋轉累加而漂移；B / C 每張照片直接讀羅盤")
fig.tight_layout(); save(fig, "fig4_heading_zh.png")
print("ok")
