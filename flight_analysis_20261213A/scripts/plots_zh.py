"""Figures (Traditional Chinese labels) for the 20261213A report -> ../figN_*_zh.png  (A / B / B2 / H, no gimbal)"""
import os, pickle, io, time
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
gps, alt, M, res = T["gps"], T["alt"], T["meta"], T["res"]
S = {s["variant"]: s for s in T["summ"]}
shot = np.array([m["shot"] for m in M]); k0, kcl = T["k_c0"], T["k_cl"]
COL = {"A": "#1f77b4", "B": "#ff7f0e", "B2": "#2ca02c", "H": "#d62728"}
LAB = {"A": "A 純影像", "B": "B +機身姿態", "B2": "B2 +機身姿態+爬升校正", "H": "H 同 B2 但用影像航向（不用羅盤）"}
MODELS = ("A", "B", "B2", "H")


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
fig, axs = plt.subplots(1, 2, figsize=(13, 5.4))
for ax, cam in zip(axs, ("cam0", "cam1")):
    ax.plot(*gps.T, "-", color="k", lw=3.5, alpha=0.55, label="GPS 真值 (Pixhawk)")
    for mdl in MODELS:
        v = res[f"{mdl}_{cam}"]["vo"]; s = S[f"{mdl}_{cam}"]
        ax.plot(*v.T, "-", color=COL[mdl], lw=1.6, label=f"{LAB[mdl]}  (RMSE {s['rmse_m']} m，終點 {s['end_m']} m)")
        ax.plot(*v[-1], "s", color=COL[mdl], ms=7)
    ax.plot(0, 0, "o", ms=11, mfc="limegreen", mec="k", label="起飛點")
    ax.set_aspect("equal"); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)")
    ax.set_title({"cam0": "cam0 – 166° 魚眼（魚眼校正 f 603 px），固定安裝", "cam1": "cam1 – 77°（ChArUco 校正 f 1179 px），固定安裝"}[cam], fontweight="bold")
    ax.legend(fontsize=8.3, loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=1)
fig.suptitle("2026-12-13 第 A 趟 – VO 航跡 vs GPS（50 m，只用第一段直線航段對齊方向；紀錄在第 5 段末端中斷）", fontsize=13, fontweight="bold", y=1.03)
fig.tight_layout(); save(fig, "fig1_tracks_zh.png")

# 2. position error vs shot
fig, ax = plt.subplots(figsize=(13, 4.3))
for name, r in res.items():
    mdl, cam = name.split("_")
    ax.plot(shot, r["err"], "--" if cam == "cam0" else "-", color=COL[mdl], lw=1.5, label=f"{mdl} {cam}  (RMSE {S[name]['rmse_m']} m)")
ax.axvspan(shot[kcl], shot[k0], color="tab:green", alpha=0.07)
ax.text(shot[kcl], ax.get_ylim()[1] * 0.97, " 爬升段\n（B2 校正用）", va="top", fontsize=8.5, color="tab:green")
ax.set_xlabel("相片序號 (shot)"); ax.set_ylabel("與 GPS 位置誤差 (m)")
a2 = ax.twinx(); a2.fill_between(shot, alt, color="0.6", alpha=0.15, step="mid"); a2.set_ylabel("相對高度 (m)", color="0.4")
a2.set_ylim(0, 60); a2.grid(False)
ax.legend(ncol=4, fontsize=8.3, loc="upper left", bbox_to_anchor=(0.1, 1.0)); ax.set_title("位置誤差隨飛行變化（虛線 = cam0，實線 = cam1；灰色 = 高度）")
fig.tight_layout(); save(fig, "fig2_error_zh.png")

# 3. per-step error (frame-to-frame noise) + attitude
fig, axs = plt.subplots(3, 1, figsize=(13, 8.6), sharex=True)
for ax, cam in zip(axs[:2], ("cam0", "cam1")):
    for mdl in MODELS:
        name = f"{mdl}_{cam}"
        ax.plot(shot, res[name]["step_err"], color=COL[mdl], lw=1.2, label=f"{name}  (巡航 RMS {S[name]['step_err_rms_m']} m)")
    ax.set_ylabel("每步誤差 (m)"); ax.set_ylim(0, 3); ax.legend(fontsize=9, loc="upper right")
    ax.set_title(f"每秒位移誤差（與 GPS 每步比較）– {cam}（{'166° 魚眼' if cam == 'cam0' else '77°'}，固定安裝）")
ax = axs[2]
g = lambda k: np.array([m[k] for m in M])
ax.plot(shot, g("roll"), color="tab:red", lw=1.2, label="機身 roll")
ax.plot(shot, g("pitch"), color="tab:purple", lw=1.2, label="機身 pitch")
ax.set_ylabel("角度 (°)"); ax.set_xlabel("相片序號 (shot)"); ax.legend(ncol=2, fontsize=9, loc="lower left"); ax.set_ylim(-14, 14)
ax.set_title("Pixhawk 機身姿態（兩顆鏡頭直接固定在機身上，方法 B / B2 用這組角度）")
fig.tight_layout(); save(fig, "fig3_step_attitude_zh.png")

# 4. heading: compass vs image-integrated (approach A)
fig, ax = plt.subplots(figsize=(13, 3.6))
comp = g("yaw"); L1 = slice(T["k_c0"], T["k_al"] + 1)
ax.plot(shot, comp, "k-", lw=2, alpha=0.6, label="羅盤航向（B / B2 使用）")
for name in ("A_cam0", "A_cam1"):
    hd = res[name]["head"]; hd = hd - np.mean(hd[L1]) + np.mean(comp[L1])   # same mean as the compass on leg 1
    ax.plot(shot, hd, "--" if "cam0" in name else "-", color=COL["A"], lw=1.3,
            label=f"{name} 影像累加航向（H 使用；終點與羅盤相差 {hd[-1] - comp[-1]:+.1f}°）")
ax.axvspan(shot[T["k_c0"]], shot[T["k_al"]], color="0.5", alpha=0.08)
ax.set_xlabel("相片序號 (shot)"); ax.set_ylabel("航向 (°)"); ax.legend(fontsize=9)
ax.set_title("航向：羅盤 vs 影像旋轉累加（方法 A；影像航向以第 1 段〔灰底〕平均值對齊羅盤）")
fig.tight_layout(); save(fig, "fig4_heading_zh.png")
print("ok")
