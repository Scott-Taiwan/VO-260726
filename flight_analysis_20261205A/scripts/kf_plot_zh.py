"""Figure: keyframe VO (cam1) vs approach A / C -> ../fig6_kf_cam1_zh.png"""
import os, io, time, pickle
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
plt.rcParams.update({"font.family": ["Microsoft JhengHei", "DejaVu Sans"], "axes.unicode_minus": False,
                     "font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb")); gps, alt = T["gps"], T["alt"]
S = {s["variant"]: s for s in T["summ"]}; sh = np.array([m["shot"] for m in T["meta"]])
K1 = pickle.load(open(os.path.join(HERE, "kf_cam1.pkl"), "rb")); K2 = pickle.load(open(os.path.join(HERE, "kf_cam1_f1137.pkl"), "rb"))
loop = np.array([bool(r["oldest_ref_age"]) and r["oldest_ref_age"] > 30 for r in K2["frames"]])
runs = [("A 純影像（逐張）", T["res"]["A_cam1"]["vo"], T["res"]["A_cam1"]["err"], S["A_cam1"]["rmse_m"], "#1f77b4", "-"),
        ("C +機身+雲台（逐張）", T["res"]["C_cam1"]["vo"], T["res"]["C_cam1"]["err"], S["C_cam1"]["rmse_m"], "#2ca02c", "-"),
        ("關鍵幀 f 1211 px", K1["vo"], K1["err"], K1["summ"]["rmse_m"], "#9467bd", "--"),
        ("關鍵幀 f 1137 px（第 1 段校正）", K2["vo"], K2["err"], K2["summ"]["rmse_m"], "#d62728", "-")]
fig, axs = plt.subplots(1, 2, figsize=(14, 5.8), gridspec_kw=dict(width_ratios=[1, 1.15]))
ax = axs[0]; ax.plot(*gps.T, "-", color="k", lw=3.5, alpha=0.5, label="GPS 真值")
for nm, v, e, r, c, ls in runs:
    ax.plot(*v.T, ls, color=c, lw=1.4 if "關鍵幀" in nm else 1.0, alpha=1 if "關鍵幀" in nm else 0.6, label=f"{nm}（RMSE {r} m）")
ax.plot(*K2["vo"][loop].T, "o", ms=3, color="#d62728", alpha=0.5, label="迴圈閉合（參考舊關鍵幀）")
ax.plot(0, 0, "o", ms=11, mfc="limegreen", mec="k", label="起飛點")
ax.set_aspect("equal"); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)"); ax.legend(fontsize=8, loc="lower left")
ax.set_title("cam1：關鍵幀 VO 與逐張配對比較", fontweight="bold")
ax = axs[1]
for nm, v, e, r, c, ls in runs:
    ax.plot(sh, e, ls, color=c, lw=1.4 if "關鍵幀" in nm else 1.0, alpha=1 if "關鍵幀" in nm else 0.6, label=nm)
ax.fill_between(sh, 0, 12, where=loop, color="#d62728", alpha=0.07, step="mid", label="迴圈閉合區間")
a2 = ax.twinx(); a2.fill_between(sh, alt, color="0.6", alpha=0.12); a2.set_ylim(0, 60); a2.grid(False); a2.set_ylabel("相對高度 (m)", color="0.4")
ax.set_ylim(0, 12); ax.set_xlabel("相片序號 (shot)"); ax.set_ylabel("與 GPS 位置誤差 (m)"); ax.legend(fontsize=8, loc="upper left", ncol=2)
ax.set_title("位置誤差隨飛行變化", fontweight="bold")
fig.tight_layout()
buf = io.BytesIO(); fig.savefig(buf, dpi=150, format="png", bbox_inches="tight", pad_inches=0.08)
for i in range(20):
    try:
        open(os.path.join(OUT, "fig6_kf_cam1_zh.png"), "wb").write(buf.getvalue()); break
    except OSError:
        time.sleep(0.5)
print("ok")
