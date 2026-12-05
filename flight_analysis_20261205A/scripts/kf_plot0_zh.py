"""Figure: keyframe VO on cam0 (166 deg fisheye) vs approach B -> ../fig7_kf_cam0_zh.png"""
import os, io, time, pickle
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
plt.rcParams.update({"font.family": ["Microsoft JhengHei", "DejaVu Sans"], "axes.unicode_minus": False,
                     "font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb")); gps, alt = T["gps"], T["alt"]
S = {s["variant"]: s for s in T["summ"]}; sh = np.array([m["shot"] for m in T["meta"]]); k0 = T["k_c0"]
K = {t: pickle.load(open(os.path.join(HERE, f"kf_{t}.pkl"), "rb")) for t in ("cam0_f610_att_s1", "cam0_f610_pp", "cam0_f610_pp_noloop")}
runs = [("B +機身姿態（逐張）", T["res"]["B_cam0"]["vo"], T["res"]["B_cam0"]["err"], S["B_cam0"]["rmse_m"], "#ff7f0e", "-", 1.0),
        ("關鍵幀，主點未修正", K["cam0_f610_att_s1"]["vo"], K["cam0_f610_att_s1"]["err"], K["cam0_f610_att_s1"]["summ"]["rmse_m"], "#9467bd", "--", 1.2),
        ("關鍵幀，主點修正", K["cam0_f610_pp"]["vo"], K["cam0_f610_pp"]["err"], K["cam0_f610_pp"]["summ"]["rmse_m"], "#e377c2", "-", 1.2),
        ("關鍵幀，主點修正，無迴路閉合", K["cam0_f610_pp_noloop"]["vo"], K["cam0_f610_pp_noloop"]["err"],
         K["cam0_f610_pp_noloop"]["summ"]["rmse_m"], "#d62728", "-", 1.8)]
fig, axs = plt.subplots(1, 2, figsize=(14, 5.8), gridspec_kw=dict(width_ratios=[1, 1.15]))
ax = axs[0]; ax.plot(*gps.T, "-", color="k", lw=3.5, alpha=0.5, label="GPS 真值")
for nm, v, e, r, c, ls, lw in runs:
    ax.plot(*v.T, ls, color=c, lw=lw, label=f"{nm}（RMSE {r} m）")
    ax.plot(*v[k0], "s", ms=6, color=c, mec="k")
ax.plot(*gps[k0], "s", ms=7, color="k", label="巡航開始（shot 75）")
ax.plot(0, 0, "o", ms=11, mfc="limegreen", mec="k", label="起飛點")
ax.set_aspect("equal"); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)"); ax.legend(fontsize=8, loc="lower left")
ax.set_title("cam0 魚眼（f 610 px）：關鍵幀 VO 與方法 B", fontweight="bold")
ax = axs[1]
for nm, v, e, r, c, ls, lw in runs:
    ax.plot(sh, e, ls, color=c, lw=lw, label=nm)
ax.axvspan(sh[0], sh[k0], color="0.5", alpha=0.08, label="垂直爬升")
a2 = ax.twinx(); a2.fill_between(sh, alt, color="0.6", alpha=0.12); a2.set_ylim(0, 60); a2.grid(False); a2.set_ylabel("相對高度 (m)", color="0.4")
ax.set_ylim(0, 12); ax.set_xlabel("相片序號 (shot)"); ax.set_ylabel("與 GPS 位置誤差 (m)"); ax.legend(fontsize=8, loc="upper right", ncol=2)
ax.set_title("位置誤差：未修正主點時誤差在爬升中產生", fontweight="bold")
fig.tight_layout()
buf = io.BytesIO(); fig.savefig(buf, dpi=150, format="png", bbox_inches="tight", pad_inches=0.08)
for i in range(20):
    try:
        open(os.path.join(OUT, "fig7_kf_cam0_zh.png"), "wb").write(buf.getvalue()); break
    except OSError:
        time.sleep(0.5)
print("ok")
