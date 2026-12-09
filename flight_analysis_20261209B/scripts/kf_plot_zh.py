"""Keyframe-VO figures (cam1, recent keyframes only) for the 20261209B keyframe report:
../fig5_kf_tracks_zh.png (tracks + error) and ../fig6_kf_detail_zh.png (per-step error, keyframe age, heading)."""
import os, io, time, pickle
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
plt.rcParams.update({"font.family": ["Microsoft JhengHei", "DejaVu Sans"], "axes.unicode_minus": False,
                     "font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb")); gps, alt, M = T["gps"], T["alt"], T["meta"]
S = {s["variant"]: s for s in T["summ"]}; sh = np.array([m["shot"] for m in M]); res = T["res"]
K = {t: pickle.load(open(os.path.join(HERE, f"kf_{t}.pkl"), "rb")) for t in ("cam1_att_s1", "cam1_att_s2", "cam1_nadir_s8")}
MAIN = K["cam1_att_s1"]


def save(fig, name):
    buf = io.BytesIO(); fig.savefig(buf, dpi=150, format="png", bbox_inches="tight", pad_inches=0.08); plt.close(fig)
    for i in range(20):
        try:
            open(os.path.join(OUT, name), "wb").write(buf.getvalue()); return
        except OSError:
            time.sleep(0.5)
    raise OSError(name)


runs = [("逐張 B +機身姿態", res["B_cam1"]["vo"], res["B_cam1"]["err"], S["B_cam1"]["rmse_m"], "#ff7f0e", "-", 1.0),
        ("逐張 A 純影像", res["A_cam1"]["vo"], res["A_cam1"]["err"], S["A_cam1"]["rmse_m"], "#1f77b4", "-", 1.0),
        ("關鍵幀，朝天底先驗 σ 8°（12/05 設定）", K["cam1_nadir_s8"]["vo"], K["cam1_nadir_s8"]["err"], K["cam1_nadir_s8"]["summ"]["rmse_m"], "#9467bd", "--", 1.3),
        ("關鍵幀，Pixhawk 姿態先驗 σ 2°", K["cam1_att_s2"]["vo"], K["cam1_att_s2"]["err"], K["cam1_att_s2"]["summ"]["rmse_m"], "#8c564b", "--", 1.3),
        ("關鍵幀，Pixhawk 姿態先驗 σ 1°（主要設定）", MAIN["vo"], MAIN["err"], MAIN["summ"]["rmse_m"], "#d62728", "-", 2.2)]

# fig 5: tracks + error
fig, axs = plt.subplots(1, 2, figsize=(14, 6.0), gridspec_kw=dict(width_ratios=[1, 1.15]))
ax = axs[0]; ax.plot(*gps.T, "-", color="k", lw=3.5, alpha=0.5, label="GPS 真值")
for nm, v, e, r, c, ls, lw in runs:
    ax.plot(*v.T, ls, color=c, lw=lw, alpha=1 if "關鍵幀" in nm else 0.55, label=f"{nm}（RMSE {r} m）")
    ax.plot(*v[-1], "s", color=c, ms=6)
ax.plot(0, 0, "o", ms=11, mfc="limegreen", mec="k", label="起飛點")
ax.set_aspect("equal"); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)")
ax.legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=1)
ax.set_title("cam1（77°，固定安裝）：關鍵幀 VO（只用最近關鍵幀）", fontweight="bold")
ax = axs[1]
for nm, v, e, r, c, ls, lw in runs:
    ax.plot(sh, e, ls, color=c, lw=lw, alpha=1 if "關鍵幀" in nm else 0.55, label=nm)
a2 = ax.twinx(); a2.fill_between(sh, alt, color="0.6", alpha=0.12); a2.set_ylim(0, 60); a2.grid(False); a2.set_ylabel("相對高度 (m)", color="0.4")
ax.set_ylim(0, None); ax.set_xlabel("相片序號 (shot)"); ax.set_ylabel("與 GPS 位置誤差 (m)"); ax.legend(fontsize=8, loc="upper left")
ax.set_title("位置誤差隨飛行變化", fontweight="bold")
fig.suptitle("2026-12-09 第 B 趟 – cam1 關鍵幀 VO vs GPS（無迴路閉合，第一段直線航段對齊方向）", fontsize=13, fontweight="bold")
fig.tight_layout(); save(fig, "fig5_kf_tracks_zh.png")

# fig 6: per-step error, referenced keyframe age, heading
fig, axs = plt.subplots(3, 1, figsize=(13, 8.6), sharex=True)
ax = axs[0]
ax.plot(sh, res["B_cam1"]["step_err"], color="#ff7f0e", lw=1.0, alpha=0.8, label=f"逐張 B（巡航 RMS {S['B_cam1']['step_err_rms_m']} m）")
ax.plot(sh, MAIN["step_err"], color="#d62728", lw=1.3, label=f"關鍵幀 σ 1°（巡航 RMS {MAIN['summ']['step_err_rms_m']} m）")
ax.set_ylim(0, 3); ax.set_ylabel("每步誤差 (m)"); ax.legend(fontsize=9, loc="upper right")
ax.set_title("每秒位移誤差（與 GPS 每步比較）")
ax = axs[1]
fr = MAIN["frames"]; age = np.array([r["oldest_ref_age"] or 0 for r in fr]); nref = np.array([len(r["refs"]) for r in fr])
okm = np.array([r["ok"] for r in fr])
ax.bar(sh, age, width=1.0, color=np.where(okm, "#d62728", "0.6"), alpha=0.75)
from matplotlib.patches import Patch
hb, lb = ax.get_legend_handles_labels()
ax.plot(sh, nref * 10, "k.", ms=3, label="使用的參考數 ×10")
ax.axhline(30, color="k", ls=":", lw=1); ax.text(sh[0], 31, " 上限 30 張（更舊的關鍵幀不使用 → 無迴路閉合）", fontsize=8.5, va="bottom")
ax.set_ylim(0, 40); ax.set_ylabel("張數")
hb, lb = ax.get_legend_handles_labels()
ax.legend([Patch(color="#d62728", alpha=0.75)] + hb, ["最舊參考關鍵幀距今（張）"] + lb, fontsize=9, loc="upper right")
ax.set_title("每張照片參考的關鍵幀：只用剛經過的關鍵幀（灰色 = 地面／未定位）")
ax = axs[2]
comp = np.array([m["yaw"] for m in M]); L1 = slice(T["k_c0"], T["k_al"] + 1)
anchor = lambda hd: hd - np.mean(hd[L1]) + np.mean(comp[L1])      # image headings: same mean as the compass on leg 1
ax.plot(sh, comp, "k-", lw=2, alpha=0.6, label="羅盤航向")
ax.plot(sh, anchor(res["A_cam1"]["head"]), "-", color="#1f77b4", lw=1.0, alpha=0.7, label="逐張 A 影像累加航向")
ax.plot(sh, anchor(MAIN["head"]), "-", color="#d62728", lw=1.4, label="關鍵幀 VO 航向")
ax.axvspan(sh[T["k_c0"]], sh[T["k_al"]], color="0.5", alpha=0.08)
ax.set_ylabel("航向 (°)"); ax.set_xlabel("相片序號 (shot)"); ax.legend(fontsize=9, loc="lower left")
ax.set_title("航向：關鍵幀 VO 自己解出的航向（不用羅盤）vs 羅盤 vs 逐張影像累加（影像航向以第 1 段〔灰底〕平均值對齊羅盤）")
fig.tight_layout(); save(fig, "fig6_kf_detail_zh.png")
print("ok")
