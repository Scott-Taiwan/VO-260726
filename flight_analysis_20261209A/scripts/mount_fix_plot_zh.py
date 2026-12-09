"""fig7_mount_fix_zh.png: what the Jetson onboard VO (cam1) would have produced with a KNOWN mount yaw of -7 deg
instead of 0. A constant mount yaw with a constant drone heading (~241 deg, roll/pitch 2-3 deg) is a constant
rotation of every step, i.e. a rotation of the whole re-zeroed track -> no GPS is used for this correction."""
import os, io, time, pickle, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import vo_methods as V
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
plt.rcParams.update({"font.family": ["Microsoft JhengHei", "DejaVu Sans"], "axes.unicode_minus": False, "font.size": 11, "axes.grid": True, "grid.alpha": 0.3})
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb")); gps, res, LEGS = T["gps"], T["res"], T["LEGS"]
S = {s["variant"]: s for s in T["summ"]}; cr = T["alt"] > 45
J = pickle.load(open(os.path.join(HERE, "onboard.pkl"), "rb"))
MOUNT = -7.0
fix = J["raw"] @ V.rot2(math.radians(-MOUNT)).T          # camera turned -7 deg -> rotate the track back by +7 deg
H = res["H_cam1"]["vo"]


def stats(v):
    e = np.linalg.norm(v - gps, axis=1); d = []
    for i, j in LEGS:
        gg, dd = gps[j] - gps[i], v[j] - v[i]; d.append(math.degrees(math.atan2(gg[0] * dd[1] - gg[1] * dd[0], gg @ dd)))
    return dict(rmse=float(np.sqrt(np.mean(e ** 2))), mx=float(e.max()), end=float(e[-1]), legs=d, e=e)


st = {k: stats(v) for k, v in (("raw", J["raw"]), ("fix", fix), ("H", H))}
for k, s in st.items():
    print(k, f"rmse {s['rmse']:.2f} max {s['mx']:.2f} end {s['end']:.2f} legs", [round(x, 1) for x in s["legs"]])

fig, axs = plt.subplots(1, 2, figsize=(15, 7.2), gridspec_kw=dict(width_ratios=[1.05, 1]))
ax = axs[0]
ax.plot(*gps.T, "-", color="k", lw=4, alpha=0.5, label=f"實際 GPS（航程 {S['H_cam1']['gps_path_m']} m）", zorder=1)
ax.plot(*J["raw"].T, ":", color="#1f77b4", lw=1.6, alpha=0.7, zorder=2,
        label=f"VO 計算，原始（安裝 yaw 0°）  RMSE {st['raw']['rmse']:.2f} m，終點 {st['raw']['end']:.1f} m")
ax.plot(*fix.T, "-", color="#1f77b4", lw=2.2, zorder=3,
        label=f"VO 計算，安裝 yaw −7° 校正後  RMSE {st['fix']['rmse']:.2f} m，終點 {st['fix']['end']:.1f} m")
ax.plot(*H.T, "-", color="#d62728", lw=2.2, zorder=4,
        label=f"H（影像航向）  RMSE {st['H']['rmse']:.2f} m，終點 {st['H']['end']:.1f} m")
for v, c in ((J["raw"], "#1f77b4"), (fix, "#1f77b4"), (H, "#d62728")):
    ax.plot(*v[-1], "s", color=c, ms=8, mec="k", zorder=5)
ax.plot(*gps[-1], "D", color="k", ms=8, zorder=5)
ax.plot(0, 0, "o", ms=13, mfc="limegreen", mec="k", zorder=6, label="起飛點")
ax.set_aspect("equal"); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)")
ax.legend(fontsize=9.5, loc="upper center", bbox_to_anchor=(0.5, -0.09))
ax.set_title("Jetson VO 套用已知安裝偏差 −7°（不使用 GPS）", fontsize=13, fontweight="bold")
ax = axs[1]
sh = np.array([m["shot"] for m in T["meta"]])
ax.plot(sh, st["raw"]["e"], ":", color="#1f77b4", lw=1.6, alpha=0.8, label="VO 計算，原始")
ax.plot(sh, st["fix"]["e"], "-", color="#1f77b4", lw=2.0, label="VO 計算，−7° 校正後")
ax.plot(sh, st["H"]["e"], "-", color="#d62728", lw=2.0, label="H（影像航向）")
for n, (i, j) in enumerate(LEGS):
    ax.axvspan(sh[i], sh[j], color="0.5", alpha=0.06 if n % 2 else 0.0)
    ax.text((sh[i] + sh[j]) / 2, 0.2, f"第{n + 1}段\n{st['fix']['legs'][n]:+.1f}°", ha="center", fontsize=8.5, color="#1f77b4")
a2 = ax.twinx(); a2.fill_between(sh, T["alt"], color="0.6", alpha=0.1); a2.set_ylim(0, 60); a2.grid(False); a2.set_ylabel("相對高度 (m)", color="0.4")
ax.set_ylim(0, None); ax.set_xlabel("相片序號 (shot)"); ax.set_ylabel("與 GPS 位置誤差 (m)"); ax.legend(fontsize=9.5, loc="upper left")
ax.set_title("位置誤差（下方數字 = 校正後各段方向誤差）", fontsize=13, fontweight="bold")
fig.suptitle("2026-12-09 第 A 趟 – 已知安裝偏差校正：剩下的誤差來自羅盤", fontsize=14, fontweight="bold")
fig.tight_layout()
buf = io.BytesIO(); fig.savefig(buf, dpi=150, format="png", bbox_inches="tight", pad_inches=0.08)
for i in range(20):
    try:
        open(os.path.join(OUT, "fig7_mount_fix_zh.png"), "wb").write(buf.getvalue()); break
    except OSError:
        time.sleep(0.5)
print("ok")
