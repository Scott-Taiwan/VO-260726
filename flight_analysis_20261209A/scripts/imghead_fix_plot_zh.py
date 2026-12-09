"""fig8_vo_imghead_zh.png: Jetson onboard VO (cam1) per-step displacement (its own distances, body roll/pitch
tilt compensation, altitude scale) re-oriented with the IMAGE heading instead of the compass, plus the known
-7 deg mount yaw. No GPS: image heading = image-integrated rotation (from the H chain), anchored once to the
compass MEAN over leg 1 (averaging the 1 Hz compass noise); each Jetson step is rotated by (image - compass + mount)."""
import os, io, time, pickle, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import vo_methods as V
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
plt.rcParams.update({"font.family": ["Microsoft JhengHei", "DejaVu Sans"], "axes.unicode_minus": False, "font.size": 11, "axes.grid": True, "grid.alpha": 0.3})
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb")); gps, res, LEGS = T["gps"], T["res"], T["LEGS"]
S = {s["variant"]: s for s in T["summ"]}
J = pickle.load(open(os.path.join(HERE, "onboard.pkl"), "rb"))
MOUNT = -7.0
yaw = np.array([m["yaw"] for m in T["meta"]]); hH = res["H_cam1"]["head"]
i1, j1 = LEGS[0]
img = hH + np.mean(yaw[i1:j1 + 1] - hH[i1:j1 + 1])         # image heading, anchored to leg-1 compass mean
st = np.diff(J["raw"], axis=0)


def reorient(d):
    out = [np.zeros(2)]
    for k in range(len(st)):
        out.append(out[-1] + V.rot2(math.radians(-d[k])) @ st[k])
    return np.array(out)


fix = J["raw"] @ V.rot2(math.radians(-MOUNT)).T
ih = reorient((img - yaw)[:-1] + MOUNT)
H = res["H_cam1"]["vo"]


def stats(v):
    e = np.linalg.norm(v - gps, axis=1); d = []
    for i, j in LEGS:
        gg, dd = gps[j] - gps[i], v[j] - v[i]; d.append(math.degrees(math.atan2(gg[0] * dd[1] - gg[1] * dd[0], gg @ dd)))
    return dict(rmse=float(np.sqrt(np.mean(e ** 2))), mx=float(e.max()), end=float(e[-1]), legs=d, e=e,
                path=float(np.linalg.norm(np.diff(v, axis=0), axis=1).sum()))


S2 = {k: stats(v) for k, v in (("raw", J["raw"]), ("fix", fix), ("ih", ih), ("H", H))}
for k, s in S2.items():
    print(k, f"rmse {s['rmse']:.2f} max {s['mx']:.2f} end {s['end']:.2f} path {s['path']:.1f} legs", [round(x, 1) for x in s["legs"]])

C = dict(raw="#1f77b4", fix="#1f77b4", ih="#2ca02c", H="#d62728")
fig = plt.figure(figsize=(16, 8.4))
gs_ = fig.add_gridspec(2, 2, width_ratios=[1.05, 1], height_ratios=[1.25, 1])
ax = fig.add_subplot(gs_[:, 0])
ax.plot(*gps.T, "-", color="k", lw=4, alpha=0.5, label=f"實際 GPS（航程 {S['H_cam1']['gps_path_m']} m）", zorder=1)
ax.plot(*J["raw"].T, ":", color=C["raw"], lw=1.5, alpha=0.6, zorder=2,
        label=f"① VO 計算原始（羅盤航向，安裝 0°）  RMSE {S2['raw']['rmse']:.2f} m，終點 {S2['raw']['end']:.1f} m")
ax.plot(*fix.T, "--", color=C["fix"], lw=1.8, zorder=3,
        label=f"② ① + 安裝 −7°  RMSE {S2['fix']['rmse']:.2f} m，終點 {S2['fix']['end']:.1f} m")
ax.plot(*ih.T, "-", color=C["ih"], lw=2.4, zorder=4,
        label=f"③ VO 距離 + 影像航向 + 安裝 −7°  RMSE {S2['ih']['rmse']:.2f} m，終點 {S2['ih']['end']:.1f} m")
ax.plot(*H.T, "-", color=C["H"], lw=1.8, alpha=0.85, zorder=3,
        label=f"H（離線，第1段 GPS 對齊）  RMSE {S2['H']['rmse']:.2f} m，終點 {S2['H']['end']:.1f} m")
for k, v in (("raw", J["raw"]), ("fix", fix), ("ih", ih), ("H", H)):
    ax.plot(*v[-1], "s", color=C[k], ms=8, mec="k", zorder=5)
ax.plot(*gps[-1], "D", color="k", ms=8, zorder=5)
ax.plot(0, 0, "o", ms=13, mfc="limegreen", mec="k", zorder=6, label="起飛點")
ax.set_aspect("equal"); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)")
ax.legend(fontsize=9.2, loc="upper center", bbox_to_anchor=(0.5, -0.08))
ax.set_title("Jetson VO 的位移 + 影像航向（不使用 GPS）", fontsize=13, fontweight="bold")

sh = np.array([m["shot"] for m in T["meta"]])
ax = fig.add_subplot(gs_[0, 1])
ax.plot(sh, S2["raw"]["e"], ":", color=C["raw"], lw=1.5, alpha=0.7, label="① 原始")
ax.plot(sh, S2["fix"]["e"], "--", color=C["fix"], lw=1.8, label="② + 安裝 −7°")
ax.plot(sh, S2["ih"]["e"], "-", color=C["ih"], lw=2.2, label="③ + 影像航向")
ax.plot(sh, S2["H"]["e"], "-", color=C["H"], lw=1.6, alpha=0.85, label="H")
for n, (i, j) in enumerate(LEGS):
    ax.axvspan(sh[i], sh[j], color="0.5", alpha=0.06 if n % 2 else 0.0)
    ax.text((sh[i] + sh[j]) / 2, 13.6, f"第{n + 1}段\n{S2['ih']['legs'][n]:+.1f}°", ha="center", fontsize=8.5, color=C["ih"])
ax.set_ylim(0, 15); ax.set_ylabel("與 GPS 位置誤差 (m)"); ax.legend(fontsize=9, loc="upper center", bbox_to_anchor=(0.5, 0.87), ncol=4)
ax.set_title("位置誤差（綠字 = ③ 各段方向誤差）", fontsize=12, fontweight="bold")

ax = fig.add_subplot(gs_[1, 1], sharex=ax)
ax.plot(sh, yaw, "-", color="0.45", lw=1.2, label="羅盤 yaw（Pixhawk）")
ax.plot(sh, img, "-", color=C["ih"], lw=2.0, label="影像航向（第1段對齊羅盤平均）")
ax.axvspan(sh[i1], sh[j1], color=C["ih"], alpha=0.08)
ax.text((sh[i1] + sh[j1]) / 2, 253, "對齊區間（第1段）", ha="center", fontsize=8.5, color=C["ih"])
a2 = ax.twinx(); a2.plot(sh, img - yaw, "-", color="#9467bd", lw=1.2, alpha=0.8); a2.grid(False)
a2.set_ylabel("影像 − 羅盤 (°)", color="#9467bd"); a2.set_ylim(-12, 12); a2.axhline(0, color="#9467bd", lw=0.6, ls=":")
ax.set_xlabel("相片序號 (shot)"); ax.set_ylabel("航向 (°)"); ax.legend(fontsize=9, loc="lower right")
ax.set_title("航向：第1段後羅盤比影像少約 6–7°（紫線）", fontsize=12, fontweight="bold")
fig.suptitle("2026-12-09 第 A 趟 cam1 – VO 位移不變，只把航向換成影像旋轉", fontsize=14, fontweight="bold")
fig.tight_layout()
buf = io.BytesIO(); fig.savefig(buf, dpi=150, format="png", bbox_inches="tight", pad_inches=0.08)
for i in range(20):
    try:
        open(os.path.join(OUT, "fig8_vo_imghead_zh.png"), "wb").write(buf.getvalue()); break
    except OSError:
        time.sleep(0.5)
print("ok")
