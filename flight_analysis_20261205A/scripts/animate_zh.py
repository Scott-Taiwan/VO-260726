"""Shot-by-shot replay: GPS vs the five VO variants, both camera images, error curves.
usage: python animate_zh.py [fps]   writes ../VO_anim_20261205A_zh.mp4 (Traditional Chinese labels)
"""
import os, sys, pickle
import numpy as np, cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]; plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
PH = "C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/photo_obtained/20261205A_result"
fps = float(sys.argv[1]) if len(sys.argv) > 1 else 5
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
gps, alt, M, M0, res = T["gps"], T["alt"], T["meta"], T["meta0"], T["res"]
S = {s["variant"]: s for s in T["summ"]}
KF = pickle.load(open(os.path.join(HERE, "kf_cam1_f1137.pkl"), "rb"))     # keyframe VO, cam1, f 1137 px (leg-1 calibrated)
KF0 = pickle.load(open(os.path.join(HERE, "kf_cam0_f610_pp_noloop.pkl"), "rb"))  # keyframe VO, cam0 fisheye, attitude prior + principal-point fix
res = dict(res, KF_cam1=dict(vo=KF["vo"], err=KF["err"]), KF_cam0=dict(vo=KF0["vo"], err=KF0["err"]))
S["KF_cam1"] = KF["summ"]; S["KF_cam0"] = KF0["summ"]
n = len(M); shot = np.array([m["shot"] for m in M])
STY = {"A_cam0": ("#1f77b4", "--"), "B_cam0": ("#ff7f0e", "--"),
       "A_cam1": ("#1f77b4", "-"), "B_cam1": ("#ff7f0e", "-"), "C_cam1": ("#2ca02c", "-"), "KF_cam1": ("#d62728", "-"),
       "KF_cam0": ("#d62728", "--")}
LBL = {"A": "純影像", "B": "+機身姿態", "C": "+機身+雲台", "KF": "關鍵幀"}


def photo(k):
    a = cv2.imread(f"{PH}/cam0/{M0[k]['file']}"); b = cv2.imread(f"{PH}/cam1/{M[k]['file']}")
    ims = [cv2.cvtColor(cv2.resize(x, (640, 360)), cv2.COLOR_BGR2RGB) for x in (a, b)]
    return np.hstack([ims[0], np.full((360, 12, 3), 255, np.uint8), ims[1]])


W, H, DPI = 1600, 900, 100
fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI)
gs = fig.add_gridspec(2, 2, width_ratios=[1.05, 1.15], height_ratios=[1, 1], left=0.045, right=0.955, top=0.9,
                      bottom=0.07, wspace=0.14, hspace=0.25)
ax = fig.add_subplot(gs[:, 0]); axi = fig.add_subplot(gs[0, 1]); axe = fig.add_subplot(gs[1, 1])
fig.suptitle("2026-12-05 第 A 趟（50 m）– VO 航跡 vs GPS：A 純影像 / B +機身姿態 / C +機身+雲台 / 關鍵幀（cam0、cam1）",
             fontsize=15, fontweight="bold")
ax.plot(*gps.T, "-", color="0.88", lw=5, zorder=1)
g_ln, = ax.plot([], [], "-", color="k", lw=3.5, alpha=0.55, zorder=2, label="GPS 真值 (Pixhawk)")
lines, dots = {}, {}
for name, (c, ls) in STY.items():
    mdl, cam = name.split("_")
    lines[name], = ax.plot([], [], ls, color=c, lw=2.4 if mdl == "KF" else (1.8 if cam == "cam1" else 1.4), zorder=4 if mdl == "KF" else 3,
                           label=f"{mdl} {cam} {LBL[mdl]}  (RMSE {S[name]['rmse_m']} m)")
    dots[name], = ax.plot([], [], "o", ms=7, color=c, mec="k", zorder=5)
g_cur, = ax.plot([], [], "D", ms=11, mfc="white", mec="k", mew=2, zorder=6)
ax.plot(0, 0, "o", ms=12, mfc="limegreen", mec="k", zorder=4, label="起飛點")
allp = np.vstack([gps] + [r["vo"] for r in res.values()]); pad = 5
ax.set_xlim(allp[:, 0].min() - pad, allp[:, 0].max() + pad); ax.set_ylim(allp[:, 1].min() - pad - 14, allp[:, 1].max() + pad)
ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)")
ax.legend(loc="lower left", fontsize=7.6, ncol=2)
axi.set_axis_off(); img = axi.imshow(photo(0)); ttl = axi.set_title("", fontsize=11)
axi.text(0.01, 1.0, "cam0  166° 魚眼（固定，無雲台）", transform=axi.transAxes, va="bottom", fontsize=9, color="0.3")
axi.text(0.99, 1.0, "cam1  77°（雲台）", transform=axi.transAxes, va="bottom", ha="right", fontsize=9, color="0.3")
eln = {}
for name, (c, ls) in STY.items():
    axe.plot(shot, res[name]["err"], ls, color=c, lw=0.8, alpha=0.2)
    eln[name], = axe.plot([], [], ls, color=c, lw=1.6)
ymax = max(r["err"].max() for r in res.values()) * 1.08
axe.set_xlim(shot[0], shot[-1]); axe.set_ylim(0, ymax); axe.grid(alpha=0.3)
axe.set_xlabel("相片序號 (shot)"); axe.set_ylabel("與 GPS 位置誤差 (m)")
axa = axe.twinx(); axa.fill_between(shot, alt, color="0.6", alpha=0.12); axa.set_ylim(0, 60); axa.set_ylabel("相對高度 (m)", color="0.4")
vline = axe.axvline(shot[0], color="0.3", lw=1.2)
info = axe.text(0.01, 0.97, "", transform=axe.transAxes, va="top", fontsize=9.3, family=["Consolas", "Microsoft JhengHei"], zorder=10,
                bbox=dict(boxstyle="round", fc="white", ec="0.6", alpha=0.92))


def render(k):
    g_ln.set_data(gps[:k + 1, 0], gps[:k + 1, 1]); g_cur.set_data([gps[k, 0]], [gps[k, 1]])
    for name in STY:
        v = res[name]["vo"]; lines[name].set_data(v[:k + 1, 0], v[:k + 1, 1]); dots[name].set_data([v[k, 0]], [v[k, 1]])
        eln[name].set_data(shot[:k + 1], res[name]["err"][:k + 1])
    img.set_data(photo(k)); vline.set_xdata([shot[k]] * 2)
    m = M[k]
    ttl.set_text(f"shot {m['shot']}   {m['time'].strftime('%H:%M:%S')}   高度 {m['alt']:.1f} m")
    sp = 0 if k == 0 else np.linalg.norm(gps[k] - gps[k - 1]) / max((M[k]['time'] - M[k - 1]['time']).total_seconds(), 0.1)
    info.set_text(f"機身 R {m['roll']:+5.1f} P {m['pitch']:+5.1f} Y {m['yaw']:5.1f}   cam1 雲台 R {m['gr']:+5.1f} P {m['gp']:+5.1f}\n"
                  f"GPS 地速 {sp:4.1f} m/s   離起飛點 {np.hypot(*gps[k]):5.1f} m\n"
                  + "誤差(m)  " + "  ".join(f"{nm.replace('_cam', '/c')} {res[nm]['err'][k]:4.1f}" for nm in STY))
    fig.canvas.draw()
    return np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()


base = os.path.join(OUT, "VO_anim_20261205A_zh")
vw = cv2.VideoWriter(base + ".mp4", cv2.VideoWriter_fourcc(*"avc1"), fps, (W, H))
if not vw.isOpened():
    vw = cv2.VideoWriter(base + ".mp4", cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
for k in range(n):
    rgb = render(k); vw.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
for _ in range(int(fps * 3)):
    vw.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
vw.release()
cv2.imwrite(base + "_last_frame.png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
print("done", n, "frames")
