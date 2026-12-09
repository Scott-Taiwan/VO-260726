"""Shot-by-shot replay of the cam1 keyframe VO (recent keyframes only, no loop closure), 20261209B.
Left: GPS vs keyframe VO (main setting) and per-pair approach B. Right top: current cam1 photo next to the OLDEST
keyframe it was matched against. Right bottom: error curves.
usage: python animate_kf_zh.py [fps]   writes ../VO_anim_KF_cam1_20261209B_zh.mp4 (+ _last_frame.png)"""
import os, sys, pickle
import numpy as np, cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]; plt.rcParams["axes.unicode_minus"] = False
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
from lens import PH  # noqa: E402

fps = float(sys.argv[1]) if len(sys.argv) > 1 else 5
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
gps, alt, M, res = T["gps"], T["alt"], T["meta"], T["res"]; S = {s["variant"]: s for s in T["summ"]}
KF = pickle.load(open(os.path.join(HERE, "kf_cam1_att_s1.pkl"), "rb")); fr = KF["frames"]
n = len(M); shot = np.array([m["shot"] for m in M])
RUNS = {"KF": (KF["vo"], KF["err"], "#d62728", 2.4, f"關鍵幀 VO（Pixhawk 姿態先驗 σ 1°，RMSE {KF['summ']['rmse_m']} m）"),
        "B": (res["B_cam1"]["vo"], res["B_cam1"]["err"], "#ff7f0e", 1.4, f"逐張 B +機身姿態（RMSE {S['B_cam1']['rmse_m']} m）")}


def load(k):
    return cv2.cvtColor(cv2.resize(cv2.imread(f"{PH}/cam1/{M[k]['file']}"), (640, 360)), cv2.COLOR_BGR2RGB)


def ref_index(k):
    """index of the oldest keyframe used for frame k (kf_vo frame counter is 1-based: frame = index + 1)."""
    return min(fr[k]["refs"]) - 1 if fr[k]["refs"] else None


def photo(k):
    a = load(k); j = ref_index(k)
    b = load(j) if j is not None else np.full((360, 640, 3), 235, np.uint8)
    return np.hstack([a, np.full((360, 12, 3), 255, np.uint8), b])


W, H, DPI = 1600, 900, 100
fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI)
gs = fig.add_gridspec(2, 2, width_ratios=[1.0, 1.2], left=0.045, right=0.955, top=0.9, bottom=0.07, wspace=0.14, hspace=0.25)
ax = fig.add_subplot(gs[:, 0]); axi = fig.add_subplot(gs[0, 1]); axe = fig.add_subplot(gs[1, 1])
fig.suptitle("2026-12-09 第 B 趟（50 m）– cam1（77°，固定安裝）關鍵幀 VO vs GPS：只使用剛經過的關鍵幀（無迴路閉合）",
             fontsize=14.5, fontweight="bold")
ax.plot(*gps.T, "-", color="0.88", lw=5, zorder=1)
g_ln, = ax.plot([], [], "-", color="k", lw=3.5, alpha=0.55, zorder=2, label="GPS 真值 (Pixhawk)")
lines, dots = {}, {}
for k_, (v, e, c, lw, lb) in RUNS.items():
    lines[k_], = ax.plot([], [], "-", color=c, lw=lw, zorder=4 if k_ == "KF" else 3, alpha=1 if k_ == "KF" else 0.7, label=lb)
    dots[k_], = ax.plot([], [], "o", ms=8, color=c, mec="k", zorder=5)
kf_pts, = ax.plot([], [], "^", ms=6, mfc="white", mec="#d62728", zorder=4, label="關鍵幀位置")
ref_ln, = ax.plot([], [], ":", color="#d62728", lw=1.5, zorder=4, label="目前參考的關鍵幀")
g_cur, = ax.plot([], [], "D", ms=11, mfc="white", mec="k", mew=2, zorder=6)
ax.plot(0, 0, "o", ms=12, mfc="limegreen", mec="k", zorder=4, label="起飛點")
allp = np.vstack([gps] + [r[0] for r in RUNS.values()]); pad = 5
ax.set_xlim(allp[:, 0].min() - pad, allp[:, 0].max() + pad); ax.set_ylim(allp[:, 1].min() - pad - 16, allp[:, 1].max() + pad)
ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)")
ax.legend(loc="lower left", fontsize=8.2)
axi.set_axis_off(); img = axi.imshow(photo(0)); ttl = axi.set_title("", fontsize=11)
lt = axi.text(0.01, 1.0, "", transform=axi.transAxes, va="bottom", fontsize=9, color="0.3")
rt = axi.text(0.99, 1.0, "", transform=axi.transAxes, va="bottom", ha="right", fontsize=9, color="#d62728")
eln = {}
for k_, (v, e, c, lw, lb) in RUNS.items():
    axe.plot(shot, e, "-", color=c, lw=0.8, alpha=0.2)
    eln[k_], = axe.plot([], [], "-", color=c, lw=1.8 if k_ == "KF" else 1.3)
axe.set_xlim(shot[0], shot[-1]); axe.set_ylim(0, max(r[1].max() for r in RUNS.values()) * 1.15); axe.grid(alpha=0.3)
axe.set_xlabel("相片序號 (shot)"); axe.set_ylabel("與 GPS 位置誤差 (m)")
axa = axe.twinx(); axa.fill_between(shot, alt, color="0.6", alpha=0.12); axa.set_ylim(0, 60); axa.set_ylabel("相對高度 (m)", color="0.4")
vline = axe.axvline(shot[0], color="0.3", lw=1.2)
info = axe.text(0.01, 0.97, "", transform=axe.transAxes, va="top", fontsize=9.3, family=["Consolas", "Microsoft JhengHei"], zorder=10,
                bbox=dict(boxstyle="round", fc="white", ec="0.6", alpha=0.92))
kf_idx = []   # indices that became keyframes (refs ever used)


def render(k):
    g_ln.set_data(gps[:k + 1, 0], gps[:k + 1, 1]); g_cur.set_data([gps[k, 0]], [gps[k, 1]])
    for k_, (v, e, c, lw, lb) in RUNS.items():
        lines[k_].set_data(v[:k + 1, 0], v[:k + 1, 1]); dots[k_].set_data([v[k, 0]], [v[k, 1]])
        eln[k_].set_data(shot[:k + 1], e[:k + 1])
    v = KF["vo"]
    for rf in fr[k]["refs"]:
        if rf - 1 not in kf_idx and rf - 1 != k - 1: kf_idx.append(rf - 1)
    kf_pts.set_data(v[kf_idx, 0], v[kf_idx, 1]) if kf_idx else kf_pts.set_data([], [])
    j = ref_index(k)
    ref_ln.set_data(*([[v[j, 0], v[k, 0]], [v[j, 1], v[k, 1]]] if j is not None else [[], []]))
    img.set_data(photo(k)); vline.set_xdata([shot[k]] * 2)
    m = M[k]; r = fr[k]
    ttl.set_text(f"shot {m['shot']}   {m['time'].strftime('%H:%M:%S')}   高度 {m['alt']:.1f} m   狀態 {r['status']}")
    lt.set_text("目前照片 cam1")
    rt.set_text(f"最舊參考關鍵幀：shot {shot[j]}（{k - j} 張前）" if j is not None else "（無參考）")
    sp = 0 if k == 0 else np.linalg.norm(gps[k] - gps[k - 1]) / max((M[k]['time'] - M[k - 1]['time']).total_seconds(), 0.1)
    info.set_text(f"機身 R {m['roll']:+5.1f} P {m['pitch']:+5.1f} Y {m['yaw']:5.1f}（Pixhawk）\n"
                  f"GPS 地速 {sp:4.1f} m/s   離起飛點 {np.hypot(*gps[k]):5.1f} m\n"
                  f"參考 {len(r['refs'])} 張  配對點 {r['n_points']:4d}   "
                  f"誤差(m) 關鍵幀 {KF['err'][k]:4.1f}  逐張B {res['B_cam1']['err'][k]:4.1f}")
    fig.canvas.draw()
    return np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()


base = os.path.join(OUT, "VO_anim_KF_cam1_20261209B_zh")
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
