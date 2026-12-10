"""Figures + CSV for the cam0 re-analysis of flight 20261209B (after the kf_cam0.py runs)."""
import csv; from common import *
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt, matplotlib.font_manager as fm
from matplotlib.ticker import MaxNLocator
F_ = "/usr/share/fonts/opentype/noto/NotoSerifCJK-Regular.ttc".replace("Serif", "Sans")
if not os.path.exists(F_): F_ = F_.replace("Sans", "Serif")
fm.fontManager.addfont(F_); plt.rcParams.update({"font.family": fm.FontProperties(fname=F_).get_name(), "axes.unicode_minus": False, "font.size": 10.5, "axes.grid": True, "grid.alpha": .3})
OUT = os.path.dirname(HERE); lens.MODE = "old"
O = old_pairs("B"); f = Flight(O["cam0"]["frames"]); M = f.M; P = O["cam0"]["pairs"]
xy, dh, _ = V.chain_A(P, f.h, 0); mB, _, _ = f.cal_mount(P, M, 0., np.zeros(2))
mt = [dict(x, yaw=M[0]["yaw"] + dh[k]) for k, x in enumerate(M)]; m, t = mB, np.zeros(2)
for _ in range(2): t = f.cal_tilt(P, mt, m, t); m, xy, fail = f.cal_mount(P, mt, m, t)
R = {"old": f.score("old H", xy, fail)}
for k, tag in (("kf", "s0.25t"), ("loop", "s0.25t_loop")): R[k] = pickle.load(open(f"{HERE}/kf_{tag}_B.pkl", "rb"))["score"]
L = {"old": "原報告 cam0 最佳（方法 H，未校正）", "kf": "新：校正＋關鍵幀", "loop": "新：校正＋關鍵幀＋回訪修正"}
C = {"old": "#d95f02", "kf": "#7fb3d5", "loop": "#1f4e9c"}; shot = np.array([x["shot"] for x in M])
fig, ax = plt.subplots(figsize=(9, 8)); ax.plot(*f.gps.T, color="k", lw=4, alpha=.45, label="Pixhawk GPS")
for k in ("old", "kf", "loop"):
    ax.plot(*R[k]["vo"].T, color=C[k], lw=2.2 if k == "loop" else 1.5, label=f"{L[k]}：RMSE {R[k]['rmse']:.2f} m"); ax.plot(*R[k]["vo"][-1], "s", color=C[k], ms=7)
ax.plot(0, 0, "o", ms=10, mfc="limegreen", mec="k", label="起飛點（方塊＝各方法終點）"); ax.set_aspect("equal"); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)")
ax.legend(loc="upper center", bbox_to_anchor=(.5, -.09), frameon=False); ax.set_title("CAM0 航跡與 GPS 比較（2026-12-09 第 B 趟）"); fig.savefig(f"{OUT}/fig1_cam0_tracks_zh.png", dpi=150, bbox_inches="tight"); plt.close(fig)
fig, ax = plt.subplots(figsize=(10, 4))
for k in ("old", "kf", "loop"): ax.plot(shot, R[k]["err"], color=C[k], lw=2.2 if k == "loop" else 1.5, label=L[k])
ax.set_ylim(0); ax.set_xlabel("照片序號 (shot)"); ax.set_ylabel("與 GPS 的距離 (m)"); ax.legend(frameon=False, loc="upper left"); ax.set_title("位置誤差隨飛行的變化"); fig.savefig(f"{OUT}/fig2_cam0_error_zh.png", dpi=150, bbox_inches="tight"); plt.close(fig)
with open(f"{OUT}/VO_cam0_result_20261209B.csv", "w", newline="", encoding="utf-8-sig") as g:
    w = csv.writer(g); w.writerow(["shot", "time", "lat", "lon", "rel_alt_m", "gps_E_m", "gps_N_m"] + [f"{k}_{c}" for k in R for c in ("E_m", "N_m", "err_m")])
    for i, x in enumerate(M): w.writerow([x["shot"], x["time"].isoformat(timespec="milliseconds"), x["lat"], x["lon"], x["alt"], *np.round(f.gps[i], 3)] + [v for k in R for v in np.round([*R[k]["vo"][i], R[k]["err"][i]], 3)])
for k in R: print(k, {a: R[k][a] for a in ("rmse", "max", "end", "end_pct", "start", "scale", "step_rms")}, R[k]["legs"])
print([int(x) for a in f.legs for x in shot[list(a)]], f.cum[-1])
