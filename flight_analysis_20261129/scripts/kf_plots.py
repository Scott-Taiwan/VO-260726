"""Figures + CSV for the causal keyframe VO (cam1 only, GPS lost from take-off)."""
import csv, json, math, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
sys.argv = sys.argv[:1]
from kf_eval import load, heading_rot, evaluate, k_factor  # noqa: E402

plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]; plt.rcParams["axes.unicode_minus"] = False
J, F, shots, G, V = load("final")
baro = np.array([r["rel_alt"] for r in F]); tilt = np.array([r["tilt_deg"] for r in F])
rot = heading_rot(V, G, shots); E, e = evaluate(V, G, shots, rot)[1:]
M, _, _ = evaluate(V, G, shots, rot)
age = np.array([r["oldest_ref_age"] for r in F]); n = len(shots)

# ---- other methods under the same protocol (origin = Home, heading from GPS 65-95 only, k from 1st half) ----
T = json.load(open(os.path.join(HERE, "traj.json")))
old = np.array(T["res"]["cam1_baro_nominal"]["xy"]); OLD = old[:, 0] + 1j * old[:, 1]
rows = list(csv.DictReader(open(os.path.join(OUT, "..", "ChatGPT-Analysis", "20261129_result", "trajectory.csv"), encoding="utf-8-sig")))
fl = lambda x: float(x) if x not in ("", "nan") else np.nan
GPT = np.array([fl(r["cam1_local_x_m"]) + 1j * fl(r["cam1_local_y_m"]) for r in rows])
i0 = int(np.argmax(np.isfinite(GPT))); GPT = GPT - GPT[i0]; GPT[:i0] = 0          # take-off point = origin
methods = {}
for name, vo in [("我原本：逐張比對", OLD), ("ChatGPT cam1 軌跡", GPT), ("新：即時關鍵幀", V)]:
    k = k_factor(vo, G, shots, hi=145); r_ = heading_rot(vo / k, G, shots)
    m, Ei, ei = evaluate(vo, G, shots, r_, k); methods[name] = (m, Ei, ei, k)
    print(f"{name:12s} k={k:.3f}  RMSE {m['rmse']:6.2f}  cruise {m['rmse_cruise']:6.2f}  2nd {m['rmse_2nd']:6.2f}  max {m['max']:6.2f}  end {m['end']:6.2f}")
json.dump({k: v[0] for k, v in methods.items()}, open(os.path.join(HERE, "kf_compare.json"), "w"), ensure_ascii=False)

# ---- figure 1: path diagram ----
fig = plt.figure(figsize=(15.5, 8.6))
gs = fig.add_gridspec(3, 2, width_ratios=[1.35, 1], left=0.05, right=0.97, top=0.9, bottom=0.07, wspace=0.18, hspace=0.45)
ax = fig.add_subplot(gs[:, 0]); a1 = fig.add_subplot(gs[0, 1]); a2 = fig.add_subplot(gs[1, 1]); a3 = fig.add_subplot(gs[2, 1])
ax.plot(G.real, G.imag, "-", color="black", lw=3, alpha=0.55, zorder=2, label="GPS 真值（僅供比對，未輸入）")
for i in range(0, n, 5):
    ax.plot([E[i].real, G[i].real], [E[i].imag, G[i].imag], "-", color="0.6", lw=0.6, zorder=1)
P = np.c_[E.real, E.imag]
lc = LineCollection(np.stack([P[:-1], P[1:]], 1), cmap="viridis", linewidths=2.2, zorder=3); lc.set_array(shots[:-1].astype(float)); ax.add_collection(lc)
lcl = np.where(age > 40)[0]
ax.scatter(E[lcl].real, E[lcl].imag, s=28, facecolors="none", edgecolors="tab:red", lw=1.2, zorder=4, label=f"比對到 40 張以前的關鍵幀（迴圈閉合，{len(lcl)} 張）")
for i in list(range(0, n, 10)) + [n - 1]:
    ax.annotate(str(shots[i]), (E[i].real, E[i].imag), fontsize=7.5, xytext=(3, 3), textcoords="offset points", zorder=6,
                bbox=dict(boxstyle="round,pad=0.1", fc="white", ec="none", alpha=0.7))
ax.plot(0, 0, "o", ms=12, mfc="limegreen", mec="k", zorder=7, label="起飛點 Home（唯一已知位置）")
ax.plot(E[-1].real, E[-1].imag, "s", ms=10, mfc="orange", mec="k", zorder=7, label=f"VO 降落點（誤差 {M['end']:.1f} m）")
ax.plot(G[-1].real, G[-1].imag, "D", ms=8, mfc="white", mec="k", zorder=7, label="GPS 降落點")
ax.set_aspect("equal"); ax.autoscale(); ax.margins(0.06); ax.grid(alpha=0.3); ax.legend(fontsize=8.5, loc="lower left")
ax.set_xlabel("東 E (m)"); ax.set_ylabel("北 N (m)"); ax.set_title("VO 航跡 vs GPS（灰線 = 每 5 張的位置誤差）")
cb = fig.colorbar(lc, ax=ax, fraction=0.03, pad=0.01); cb.set_label("相片序號 (shot)")
a1.plot(shots, e, color="tab:red", lw=1.8); a1.set_ylabel("位置誤差 (m)"); a1.grid(alpha=0.3); a1.set_xlim(shots[0], shots[-1])
a1.set_title(f"位置誤差：RMSE {M['rmse']:.1f} m、最大 {M['max']:.1f} m"); a1.axvspan(65, 95, color="0.88", label="代替羅盤的航向段")
a1.legend(fontsize=8, loc="upper left")
a2.plot(shots, baro, color="tab:blue", lw=2); a2.set_ylabel("高度 (m)"); a2.grid(alpha=0.3); a2.set_xlim(shots[0], shots[-1])
a2.set_title("Pixhawk 相對高度（逐張輸入）")
a3.plot(shots, tilt, color="tab:purple", lw=1.3); a3.set_ylabel("傾斜 (°)"); a3.grid(alpha=0.3); a3.set_xlim(shots[0], shots[-1])
a3.set_xlabel("相片序號 (shot)"); a3.set_title("估計的相機殘餘傾斜（雲台先驗 σ = 8°）")
fig.suptitle(f"2026-11-29  cam1 (77° 雲台)  即時關鍵幀 VO — GPS 從起飛即失效（f = {J['f_px']:.0f} px）", fontsize=14, fontweight="bold")
fig.savefig(os.path.join(OUT, "KF_VO_path_cam1.png"), dpi=150); plt.close(fig)

# ---- figure 2: method comparison ----
fig, (a, b) = plt.subplots(1, 2, figsize=(16, 7))
a.plot(G.real, G.imag, "k-", lw=3, alpha=0.55, label="GPS")
cols = {"我原本：逐張比對": "tab:orange", "ChatGPT cam1 軌跡": "tab:purple", "新：即時關鍵幀": "tab:green"}
for name, (m, Ei, ei, k) in methods.items():
    a.plot(Ei.real, Ei.imag, "-", color=cols[name], lw=1.5, label=f"{name}  RMSE {m['rmse']:.1f} m")
    b.plot(shots, ei, "-", color=cols[name], lw=1.6, label=f"{name}  RMSE {m['rmse']:.1f}／終點 {m['end']:.1f} m")
a.plot(0, 0, "o", ms=12, mfc="limegreen", mec="k"); a.set_aspect("equal"); a.grid(alpha=0.3); a.legend(fontsize=9, loc="lower left")
a.set_xlabel("東 E (m)"); a.set_ylabel("北 N (m)"); a.set_title("同一評估條件：GPS 從起飛失效、原點 = Home")
b.axvspan(65, 95, color="0.88"); b.grid(alpha=0.3); b.legend(fontsize=9, loc="upper left"); b.set_xlabel("相片序號 (shot)"); b.set_ylabel("位置誤差 (m)")
b.set_title("位置誤差隨時間（灰底 = 代替羅盤的航向段）")
fig.suptitle("cam1 三種 VO 方法比較（皆用前半段 GPS 校正比例、shot 65–95 決定航向）", fontsize=14, fontweight="bold"); fig.tight_layout()
fig.savefig(os.path.join(OUT, "KF_VO_compare_cam1.png"), dpi=140); plt.close(fig)

# ---- CSV ----
with open(os.path.join(OUT, "KF_VO_result_cam1_20261129.csv"), "w", newline="", encoding="utf-8-sig") as f:
    w = csv.writer(f)
    w.writerow(["shot", "file", "rel_alt_m", "lat", "lon", "gps_E_m", "gps_N_m", "status", "vo_x_m", "vo_y_m", "vo_E_m", "vo_N_m",
                "err_m", "tilt_deg", "yaw_deg", "n_points", "refs_used", "oldest_ref_age", "hacc_m", "compute_ms"])
    for i, r in enumerate(F):
        w.writerow([r["shot"], r["file"], r["rel_alt"], r["lat"], r["lon"], round(G[i].real, 3), round(G[i].imag, 3), r["status"],
                    round(r["x"], 3), round(r["y"], 3), round(E[i].real, 3), round(E[i].imag, 3), round(e[i], 3),
                    round(r["tilt_deg"], 2), round(r["yaw_deg"], 2), r["n_points"], " ".join(map(str, r["refs"])),
                    r["oldest_ref_age"], round(r["hacc"], 2), r["ms"]])
print("saved")
