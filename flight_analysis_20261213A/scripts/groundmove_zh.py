"""Why the Jetson VO of 20261213A is ~17 m off from the very start (and 20261213B is not)  -> fig7_groundmove_zh.png + groundmove.pkl

The Jetson accumulates VO from shot 1 (program start, on the ground). In 20261213A the aircraft was moved ~17 m on the
ground (shots ~20-37: GPS 1-1.5 m/s, roll 10-22 deg, camera < 0.7 m above the ground) before take-off; at that height
the ground sweeps through the image, almost every pair fails and the move is never added to the VO position.
Uses vo_log.csv / photo_log.csv of BOTH flights (raw cum_err_m = what Mission Planner was shown) and re-zeroes at take-off."""
import os, io, csv, time, pickle, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from lens import PH

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
PB = PH.replace("20261213A", "20261213B")
plt.rcParams.update({"font.family": ["Microsoft JhengHei", "DejaVu Sans"], "axes.unicode_minus": False, "font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
fl = lambda v: float(v) if v not in ("", None) else np.nan


def load(ph):
    vo = {c: {int(r["shot"]): r for r in csv.DictReader(open(f"{ph}/vo_log.csv", encoding="utf-8-sig")) if r["cam"] == c} for c in "01"}
    pl = {int(r["shot"]): r for r in csv.DictReader(open(f"{ph}/photo_log.csv", encoding="utf-8-sig")) if r["cam"] == "0"}
    sh = np.array(sorted(pl)); alt = np.array([fl(pl[s]["rel_alt_m"]) for s in sh])
    takeoff = int(sh[np.argmax(alt > 1.0)])
    D = dict(sh=sh, alt=alt, roll=np.array([fl(pl[s]["roll_deg"]) for s in sh]), pitch=np.array([fl(pl[s]["pitch_deg"]) for s in sh]),
             takeoff=takeoff)
    for c in "01":
        g = lambda k: np.array([fl(vo[c][s][k]) if s in vo[c] else np.nan for s in sh])
        G = np.c_[g("gps_cum_east_m"), g("gps_cum_north_m")]; V = np.c_[g("vo_cum_east_m"), g("vo_cum_north_m")]
        k = list(sh).index(takeoff)
        D[c] = dict(gps=G, vo=V, err=g("cum_err_m"), ok=g("vo_ok") == 1,
                    err_to=np.where(sh >= takeoff, np.linalg.norm((V - V[k]) - (G - G[k]), axis=1), np.nan))
    return D


A, B = load(PH), load(PB)
# the ground move: first/last shot below 1 m with GPS step > 0.4 m
sh = A["sh"]; G = A["1"]["gps"]; step = np.r_[0, np.linalg.norm(np.diff(G, axis=0), axis=1)]
mv = np.where((step > 0.4) & (A["alt"] < 1.0))[0]; i0, i1 = mv[0] - 1, mv[-1]
F = dict(mv_from=int(sh[i0]), mv_to=int(sh[i1]), t_mv=int(sh[i1] - sh[i0]),
         gps_mv=float(np.linalg.norm(G[i1] - G[i0])), vo_mv={c: float(np.linalg.norm(A[c]["vo"][i1] - A[c]["vo"][i0])) for c in "01"},
         fail_mv={c: int((~A[c]["ok"][i0 + 1:i1 + 1]).sum()) for c in "01"}, n_mv=int(i1 - i0),
         roll_max=float(np.nanmax(np.abs(A["roll"][i0:i1 + 1]))), pitch_max=float(np.nanmax(np.abs(A["pitch"][i0:i1 + 1]))),
         gps_dir=float(math.degrees(math.atan2(*(G[i1] - G[i0]))) % 360),
         takeoff_A=A["takeoff"], takeoff_B=B["takeoff"])
for tag, D in (("A", A), ("B", B)):
    k = list(D["sh"]).index(D["takeoff"])
    for c in "01":
        e, et = D[c]["err"], D[c]["err_to"]; kl = int(np.where(~np.isnan(e))[0][-1])
        F[f"{tag}{c}"] = dict(err_takeoff=float(e[k]), raw_max=float(np.nanmax(e)), raw_end=float(e[kl]), last=int(D["sh"][kl]),
                              to_rmse=float(np.sqrt(np.nanmean(et[k:] ** 2))), to_max=float(np.nanmax(et[k:])), to_end=float(et[kl]))
print(F)
pickle.dump(F, open(os.path.join(HERE, "groundmove.pkl"), "wb"))

fig = plt.figure(figsize=(15, 8.2))
gs_ = fig.add_gridspec(2, 2, width_ratios=[0.8, 1.25])
ax = fig.add_subplot(gs_[:, 0]); k = list(sh).index(A["takeoff"])
ax.plot(*G[:k + 1].T, "k-", lw=3.5, alpha=0.5, label=f"GPS（shot 1–{A['takeoff']}，起飛前）")
ax.plot(*G[i0:i1 + 1].T, "-", color="tab:red", lw=2.2, label=f"地面搬動 shot {F['mv_from']}–{F['mv_to']}：GPS {F['gps_mv']:.1f} m")
for c, col in (("1", "#2ca02c"), ("0", "#1f77b4")):
    ax.plot(*A[c]["vo"][:k + 1].T, "o-", color=col, ms=3, lw=1.2, label=f"Jetson VO cam{c}（同期間只累積 {F['vo_mv'][c]:.2f} m）")
ax.plot(0, 0, "o", ms=12, mfc="gold", mec="k", label="程式啟動位置（shot 1）＝ VO 原點")
ax.plot(*G[k], "o", ms=12, mfc="limegreen", mec="k", label=f"實際起飛點（shot {A['takeoff']}）")
ax.annotate("", xy=G[k], xytext=(0, 0), arrowprops=dict(arrowstyle="<->", color="tab:red", lw=1.3, ls="--"))
ax.text(*(G[k] / 2 + [1.0, 0]), f"起飛時 VO 已差\n{F['A1']['err_takeoff']:.1f} m", color="tab:red", fontsize=10, fontweight="bold")
ax.set_aspect("equal"); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)"); ax.legend(fontsize=8.5, loc="upper center", bbox_to_anchor=(0.5, -0.08))
ax.set_title("起飛前的地面移動（12/13 A 趟）", fontweight="bold")

ax = fig.add_subplot(gs_[0, 1])
for tag, D, ls in (("A 趟", A, "-"), ("B 趟", B, ":")):
    ax.plot(D["sh"], D["1"]["err"], ls, color="#2ca02c", lw=2, label=f"{tag} cam1 Jetson 原始誤差（MP 看到的）")
    ax.plot(D["sh"], D["1"]["err_to"], ls, color="tab:purple", lw=1.4, label=f"{tag} cam1 改在起飛（shot {D['takeoff']}）歸零")
ax.axvspan(F["mv_from"], F["mv_to"], color="tab:red", alpha=0.1); ax.text(F["mv_from"], 25.5, " 地面搬動", color="tab:red", fontsize=9, va="top")
ax.set_ylim(0, 30); ax.set_ylabel("與 GPS 位置誤差 (m)"); ax.legend(fontsize=8.2, loc="upper right", ncol=2)
ax.set_title("Jetson cam1 誤差：A 趟一開始就多了約 17 m；起飛歸零後 A 趟比 B 趟還小", fontweight="bold")
ax2 = fig.add_subplot(gs_[1, 1]); w = sh <= 80
ax2.plot(sh[w], A["roll"][w], color="tab:red", lw=1.2, label="roll (°)"); ax2.plot(sh[w], A["pitch"][w], color="tab:purple", lw=1.2, label="pitch (°)")
ax2.plot(sh[w], step[w] * 10, color="k", lw=1.6, label="GPS 每秒位移 ×10 (m)")
for c, y, col in (("1", -26, "#2ca02c"), ("0", -31, "#1f77b4")):
    f_ = ~A[c]["ok"][w]; ax2.plot(sh[w][f_], np.full(f_.sum(), y), "x", color=col, ms=6, mew=2, label=f"cam{c} VO 失敗")
ax2.fill_between(sh[w], A["alt"][w], color="0.6", alpha=0.25, label="相對高度 (m)")
ax2.axvspan(F["mv_from"], F["mv_to"], color="tab:red", alpha=0.1); ax2.axvline(A["takeoff"], color="limegreen", lw=1.5)
ax2.set_ylim(-35, 45); ax2.set_xlim(1, 80); ax2.set_xlabel("相片序號 (shot)"); ax2.legend(fontsize=8.2, ncol=4, loc="upper left")
ax2.set_title("shot 1–80：搬動時機身傾斜 10–22°、鏡頭離地不到 0.7 m → 影像沒有重疊，VO 幾乎每對都失敗", fontweight="bold")
fig.suptitle("Jetson VO 一開始就差約 17 m 的原因：程式啟動後，飛機在地面被移動到起飛點", fontsize=14, fontweight="bold")
fig.tight_layout()
buf = io.BytesIO(); fig.savefig(buf, dpi=150, format="png", bbox_inches="tight", pad_inches=0.08); plt.close(fig)
for i in range(20):
    try:
        open(os.path.join(OUT, "fig7_groundmove_zh.png"), "wb").write(buf.getvalue()); break
    except OSError:
        time.sleep(0.5)
print("ok")
