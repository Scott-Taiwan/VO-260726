"""Out-of-sample check: GPS is assumed available up to shot RESET_SHOT, then lost.
At the reset the VO position is set to the GPS position and its direction is aligned using the last
HEAD_N frames of GPS before the reset (only past data). VO then dead-reckons alone through the 2nd half,
using the scale factor fitted on the 1st half only. Compare against GPS for the 2nd half.
"""
import json, math, os, csv
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
T = json.load(open(os.path.join(HERE, "traj.json")))
gps = np.array(T["gps"]); baro = np.array(T["baro"]); shots = np.array([m["shot"] for m in T["meta"]])
S = {s["variant"]: s for s in T["summ"]}
RESET_SHOT, HEAD_N = 146, 10      # 10 frames = shot 136-146, i.e. after the last turn (133-135) has finished
h = int(np.where(shots == RESET_SHOT)[0][0])
t = np.array([np.datetime64(m["time"]) for m in T["meta"]]); tsec = (t - t[h]).astype(float)
G = gps[h:] - gps[h]
cum = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(G, axis=0), axis=1))])


def rot(a): return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def fit_rot(a, b):
    return math.atan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]), np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1]))


VARS = [("cam0_baro_nominal", "cam0 未校正"), ("cam0_baro_calib", "cam0 校正"), ("cam1_baro_nominal", "cam1 未校正"),
        ("cam1_baro_calib", "cam1 校正"), ("fused_baro_calib", "融合 校正")]
res, rows = {}, []
for v, lab in VARS:
    xy = np.array(T["res"][v]["xy"])                       # VO frame, (calibrated if *_calib)
    past = slice(h - HEAD_N, h + 1)
    th = fit_rot(xy[past] - xy[h], gps[past] - gps[h])    # direction from the last HEAD_N GPS frames before reset
    V = (xy[h:] - xy[h]) @ rot(th).T
    thb = fit_rot(xy[h:] - xy[h], G)                       # upper bound: direction fitted on the 2nd half itself
    Vb = (xy[h:] - xy[h]) @ rot(thb).T
    e = np.linalg.norm(V - G, axis=1); eb = np.linalg.norm(Vb - G, axis=1)
    old = np.array(T["res"][v]["err_init"])[h:]           # no reset: continuous from takeoff
    at = {s: round(float(e[np.searchsorted(tsec[h:], s)]), 1) for s in (30, 60)}
    d = dict(variant=v, label=lab, k=S[v]["scale_k"], rmse=round(float(np.sqrt(np.mean(e ** 2))), 2), max=round(float(e.max()), 2),
             end=round(float(e[-1]), 2), end_pct=round(100 * float(e[-1]) / cum[-1], 1), e30=at[30], e60=at[60],
             best_rmse=round(float(np.sqrt(np.mean(eb ** 2))), 2), noreset_rmse=round(float(np.sqrt(np.mean(old ** 2))), 2),
             noreset_end=round(float(old[-1]), 2), head_deg=round(math.degrees(th), 1), head_best_deg=round(math.degrees(thb), 1))
    rows.append(d); res[v] = dict(V=V, e=e, old=old); print(d)

with open(os.path.join(OUT, "VO_reset_validation_20261129.csv"), "w", newline="", encoding="utf-8-sig") as f:
    w = csv.DictWriter(f, list(rows[0].keys())); w.writeheader(); w.writerows(rows)
json.dump(dict(reset_shot=RESET_SHOT, head_n=HEAD_N, gps_dist_2nd=float(cum[-1]), dur_2nd=float(tsec[-1]), rows=rows),
          open(os.path.join(HERE, "reset.json"), "w"))

# ---- figure ----
fig, (a, b) = plt.subplots(1, 2, figsize=(16, 7.2), gridspec_kw=dict(width_ratios=[1.1, 1]))
a.plot(*gps.T, "-", color="0.85", lw=3, label="GPS（重設前，假設可用）")
a.plot(*gps[h:].T, "-", color="black", lw=3, alpha=0.6, label="GPS 真值（重設後）")
for v, col in [("cam1_baro_nominal", "tab:orange"), ("cam1_baro_calib", "tab:blue"), ("fused_baro_calib", "tab:green"), ("cam0_baro_calib", "tab:red")]:
    r = [x for x in rows if x["variant"] == v][0]
    P = res[v]["V"] + gps[h]
    a.plot(*P.T, "-", color=col, lw=1.4, label=f"{r['label']}  終點誤差 {r['end']} m")
    a.plot(*P[-1], "s", ms=8, mfc=col, mec="k")
a.plot(*gps[h], "*", ms=20, mfc="gold", mec="k", zorder=9, label=f"shot {RESET_SHOT}：VO 重設到 GPS")
a.plot(*gps[-1], "D", ms=9, mfc="white", mec="k", zorder=9, label="GPS 降落點")
for i in range(h, len(shots), 20):
    a.annotate(str(shots[i]), gps[i], fontsize=8, color="0.3", xytext=(3, -10), textcoords="offset points")
a.set_aspect("equal"); a.grid(alpha=0.3); a.legend(fontsize=8.5, loc="lower left"); a.set_xlabel("東 E (m)"); a.set_ylabel("北 N (m)")
a.set_title(f"後半段：shot {RESET_SHOT} 起 GPS 失效，VO 獨立推算（方向取重設前 {HEAD_N} 張 GPS）")
for v, col, ls in [("cam1_baro_nominal", "tab:orange", "-"), ("cam1_baro_calib", "tab:blue", "-"), ("fused_baro_calib", "tab:green", "-"),
                   ("cam0_baro_calib", "tab:red", "-"), ("cam1_baro_calib", "tab:blue", ":")]:
    r = [x for x in rows if x["variant"] == v][0]
    if ls == ":":
        b.plot(shots[h:], res[v]["old"], ls, color=col, lw=1.4, label="cam1 校正（不重設、從起飛一路累積）")
    else:
        b.plot(shots[h:], res[v]["e"], ls, color=col, lw=1.6, label=f"{r['label']}  RMSE {r['rmse']} m")
ax2 = b.twinx(); ax2.fill_between(shots[h:], baro[h:], color="tab:blue", alpha=0.07); ax2.set_ylim(0, 60); ax2.set_ylabel("Pixhawk 高度 (m)", color="0.5")
b.set_xlabel("相片序號 (shot)"); b.set_ylabel("與 GPS 距離 (m)"); b.grid(alpha=0.3); b.legend(fontsize=8.5, loc="upper left")
b.set_title(f"後半段位置誤差（GPS 飛行距離 {cum[-1]:.0f} m、{tsec[-1]:.0f} 秒）"); b.set_zorder(ax2.get_zorder() + 1); b.patch.set_visible(False)
fig.suptitle(f"2026-11-29  獨立驗證：前半段校正係數 → 後半段（shot {RESET_SHOT}–{shots[-1]}）", fontsize=15, fontweight="bold")
fig.tight_layout(); fn = os.path.join(OUT, "VO_reset_validation_20261129.png"); fig.savefig(fn, dpi=140); print(fn)
