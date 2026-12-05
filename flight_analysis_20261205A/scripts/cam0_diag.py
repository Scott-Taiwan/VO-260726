"""cam0 offset diagnosis (20261205A): focal 705 px (11-29 value) vs 610 px (leg-1 length ratio = 1.00), plus a focal sweep.

Writes cam0_diag.json (per-leg length/direction, scale per off-axis band, cross-camera stats)
and ../fig5_cam0_focal_zh.png.
"""
import os, io, json, math, pickle, time
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import vo_methods as V

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
plt.rcParams.update({"font.family": ["Microsoft JhengHei", "DejaVu Sans"], "axes.unicode_minus": False,
                     "font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
R = pickle.load(open(os.path.join(HERE, "pairs.pkl"), "rb")); T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
gps, alt = T["gps"], T["alt"]; h = np.maximum(alt + 0.3, 0.3); cr = alt > 45
M = T["meta"]; sh = np.array([m["shot"] for m in M]); k0, k1 = T["k_c0"], T["k_al"]
mt0 = V.load_meta(0, R["cam0"]["frames"]); pr0 = R["cam0"]["pairs"]
dg = np.diff(gps, axis=0); L = np.linalg.norm(dg, axis=1)
fit_al = lambda xy: V.fit_rot(xy[k0:k1 + 1] - xy[k0], gps[k0:k1 + 1] - gps[k0])


def run_B(f):
    V.LENS[0] = ("equidist", f); mount = 0.0
    for it in range(6):
        xy, _ = V.chain_proj(pr0, mt0, h, 0, "B", mount); th = fit_al(xy)
        if it == 0:
            xy2, _ = V.chain_proj(pr0, mt0, h, 0, "B", mount + 0.1); sgn = -np.sign(fit_al(xy2) - th)
        mount += sgn * th
        if abs(th) < 1e-4: break
    return xy @ V.rot2(fit_al(xy)).T, mount


# legs: vertices from the GPS track
kS = int(np.argmin(gps[:120, 1])); kW = int(np.argmin(gps[:, 0])); kN = kW + int(np.argmax(gps[kW:, 1])); kE = int(np.where(sh == 210)[0][0])
legs = [(k0, kS), (kS, kW), (kW, kN), (kN, kE)]
yaw_med = float(np.median([m["yaw"] for m in M]))


def leg_stats(v):
    out = []
    for a, b in legs:
        g_, d_ = gps[b] - gps[a], v[b] - v[a]
        out.append(dict(ratio=round(float(np.linalg.norm(d_) / np.linalg.norm(g_)), 3),
                        dir_deg=round(math.degrees(math.atan2(g_[0] * d_[1] - g_[1] * d_[0], g_ @ d_)), 1)))
    return out


res = {"legs": [], "B": {}}
for a, b in legs:
    g_ = gps[b] - gps[a]; course = math.degrees(math.atan2(g_[0], g_[1])) % 360
    res["legs"].append(dict(shots=f"{sh[a]}–{sh[b]}", len_m=round(float(np.linalg.norm(g_)), 1),
                            rel_nose_deg=round(((course - yaw_med) + 180) % 360 - 180, 0)))
tracks = {}
for f in (591, 610, 630, 650, 705):
    v, mount = run_B(f); tracks[f] = v; e = np.linalg.norm(v - gps, axis=1)
    eb = np.linalg.norm(v @ V.rot2(V.fit_rot(v, gps)).T - gps, axis=1)
    res["B"][str(f)] = dict(legs=leg_stats(v), rmse=round(float(np.sqrt(np.mean(e ** 2))), 2), max=round(float(e.max()), 2),
                            end=round(float(e[-1]), 2), best_rmse=round(float(np.sqrt(np.mean(eb ** 2))), 2), err=e.tolist())
res["C_cam1_legs"] = leg_stats(T["res"]["C_cam1"]["vo"])

# scale per off-axis band, f = 705 (shows whether the shortfall is focal or edge model)
V.LENS[0] = ("equidist", 705.0); mount705 = run_B(705)[1]; V.LENS[0] = ("equidist", 705.0)
bands = {}
for lo, hi in ((0, 25), (25, 40), (40, 55)):
    rr = []
    for k in range(1, len(h)):
        p = pr0[k - 1]
        if not p["ok"] or not cr[k] or L[k - 1] < 1.2: continue
        th = np.degrees(np.maximum(np.linalg.norm(p["pa"] - V.CC, axis=1), np.linalg.norm(p["pb"] - V.CC, axis=1)) / 705.0)
        s = (th >= lo) & (th < hi)
        if s.sum() < 8: continue
        ga, oa = V.ground(p["pa"][s], 0, mt0[k - 1], h[k - 1], "B", mount705); gb, ob = V.ground(p["pb"][s], 0, mt0[k], h[k], "B", mount705)
        d = V.robust_mean((ga - gb)[oa & ob]); rr.append(d @ dg[k - 1] / L[k - 1] ** 2)
    bands[f"{lo}-{hi}"] = dict(scale=round(float(np.median(rr)), 3), n=len(rr))
res["bands_705"] = bands
V.LENS[0] = ("equidist", 610.0)

# cross-camera same-shot check with the final lens set (cam0 B, cam1 C)
X = pickle.load(open(os.path.join(HERE, "cross_cam.pkl"), "rb"))
m0, m1 = T["res"]["B_cam0"]["mount"], T["res"]["C_cam1"]["mount"]; t = T["t"]
vel = np.gradient(gps, t, axis=0); offs, vs = [], []
for (k, d), r in zip(X["jobs"], X["res"]):
    if r is None: continue
    g0, o0 = V.ground(r["pa"], 0, mt0[k], h[k], "B", m0); g1, o1 = V.ground(r["pb"], 1, M[k], h[k], "C", m1)
    offs.append(V.robust_mean((g0 - g1)[o0 & o1])); vs.append(vel[k])
offs, vs = np.array(offs), np.array(vs)
A = np.zeros((2 * len(offs), 3)); A[0::2, 0] = 1; A[1::2, 1] = 1; A[0::2, 2] = vs[:, 0]; A[1::2, 2] = vs[:, 1]
x, *_ = np.linalg.lstsq(A, offs.ravel(), rcond=None)
rsd = offs - x[:2] - vs * x[2]; sp = np.linalg.norm(vs, axis=1); u = vs / np.maximum(sp, 1e-6)[:, None]
al = np.sum(rsd * u, 1); ct = rsd[:, 0] * -u[:, 1] + rsd[:, 1] * u[:, 0]
res["cross"] = dict(n=len(offs), const_m=round(float(np.hypot(*x[:2])), 1),
                    const_deg=round(math.degrees(math.atan(np.hypot(*x[:2]) / 50.0)), 1), dt_s=round(float(x[2]), 2),
                    along_std=round(float(al.std()), 1), cross_std=round(float(ct.std()), 1))
json.dump(res, open(os.path.join(HERE, "cam0_diag.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

# figure 5
fig, axs = plt.subplots(1, 2, figsize=(13, 5.6), gridspec_kw=dict(width_ratios=[1.1, 1]))
ax = axs[0]
ax.plot(*gps.T, "-", color="k", lw=3.5, alpha=0.55, label="GPS 真值")
for f, c in ((705, "#d62728"), (610, "#ff7f0e")):
    s = res["B"][str(f)]
    ax.plot(*tracks[f].T, "-", color=c, lw=1.6, label=f"B cam0  f = {f} px（RMSE {s['rmse']} m，最大 {s['max']} m）")
for a, b in legs[:3]:
    ax.plot(*gps[b], "o", color="k", ms=5)
ax.plot(0, 0, "o", ms=11, mfc="limegreen", mec="k", label="起飛點")
ax.set_aspect("equal"); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)"); ax.legend(fontsize=8.5, loc="lower left")
ax.set_title("cam0 方法 B：焦距 705 px（11/29 值）vs 610 px（第 1 段長度比例 = 1.00）", fontweight="bold")
ax = axs[1]
x_ = np.arange(4); w = 0.38
r705 = [l["ratio"] for l in res["B"]["705"]["legs"]]; r610 = [l["ratio"] for l in res["B"]["610"]["legs"]]
ax.bar(x_ - w / 2, r705, w, color="#d62728", label="f = 705 px"); ax.bar(x_ + w / 2, r610, w, color="#ff7f0e", label="f = 610 px")
ax.axhline(1, color="k", lw=1)
for i in range(4):
    ax.text(i - w / 2, r705[i] + 0.01, f"{r705[i]:.2f}", ha="center", fontsize=8.5)
    ax.text(i + w / 2, r610[i] + 0.01, f"{r610[i]:.2f}", ha="center", fontsize=8.5)
names = {0: "往前", 1: "側飛", 2: "倒飛", 3: "倒飛偏側"}
ax.set_xticks(x_); ax.set_xticklabels([f"第 {i + 1} 段\n{names[i]}\n{res['legs'][i]['len_m']} m" for i in range(4)])
ax.set_ylim(0.6, 1.15); ax.set_ylabel("VO 航段長度 / GPS 航段長度"); ax.legend(fontsize=9, loc="lower right")
ax.set_title("每段航段長度比例（1.00 = 正確）", fontweight="bold")
fig.tight_layout()
buf = io.BytesIO(); fig.savefig(buf, dpi=150, format="png", bbox_inches="tight", pad_inches=0.08)
for i in range(20):
    try:
        open(os.path.join(OUT, "fig5_cam0_focal_zh.png"), "wb").write(buf.getvalue()); break
    except OSError:
        time.sleep(0.5)
print(json.dumps({k: v for k, v in res.items() if k != "B"}, ensure_ascii=False))
print({f: {k: v for k, v in s.items() if k != "err"} for f, s in res["B"].items()})
