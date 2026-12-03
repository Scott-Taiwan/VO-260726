"""Stage 2: chain pair transforms -> altitude profile + trajectory, write CSV + plots."""
import json, csv, math, os, sys
import numpy as np
from scipy.ndimage import median_filter
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

OUT = sys.argv[1] if len(sys.argv) > 1 else "out"
os.makedirs(OUT, exist_ok=True)
B = r"C:\Claude-Code\Jetson_drone\gpsless_VO_run1\gpsless_VO_image\photo_obtained"
FOLDER = {"F1_50m": "20261121_091510_photo_dualcam_camboth", "F2_60m": "20261121_093557_photo_dualcam_camboth"}
CRUISE = {"F1_50m": 50.0, "F2_60m": 60.0}
CAMNAME = {0: "cam0 (166° 廣角)", 1: "cam1 (77°)"}
R = json.load(open("pairs.json"))
if os.environ.get("PAIRS_OVERRIDE"):          # e.g. cam0 re-run with corrected principal point
    R.update(json.load(open(os.environ["PAIRS_OVERRIDE"])))


def photo_times(folder):
    t = {}
    with open(os.path.join(B, folder, "photo_log.csv")) as f:
        for row in csv.DictReader(f):
            t[row["file"]] = row["time"]
    return t


def rot(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def process(key):
    fl, cam = key.rsplit("_cam", 1); cam = int(cam)
    H = CRUISE[fl]
    seq = R[key]; frames = seq["frames"]; pairs = seq["pairs"]
    times = photo_times(FOLDER[fl])
    from datetime import datetime
    ts = [datetime.fromisoformat(times[f]) for f in frames]
    n = len(frames)
    # --- altitude profile from chained scale ---
    logs = np.zeros(n - 1)
    for k, p in enumerate(pairs):
        if p["ok"]:
            M = np.array(p["M"]); logs[k] = math.log(math.sqrt(abs(np.linalg.det(M[:, :2]))))
    okm = np.array([p["ok"] for p in pairs])
    # reject single-pair scale outliers (bad RANSAC scale) vs. a 5-pair running median
    med = median_filter(logs, size=5, mode="nearest")
    scale_outlier = okm & (np.abs(logs - med) > 0.10)
    logs = np.where(scale_outlier, med, logs)
    # 1) initial cruise guess: the longest run where smoothed |log s| < 0.06
    sm = median_filter(np.abs(logs), size=5, mode="nearest") < 0.06
    best, cur, st = (0, 0), 0, 0
    for k, v in enumerate(sm):
        if v:
            if cur == 0: st = k
            cur += 1
            if cur > best[1] - best[0]: best = (st, k + 1)
        else:
            cur = 0
    c0, c1 = best
    # 2) systematic scale bias (camera tilt / lens model) = median log s in cruise
    bias = float(np.median(logs[c0:c1][okm[c0:c1]]))
    logs_c = np.where(okm, logs - bias, 0.0)
    L = np.concatenate([[0], -np.cumsum(logs_c)])         # log(a_k / a_0), bias-corrected
    ref = float(np.median(L[c0:c1 + 1]))
    alt = np.clip(H * np.exp(L - ref), 0.5, 1.3 * H)
    i0, i1 = c0, c1                                         # cruise frame indices
    scale_bias_pct = (math.exp(-bias) - 1) * 100
    # --- pose chain ---
    P = np.zeros((n, 2)); psi = np.zeros(n)
    rows = []
    cum = 0.0
    for k in range(n):
        r = dict(flight=fl, camera=f"cam{cam}", shot=int(frames[k].split("_")[2]), file=frames[k],
                 time=ts[k].isoformat(timespec="milliseconds"))
        if k == 0:
            r.update(status="START", dt_s=0.0, n_matches="", n_inliers="", inlier_ratio="", scale="",
                     yaw_change_deg="", dx_right_m=0.0, dy_forward_m=0.0, dE_m=0.0, dN_m=0.0, speed_mps=0.0)
        else:
            p = pairs[k - 1]; dt = (ts[k] - ts[k - 1]).total_seconds()
            r.update(dt_s=round(dt, 3), n_matches=p["n_matches"], n_inliers=p["n_inliers"],
                     inlier_ratio=round(p["n_inliers"] / p["n_matches"], 3) if p["n_matches"] else 0)
            if p["ok"]:
                M = np.array(p["M"]); A = M[:, :2]; t = M[:, 2]
                s = math.sqrt(abs(np.linalg.det(A))); th = math.atan2(A[1, 0], A[0, 0])
                d_img = -(rot(-th) @ t) / s * alt[k - 1]        # camera k shift, in image k-1 axes (x right, y down)
                d_w = rot(psi[k - 1]) @ d_img
                P[k] = P[k - 1] + d_w; psi[k] = psi[k - 1] - th
                r.update(status="OK", scale=round(s, 4), yaw_change_deg=round(-math.degrees(th), 3),
                         dx_right_m=round(d_img[0], 3), dy_forward_m=round(-d_img[1], 3))
            else:
                P[k] = P[k - 1]; psi[k] = psi[k - 1]; d_w = np.zeros(2)
                r.update(status="FAIL(hold)", scale="", yaw_change_deg="", dx_right_m=0.0, dy_forward_m=0.0)
            step = float(np.linalg.norm(d_w)); cum += step
            r.update(dE_m=round(d_w[0], 3), dN_m=round(-d_w[1], 3), speed_mps=round(step / dt, 3) if dt else 0)
        r.update(heading_deg=round(-math.degrees(psi[k]), 2), altitude_est_m=round(alt[k], 2),
                 x_m=round(P[k, 0], 3), y_m=round(-P[k, 1], 3), cum_dist_m=round(cum, 2),
                 phase="climb" if k < i0 else ("descent" if k > i1 else "cruise"))
        rows.append(r)
    xy = np.c_[P[:, 0], -P[:, 1]]
    summ = dict(key=key, flight=fl, camera=f"cam{cam}", frames=n, pairs=n - 1,
                ok=sum(p["ok"] for p in pairs), fail=sum(not p["ok"] for p in pairs),
                path_len_m=round(cum, 1), closure_err_m=round(float(np.linalg.norm(xy[-1] - xy[0])), 2),
                closure_pct=round(100 * float(np.linalg.norm(xy[-1] - xy[0])) / cum, 2) if cum else 0,
                max_range_m=round(float(np.linalg.norm(xy, axis=1).max()), 1),
                net_yaw_deg=round(-math.degrees(psi[-1]), 1),
                cruise_shots=f"{rows[i0]['shot']}-{rows[i1]['shot']}",
                alt0_est_m=round(float(alt[0]), 1), alt_end_est_m=round(float(alt[-1]), 1),
                scale_bias_pct_per_frame=round(scale_bias_pct, 2),
                med_inliers=int(np.median([p["n_inliers"] for p in pairs])),
                max_speed=round(max(r["speed_mps"] for r in rows), 1))
    return rows, xy, alt, summ


def plot(key, rows, xy, alt, summ):
    fl, cam = key.rsplit("_cam", 1); cam = int(cam)
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(13, 6.2), gridspec_kw=dict(width_ratios=[1.45, 1]))
    seg = np.stack([xy[:-1], xy[1:]], axis=1)
    tt = np.arange(len(xy))
    lc = LineCollection(seg, cmap="viridis", linewidths=2.2)
    lc.set_array(tt[:-1]); ax.add_collection(lc)
    fails = [i for i, r in enumerate(rows) if r["status"].startswith("FAIL")]
    if fails:
        ax.scatter(xy[fails, 0], xy[fails, 1], marker="x", c="red", s=40, zorder=4, label=f"匹配失敗 ({len(fails)})")
    for i in range(0, len(xy), 20):
        ax.annotate(str(rows[i]["shot"]), xy[i], fontsize=7, color="0.35", xytext=(3, 3), textcoords="offset points")
    ax.plot(*xy[0], "o", ms=11, mfc="limegreen", mec="k", zorder=5, label="起點 (Home)")
    ax.plot(*xy[-1], "s", ms=10, mfc="orange", mec="k", zorder=5, label="終點 (降落)")
    ax.plot([xy[0, 0], xy[-1, 0]], [xy[0, 1], xy[-1, 1]], "r--", lw=1, label=f"閉合誤差 {summ['closure_err_m']} m")
    ax.set_aspect("equal"); ax.autoscale(); ax.margins(0.08); ax.grid(alpha=0.3)
    ax.set_xlabel("X (m)  → 起始影像右方"); ax.set_ylabel("Y (m)  → 起始影像上方 (機頭)")
    cb = fig.colorbar(lc, ax=ax, fraction=0.035, pad=0.02); cb.set_label("影像序號 (秒)")
    ax.legend(loc="best", fontsize=8.5)
    ax.set_title(f"{'航班1  50 m' if fl == 'F1_50m' else '航班2  60 m'} — {CAMNAME[cam]}  VO 估算航跡", fontsize=13)
    shots = [r["shot"] for r in rows]
    ax2.plot(shots, alt, "-", color="tab:blue", lw=2, label="估算高度 (m)")
    ax2.set_xlabel("拍攝序號 (shot)"); ax2.set_ylabel("高度 (m)", color="tab:blue"); ax2.grid(alpha=0.3)
    ax3 = ax2.twinx()
    sp = [r["speed_mps"] for r in rows]
    ax3.plot(shots, sp, "-", color="tab:orange", lw=1, alpha=0.8, label="地速 (m/s)")
    ax3.set_ylabel("地速 (m/s)", color="tab:orange")
    ax2.set_title("高度剖面 / 地速", fontsize=11)
    txt = (f"路徑長 {summ['path_len_m']} m\n閉合誤差 {summ['closure_err_m']} m ({summ['closure_pct']}%)\n"
           f"成功配對 {summ['ok']}/{summ['pairs']}\n最大離家 {summ['max_range_m']} m")
    ax2.text(0.02, 0.03, txt, transform=ax2.transAxes, fontsize=9, va="bottom",
             bbox=dict(boxstyle="round", fc="white", ec="0.7"))
    fig.tight_layout()
    fn = os.path.join(OUT, f"VO_path_{fl}_cam{cam}.png")
    fig.savefig(fn, dpi=150); plt.close(fig)
    return fn


if __name__ == "__main__":
    allrows, summs, paths = [], [], {}
    for key in ["F1_50m_cam0", "F1_50m_cam1", "F2_60m_cam0", "F2_60m_cam1"]:
        if key not in R: continue
        rows, xy, alt, summ = process(key)
        plot(key, rows, xy, alt, summ)
        allrows += rows; summs.append(summ); paths[key] = xy.tolist()
        print(summ)
    cols = ["flight", "camera", "shot", "file", "time", "dt_s", "status", "phase", "n_matches", "n_inliers",
            "inlier_ratio", "scale", "yaw_change_deg", "heading_deg", "altitude_est_m", "dx_right_m",
            "dy_forward_m", "dE_m", "dN_m", "x_m", "y_m", "cum_dist_m", "speed_mps"]
    with open(os.path.join(OUT, "VO_result_20261121.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, cols); w.writeheader(); w.writerows(allrows)
    with open(os.path.join(OUT, "VO_summary_20261121.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, list(summs[0].keys())); w.writeheader(); w.writerows(summs)
    json.dump(dict(summ=summs, paths=paths), open(os.path.join(OUT, "summary.json"), "w"))
