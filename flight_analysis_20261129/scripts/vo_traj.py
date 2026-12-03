"""Stage 2 (20261129): chain pair transforms into VO trajectories and compare with Pixhawk GPS.

Altitude sources per frame:
  baro   : Pixhawk relative altitude from the file name (main result)
  vision : altitude inferred from the chained image scale, anchored to the cruise altitude (method of 20261121)
Alignment of the VO frame (first-image axes) to GPS ENU:
  init   : rotation fitted on the first ALIGN_M metres of GPS track only (realistic: ~ compass heading at start)
  best   : rotation fitted on the whole flight (optimistic upper bound)
"""
import json, csv, math, os, glob
from datetime import datetime
import numpy as np
from scipy.ndimage import median_filter

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.dirname(HERE)
PH = "C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/photo_obtained/20261129_result"
FL = "F3_50m"
CRUISE = 50.0
CAM_H = 0.3            # camera height above ground when sitting on the pad (m)
ALIGN_M = 30.0
R_EARTH = 6378137.0


def parse(fn):
    b = os.path.basename(fn)[:-4].split("_")       # PHOTO_YYYYmmddHHMMSS_shot_camX_lat_lon_altm
    return dict(file=os.path.basename(fn), shot=int(b[2]), time=datetime.strptime(b[1], "%Y%m%d%H%M%S"),
                lat=float(b[4]), lon=float(b[5]), rel_alt=float(b[6][:-1]))


def rot(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def vision_alt(pairs, n):
    """20261121 method: chained log-scale, outlier-filtered, de-biased on cruise, anchored to CRUISE."""
    logs = np.zeros(n - 1); okm = np.array([p["ok"] for p in pairs])
    for k, p in enumerate(pairs):
        if p["ok"]:
            M = np.array(p["M"]); logs[k] = math.log(math.sqrt(abs(np.linalg.det(M[:, :2]))))
    med = median_filter(logs, size=5, mode="nearest")
    logs = np.where(okm & (np.abs(logs - med) > 0.10), med, logs)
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
    bias = float(np.median(logs[c0:c1][okm[c0:c1]]))
    L = np.concatenate([[0], -np.cumsum(np.where(okm, logs - bias, 0.0))])
    return np.clip(CRUISE * np.exp(L - float(np.median(L[c0:c1 + 1]))), 0.5, 1.3 * CRUISE)


def chain(pairs, alt, use):
    """use[k] -> which pair list to use for step k (index into `pairs`, a list of per-camera pair lists)."""
    n = len(alt); P = np.zeros((n, 2)); psi = np.zeros(n); src = [""] * n; yaw = np.zeros(n)
    for k in range(1, n):
        p = None
        for c in use:
            if pairs[c][k - 1]["ok"]: p = pairs[c][k - 1]; src[k] = c; break
        if p is None:
            P[k] = P[k - 1]; psi[k] = psi[k - 1]; src[k] = "FAIL"; continue
        M = np.array(p["M"]); A, t = M[:, :2], M[:, 2]
        s = math.sqrt(abs(np.linalg.det(A))); th = math.atan2(A[1, 0], A[0, 0])
        d_img = -(rot(-th) @ t) / s * alt[k - 1]          # image axes: x right, y down
        P[k] = P[k - 1] + rot(psi[k - 1]) @ d_img; psi[k] = psi[k - 1] - th; yaw[k] = -math.degrees(th)
    xy = np.c_[P[:, 0], -P[:, 1]]                           # x right, y up (nose)
    return xy, -np.degrees(psi), src


def fit_rot(a, b):
    """angle θ minimising |R(θ) a - b|² (both anchored at origin)."""
    num = np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]); den = np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1])
    return math.atan2(num, den)


def metrics(vo, gps, cum_gps):
    e = np.linalg.norm(vo - gps, axis=1)
    L = cum_gps[-1]
    return dict(rmse_m=round(float(np.sqrt(np.mean(e ** 2))), 2), max_err_m=round(float(e.max()), 2),
                end_err_m=round(float(e[-1]), 2), end_err_pct=round(100 * float(e[-1]) / L, 2)), e


if __name__ == "__main__":
    R = json.load(open(os.path.join(HERE, "pairs.json")))
    pairs = {c: R[f"{FL}_{c}"]["pairs"] for c in ("cam0", "cam1")}
    frames = R[f"{FL}_cam0"]["frames"]
    assert [f.replace("_cam0_", "_") for f in frames] == [f.replace("_cam1_", "_") for f in R[f"{FL}_cam1"]["frames"]]
    meta = [parse(f) for f in frames]; n = len(meta)
    lat0, lon0 = meta[0]["lat"], meta[0]["lon"]
    gps = np.array([[(m["lon"] - lon0) * math.radians(1) * R_EARTH * math.cos(math.radians(lat0)),
                     (m["lat"] - lat0) * math.radians(1) * R_EARTH] for m in meta])
    cum_gps = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(gps, axis=0), axis=1))])
    baro = np.array([m["rel_alt"] for m in meta])
    alt_baro = np.maximum(baro + CAM_H, 0.3)
    k_al = int(np.searchsorted(cum_gps, ALIGN_M))
    dt = np.r_[0, [(meta[k]["time"] - meta[k - 1]["time"]).total_seconds() for k in range(1, n)]]

    half = n // 2

    def calib_k(xy, w=20):
        """scale factor VO/GPS from net displacement over w-frame windows, first half of the flight only."""
        dg = np.linalg.norm(gps[w:half] - gps[:half - w], axis=1); dv = np.linalg.norm(xy[w:half] - xy[:half - w], axis=1)
        m = dg > 0.5 * w
        return float(np.median(dv[m] / dg[m]))

    base = {}
    for c in ("cam0", "cam1"):
        for asrc in ("baro", "vision"):
            alt = alt_baro if asrc == "baro" else vision_alt(pairs[c], n)
            xy, head, src = chain(pairs, alt, [c])
            base[(c, asrc)] = (xy, head, src, alt)

    def fuse(asrc, k0, k1):
        """average of both cameras' calibrated per-step displacement (cam0 rotated into cam1's frame)."""
        x0, _, s0, alt = base[("cam0", asrc)]; x1, h1, s1, _ = base[("cam1", asrc)]
        th01 = fit_rot(x0 / k0, x1 / k1)
        d0 = np.diff(x0 / k0, axis=0) @ rot(th01).T; d1 = np.diff(x1 / k1, axis=0)
        ok0 = np.array([s != "FAIL" for s in s0[1:]]); ok1 = np.array([s != "FAIL" for s in s1[1:]])
        d = np.where((ok0 & ok1)[:, None], (d0 + d1) / 2, np.where(ok1[:, None], d1, d0))
        src = [""] + ["cam0+cam1" if a and b else ("cam1" if b else ("cam0" if a else "FAIL")) for a, b in zip(ok0, ok1)]
        return np.vstack([[0, 0], np.cumsum(d, axis=0)]), h1, src, alt, math.degrees(th01)

    variants = {}
    for asrc in ("baro", "vision"):
        for c in ("cam0", "cam1"):
            xy, head, src, alt = base[(c, asrc)]
            variants[f"{c}_{asrc}_nominal"] = (c, asrc, "nominal", xy, head, src, alt, 1.0)
            k = calib_k(xy)
            variants[f"{c}_{asrc}_calib"] = (c, asrc, "calib", xy / k, head, src, alt, k)
        k0 = variants[f"cam0_{asrc}_calib"][7]; k1 = variants[f"cam1_{asrc}_calib"][7]
        xy, head, src, alt, th01 = fuse(asrc, k0, k1)
        variants[f"fused_{asrc}_calib"] = ("cam0+cam1", asrc, "calib", xy, head, src, alt, float("nan"))
        print(f"{asrc}: cam0->cam1 relative yaw {th01:.1f} deg")

    res, rows, summ = {}, [], []
    for name, (cams, asrc, scal, xy, head, src, alt, kfac) in variants.items():
        use = cams.split("+")
        cum_vo = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])
        th_init = fit_rot(xy[1:k_al + 1], gps[1:k_al + 1])
        th_best = fit_rot(xy, gps)
        vo_init = xy @ rot(th_init).T; vo_best = xy @ rot(th_best).T
        mi, e_init = metrics(vo_init, gps, cum_gps); mb, e_best = metrics(vo_best, gps, cum_gps)
        # scale check: VO vs GPS step lengths while cruising/moving (>1.5 m per step)
        st_vo = np.linalg.norm(np.diff(xy, axis=0), axis=1); st_g = np.linalg.norm(np.diff(gps, axis=0), axis=1)
        mv = (st_g > 1.5) & np.array([s not in ("", "FAIL") for s in src[1:]])
        sc = float(np.median(st_vo[mv] / st_g[mv])) if mv.any() else float("nan")
        fails = sum(s == "FAIL" for s in src[1:])
        s = dict(variant=name, cams=cams, altitude=asrc, scale_mode=scal,
                 scale_k=round(kfac, 3) if kfac == kfac else "avg", frames=n, pairs=n - 1, ok=n - 1 - fails, fail=fails,
                 init_rmse_2nd_half_m=round(float(np.sqrt(np.mean(e_init[half:] ** 2))), 2),
                 gps_path_m=round(cum_gps[-1], 1), vo_path_m=round(cum_vo[-1], 1), step_scale_vo_over_gps=round(sc, 3),
                 gps_closure_m=round(float(np.linalg.norm(gps[-1])), 2), vo_closure_m=round(float(np.linalg.norm(xy[-1])), 2),
                 init_rot_deg=round(math.degrees(th_init), 1), init_rmse_m=mi["rmse_m"], init_max_m=mi["max_err_m"],
                 init_end_m=mi["end_err_m"], init_end_pct=mi["end_err_pct"],
                 best_rot_deg=round(math.degrees(th_best), 1), best_rmse_m=mb["rmse_m"], best_max_m=mb["max_err_m"],
                 best_end_m=mb["end_err_m"], best_end_pct=mb["end_err_pct"])
        summ.append(s); print(s)
        res[name] = dict(xy=xy.tolist(), vo_init=vo_init.tolist(), vo_best=vo_best.tolist(), alt=alt.tolist(),
                         err_init=e_init.tolist(), err_best=e_best.tolist(), src=src, head=head.tolist(),
                         th_init=th_init, th_best=th_best)
        for k, m in enumerate(meta):
            pr = None if k == 0 else (pairs[src[k]][k - 1] if src[k] in pairs else pairs[use[0]][k - 1])
            rows.append(dict(variant=name, shot=m["shot"], file=m["file"].replace("_cam0_", f"_{use[0]}_"),
                             time=m["time"].isoformat(), dt_s=dt[k], lat=m["lat"], lon=m["lon"], rel_alt_m=m["rel_alt"],
                             alt_used_m=round(float(alt[k]), 2), gps_E_m=round(gps[k, 0], 3), gps_N_m=round(gps[k, 1], 3),
                             status="START" if k == 0 else ("FAIL(hold)" if src[k] == "FAIL" else f"OK({src[k]})"),
                             n_matches="" if pr is None else pr["n_matches"], n_inliers="" if pr is None else pr["n_inliers"],
                             vo_x_m=round(xy[k, 0], 3), vo_y_m=round(xy[k, 1], 3), heading_deg=round(float(head[k]), 2),
                             vo_E_init_m=round(vo_init[k, 0], 3), vo_N_init_m=round(vo_init[k, 1], 3), err_init_m=round(float(e_init[k]), 3),
                             vo_E_best_m=round(vo_best[k, 0], 3), vo_N_best_m=round(vo_best[k, 1], 3), err_best_m=round(float(e_best[k]), 3),
                             cum_vo_m=round(float(cum_vo[k]), 2), cum_gps_m=round(float(cum_gps[k]), 2),
                             speed_vo_mps=0 if k == 0 or not dt[k] else round(float(np.linalg.norm(xy[k] - xy[k - 1]) / dt[k]), 3),
                             speed_gps_mps=0 if k == 0 or not dt[k] else round(float(np.linalg.norm(gps[k] - gps[k - 1]) / dt[k]), 3)))
    with open(os.path.join(OUT, "VO_result_20261129.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    with open(os.path.join(OUT, "VO_summary_20261129.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, list(summ[0].keys())); w.writeheader(); w.writerows(summ)
    json.dump(dict(meta=[dict(m, time=m["time"].isoformat()) for m in meta], gps=gps.tolist(), baro=baro.tolist(),
                   cum_gps=cum_gps.tolist(), k_align=k_al, summ=summ, res=res),
              open(os.path.join(HERE, "traj.json"), "w"))
