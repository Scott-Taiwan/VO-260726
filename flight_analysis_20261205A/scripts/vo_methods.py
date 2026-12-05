"""Stage 2 (20261205A): three VO approaches vs Pixhawk GPS.

Altitude everywhere: the Pixhawk relative altitude in the file name (+0.3 m camera height on the pad).

A  photo only      : nadir assumption, similarity chain; heading is integrated from the image rotation.
B  body attitude   : every inlier ray is rotated by the BODY roll/pitch/yaw (ATTITUDE, compass yaw) and
                     intersected with the ground plane; the step is the robust mean of the ground offsets.
                     Heading comes from the compass each frame (no integrated drift).
C  body + gimbal   : as B, but the camera rotation is body x gimbal (GR/GP/GY are relative to the body).
                     Only meaningful for cam1, which sits on the gimbal; cam0 is hard-mounted (C == B).

Alignment: ONE constant rotation per variant, fitted on the first straight cruise leg only (calibration leg)
(in A it absorbs initial heading + camera mount yaw; in B/C only the camera mount yaw, calibrated
iteratively inside the projection). An optimistic whole-flight fit is reported as well.
"""
import os, csv, math, pickle, json
from datetime import datetime
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
PH = "C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/photo_obtained/20261205A_result"
CAM_H, ALIGN_M, R_E = 0.3, 30.0, 6378137.0
W, H = 1280, 720; CC = np.array([W / 2, H / 2])
LENS = {0: ("equidist", 610.0), 1: ("pinhole", 1211.0)}   # cam0: leg 1 (shot 75-111) length ratio = 1.00 at 610 px (11-29 value 705 was ~17% too long); cam1: 20261129 calibration
SIGN = 1.0                                                   # +1: ATTITUDE convention as documented (debug switch)
R_BC = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], float)   # cam x->body y(right), cam y->-body x, cam z->body z(down)


def Rx(a): c, s = math.cos(a), math.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
def Ry(a): c, s = math.cos(a), math.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
def Rz(a): c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
def rot2(a): return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
def zyx(r, p, y): return Rz(math.radians(y)) @ Ry(math.radians(p)) @ Rx(math.radians(r))


def rays(pix, cam):
    model, f = LENS[cam]; d = pix - CC; r = np.linalg.norm(d, axis=1)
    if model == "pinhole":
        n = d / f
    else:
        th = r / f; n = d * (np.tan(th) / np.maximum(r, 1e-9))[:, None]
    return np.c_[n, np.ones(len(n))]


def ground(pix, cam, m, h, model, mount):
    """ground offsets (E, N) in metres of the given pixels, camera at origin, height h."""
    v = rays(pix, cam) @ Rz(mount).T @ R_BC.T                     # body frame
    if model == "C":
        v = v @ zyx(SIGN * m["gr"], SIGN * m["gp"], m["gy"]).T
    v = v @ zyx(SIGN * m["roll"], SIGN * m["pitch"], m["yaw"]).T               # NED
    ok = v[:, 2] > 0.05
    g = h * v[:, :2] / v[:, 2:3]
    return np.c_[g[:, 1], g[:, 0]], ok                            # (E, N)


def robust_mean(d):
    med = np.median(d, axis=0); r = np.linalg.norm(d - med, axis=1)
    mad = np.median(r) + 1e-6; keep = r < 3 * 1.4826 * mad + 0.05
    return d[keep].mean(axis=0)


def fit_rot(a, b):
    num = np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]); den = np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1])
    return math.atan2(num, den)


def load_meta(cam, frames):
    rows = {r["file"]: r for r in csv.DictReader(open(f"{PH}/cam{cam}/photo_log.csv", encoding="utf-8-sig"))}
    out = []
    for f in frames:
        r = rows[f]
        out.append(dict(file=f, shot=int(r["shot"]), time=datetime.fromisoformat(r["time"]), lat=float(r["lat"]),
                        lon=float(r["lon"]), alt=float(r["rel_alt_m"]), roll=float(r["roll_deg"]), pitch=float(r["pitch_deg"]),
                        yaw=float(r["yaw_deg"]), gr=float(r["gimbal_roll_deg"]), gp=float(r["gimbal_pitch_deg"]),
                        gy=float(r["gimbal_yaw_deg"]), glim=r["gimbal_at_limit"]))
    return out


def refit(p, cam):
    """similarity A->B in normalised (unit-height nadir) coords, least squares over the stored inliers."""
    a = rays(p["pa"], cam)[:, :2]; b = rays(p["pb"], cam)[:, :2]
    ma, mb = a.mean(0), b.mean(0); A, B_ = a - ma, b - mb
    zc = np.sum(A[:, 0] * B_[:, 0] + A[:, 1] * B_[:, 1]); zs = np.sum(A[:, 0] * B_[:, 1] - A[:, 1] * B_[:, 0])
    k = np.hypot(zc, zs) / np.sum(A ** 2); th = math.atan2(zs, zc)
    Rm = k * rot2(th); return np.c_[Rm, mb - Rm @ ma]


def chain_A(pairs, h, cam):
    n = len(h); P = np.zeros((n, 2)); psi = np.zeros(n); fail = np.zeros(n, bool)
    for k in range(1, n):
        p = pairs[k - 1]
        if not p["ok"]:
            P[k] = P[k - 1]; psi[k] = psi[k - 1]; fail[k] = True; continue
        M = refit(p, cam); A, t = M[:, :2], M[:, 2]
        s = math.sqrt(abs(np.linalg.det(A))); th = math.atan2(A[1, 0], A[0, 0])
        P[k] = P[k - 1] + rot2(psi[k - 1]) @ (-(rot2(-th) @ t) / s * h[k - 1]); psi[k] = psi[k - 1] - th
    return np.c_[P[:, 0], -P[:, 1]], -np.degrees(psi), fail          # x right, y nose-up; heading change (deg, CW+)


def chain_proj(pairs, meta, h, cam, model, mount):
    n = len(h); P = np.zeros((n, 2)); fail = np.zeros(n, bool)
    for k in range(1, n):
        p = pairs[k - 1]
        if not p["ok"]:
            P[k] = P[k - 1]; fail[k] = True; continue
        ga, oa = ground(p["pa"], cam, meta[k - 1], h[k - 1], model, mount)
        gb, ob = ground(p["pb"], cam, meta[k], h[k], model, mount)
        ok = oa & ob
        P[k] = P[k - 1] + robust_mean(ga[ok] - gb[ok])
    return P, fail


if __name__ == "__main__":
    R = pickle.load(open(os.path.join(HERE, "pairs.pkl"), "rb"))
    frames = {c: R[f"cam{c}"]["frames"] for c in (0, 1)}
    assert [f.split("_cam0_")[0] for f in frames[0]] == [f.split("_cam1_")[0] for f in frames[1]]
    meta = {c: load_meta(c, frames[c]) for c in (0, 1)}
    M0 = meta[1]; n = len(M0)
    lat0, lon0 = M0[0]["lat"], M0[0]["lon"]
    gps = np.array([[(m["lon"] - lon0) * math.radians(1) * R_E * math.cos(math.radians(lat0)),
                     (m["lat"] - lat0) * math.radians(1) * R_E] for m in M0])
    cum_g = np.r_[0, np.cumsum(np.linalg.norm(np.diff(gps, axis=0), axis=1))]
    alt = np.array([m["alt"] for m in M0]); h = np.maximum(alt + CAM_H, 0.3)
    k_c0 = int(np.argmax(alt > 45))                      # alignment window: first ALIGN_M m of horizontal flight
    # end of the first straight leg: 5-shot track direction turns > 30 deg from the leg's initial direction
    k_s = int(np.searchsorted(cum_g, cum_g[k_c0] + 10.0))
    d0 = gps[k_s] - gps[k_c0]; d0 /= np.linalg.norm(d0)
    k_al = k_s
    while k_al + 5 < len(gps):
        d = gps[k_al + 5] - gps[k_al]
        if np.linalg.norm(d) > 2 and d @ d0 < math.cos(math.radians(30)) * np.linalg.norm(d): break
        k_al += 1
    k_al += 2
    print(f"alignment leg: shot {M0[k_c0]['shot']} .. {M0[k_al]['shot']}  ({cum_g[k_al] - cum_g[k_c0]:.1f} m)")

    def fit_al(xy):
        return fit_rot(xy[k_c0:k_al + 1] - xy[k_c0], gps[k_c0:k_al + 1] - gps[k_c0])
    cruise = alt > 45
    t = np.array([(m["time"] - M0[0]["time"]).total_seconds() for m in M0])

    variants = [("A", 0), ("A", 1), ("B", 0), ("B", 1), ("C", 1)]
    res, summ = {}, []
    for model, cam in variants:
        pairs = R[f"cam{cam}"]["pairs"]; mt = meta[cam]
        mount = 0.0
        if model == "A":
            xy, dhead, fail = chain_A(pairs, h, cam)
        else:
            for it in range(6):                  # calibrate camera-mount yaw on the first ALIGN_M m only
                xy, fail = chain_proj(pairs, mt, h, cam, model, mount)
                th = fit_al(xy)
                if it == 0:                       # determine which way an image-plane rotation turns the track
                    xy2, _ = chain_proj(pairs, mt, h, cam, model, mount + 0.1)
                    sgn = -np.sign((fit_al(xy2) - th) / 0.1)
                mount += sgn * th
                if abs(th) < 1e-4: break
            dhead = None
        th_i = fit_al(xy); th_b = fit_rot(xy, gps)
        vo_i = xy @ rot2(th_i).T; vo_b = xy @ rot2(th_b).T
        e_i = np.linalg.norm(vo_i - gps, axis=1); e_b = np.linalg.norm(vo_b - gps, axis=1)
        # leg-calibrated: scale + rotation both from the calibration leg (net displacement over the leg)
        a_ = xy[k_c0:k_al + 1] - xy[k_c0]; b_ = gps[k_c0:k_al + 1] - gps[k_c0]
        k_sc = float(np.linalg.norm(b_[-1]) / np.linalg.norm(a_[-1]))
        vo_c = (xy * k_sc) @ rot2(th_i).T; e_c = np.linalg.norm(vo_c - gps, axis=1)
        st_v = np.linalg.norm(np.diff(xy, axis=0), axis=1); st_g = np.linalg.norm(np.diff(gps, axis=0), axis=1)
        mv = (st_g > 1.0) & ~fail[1:] & cruise[1:]
        dstep = np.diff(vo_b, axis=0) - np.diff(gps, axis=0); mc = ~fail[1:] & cruise[1:]
        step_err = np.linalg.norm(dstep, axis=1)
        if model == "A":   # heading the VO believes = compass at start + integrated image rotation
            head = M0[0]["yaw"] + dhead
        else:
            head = np.array([m["yaw"] for m in mt])
        name = f"{model}_cam{cam}"
        s = dict(variant=name, approach=model, cam=f"cam{cam}", pairs=n - 1, fail=int(fail.sum()),
                 mount_yaw_deg=round(math.degrees(mount), 2) if model != "A" else "",
                 align_rot_deg=round(math.degrees(th_i), 2),
                 scale_vo_over_gps=round(float(np.median(st_v[mv] / st_g[mv])), 3),
                 gps_path_m=round(float(cum_g[-1]), 1), vo_path_m=round(float(st_v.sum()), 1),
                 rmse_m=round(float(np.sqrt(np.mean(e_i ** 2))), 2), max_m=round(float(e_i.max()), 2),
                 end_m=round(float(e_i[-1]), 2), end_pct=round(100 * float(e_i[-1]) / cum_g[-1], 2),
                 cruise_rmse_m=round(float(np.sqrt(np.mean(e_i[cruise] ** 2))), 2),
                 legcal_scale=round(k_sc, 3), legcal_rmse_m=round(float(np.sqrt(np.mean(e_c ** 2))), 2),
                 legcal_end_m=round(float(e_c[-1]), 2),
                 best_rmse_m=round(float(np.sqrt(np.mean(e_b ** 2))), 2), best_end_m=round(float(e_b[-1]), 2),
                 step_err_rms_m=round(float(np.sqrt(np.mean(step_err[mc] ** 2))), 2),
                 head_drift_end_deg=round(float(head[-1] - M0[-1]["yaw"]), 2))
        summ.append(s); print(s, flush=True)
        res[name] = dict(vo_cal=vo_c, err_cal=e_c, k_sc=k_sc, step_err=np.r_[0, step_err], xy=xy, vo=vo_i, vo_best=vo_b, err=e_i, err_best=e_b, fail=fail, head=head, mount=mount)

    rows = []
    for k, m in enumerate(M0):
        row = dict(shot=m["shot"], time=m["time"].isoformat(timespec="milliseconds"), t_s=round(t[k], 2),
                   lat=m["lat"], lon=m["lon"], rel_alt_m=m["alt"], roll=m["roll"], pitch=m["pitch"], yaw=m["yaw"],
                   gimbal_roll=m["gr"], gimbal_pitch=m["gp"], gps_E_m=round(gps[k, 0], 3), gps_N_m=round(gps[k, 1], 3),
                   cum_gps_m=round(cum_g[k], 2))
        for c in (0, 1):
            p = R[f"cam{c}"]["pairs"][k - 1] if k else None
            row[f"cam{c}_inliers"] = "" if p is None else p["n_inliers"]
        for name, r in res.items():
            row[f"{name}_E"] = round(r["vo"][k, 0], 3); row[f"{name}_N"] = round(r["vo"][k, 1], 3)
            row[f"{name}_err_m"] = round(r["err"][k], 3)
        rows.append(row)
    with open(os.path.join(OUT, "VO_result_20261205A.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    with open(os.path.join(OUT, "VO_summary_20261205A.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, list(summ[0].keys())); w.writeheader(); w.writerows(summ)
    pickle.dump(dict(meta=M0, meta0=meta[0], gps=gps, alt=alt, t=t, cum_g=cum_g, k_al=k_al, k_c0=k_c0, summ=summ, res=res),
                open(os.path.join(HERE, "traj.pkl"), "wb"))
