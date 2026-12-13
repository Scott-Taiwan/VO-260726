"""Onboard (Jetson, live during the flight) VO from photo_capture_dualcam_GPS_ATT_VO_imghead_MP.py -> vo_log.csv.

This flight the Jetson ran VO on BOTH cameras with heading=image (vo_imghead.py): per-pair, calibrated lens
(cam0 fisheye calib_cam0.json, cam1 calib_cam1.json), body roll/pitch, mount yaw cam0 0 / cam1 -7 deg, heading =
image-integrated rotation, anchored to the compass mean over the first 20 steps >= 1 m/s above 10 m.
vo_log.csv also carries the same steps re-oriented with the raw compass (vo_cmp_cum_*), for comparison.

Each series is re-zeroed at the first analysed shot (55, still on the ground). The log has no rows for the last
shot(s) (the program was frozen before their VO was written, see report) -> NaN, stats end at the last logged shot.
Evaluated two ways:
  raw     : exactly the N/E the Jetson produced (what went to Mission Planner), re-zeroed only
  aligned : one rotation fitted on leg 1, same as every offline variant
Writes onboard.pkl."""
import os, csv, pickle, math
import numpy as np
import vo_methods as V
from lens import PH

HERE = os.path.dirname(os.path.abspath(__file__))
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb")); M, gps, alt = T["meta"], T["gps"], T["alt"]
k0, k1 = T["k_c0"], T["k_al"]
ALL = list(csv.DictReader(open(f"{PH}/vo_log.csv", encoding="utf-8-sig")))
f = lambda r, k: float(r[k]) if r[k] != "" else np.nan
cr = alt > 45
out = {}
for cam in ("0", "1"):
    rows = {int(r["shot"]): r for r in ALL if r["cam"] == cam}
    for tag, ce, cn in (("img", "vo_cum_east_m", "vo_cum_north_m"), ("cmp", "vo_cmp_cum_east_m", "vo_cmp_cum_north_m")):
        NE = np.array([[f(rows[m["shot"]], ce), f(rows[m["shot"]], cn)] if m["shot"] in rows else [np.nan, np.nan] for m in M])
        missing = [m["shot"] for m in M if m["shot"] not in rows]
        xy = NE - NE[0]
        have = np.array([m["shot"] in rows for m in M]); xy[~have] = np.nan     # no VO row -> not evaluated / not drawn
        e_raw = np.linalg.norm(xy - gps, axis=1)
        th = V.fit_rot(xy[k0:k1 + 1] - xy[k0], gps[k0:k1 + 1] - gps[k0]); va = xy @ V.rot2(th).T
        e_al = np.linalg.norm(va - gps, axis=1)
        step = np.linalg.norm(np.diff(xy, axis=0) - np.diff(gps, axis=0), axis=1)
        kl = int(np.where(have)[0][-1]); rms = lambda e: float(np.sqrt(np.nanmean(e ** 2)))
        allr = list(rows.values()); ok = [r for r in allr if r["vo_ok"] == "1"]
        air = [r for r in allr if r["h_m"] and float(r["h_m"]) > 3]
        anc = [r for r in allr if r["anchor_locked"] == "1"]
        summ = dict(variant=f"J{tag}_cam{cam}", n_rows=len(allr), n_ok=len(ok), n_fail_air=sum(r["vo_ok"] != "1" for r in air),
                    missing_shots=missing,
                    ms_median=float(np.median([float(r["proc_ms"]) for r in allr])), ms_max=float(max(float(r["proc_ms"]) for r in allr)),
                    anchor_shot=int(anc[0]["shot"]) if anc else None, anchor_deg=float(anc[0]["anchor_deg"]) if anc else None,
                    align_rot_deg=round(math.degrees(th), 2),
                    step_err_rms_m=round(rms(step[cr[1:]]), 2), last_shot=M[kl]["shot"],
                    rmse_raw_m=round(rms(e_raw), 2), end_raw_m=round(float(e_raw[kl]), 2), max_raw_m=round(float(np.nanmax(e_raw)), 2),
                    rmse_m=round(rms(e_al), 2), end_m=round(float(e_al[kl]), 2), max_m=round(float(np.nanmax(e_al)), 2),
                    cruise_start_raw_m=round(float(e_raw[k0]), 2))
        print(summ)
        hd = np.array([f(rows[m["shot"]], "heading_deg") if m["shot"] in rows else np.nan for m in M])
        out[summ["variant"]] = dict(summ=summ, raw=xy, err_raw=e_raw, vo=va, err=e_al, step_err=np.r_[0, step], head=hd)
pickle.dump(out, open(os.path.join(HERE, "onboard.pkl"), "wb"))
