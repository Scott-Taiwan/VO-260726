"""Onboard (Jetson, live during the flight) cam1 VO from photo_capture_dualcam_GPS_ATT_VO.py -> vo_log.csv.

Onboard method = per-pair, calibrated lens, body attitude (tilt=body), compass heading, mount yaw 0 -> like
approach B without the leg-1 mount-yaw calibration. Its cumulative N/E starts at shot 1 (drone still on the
ground being carried), so it is re-zeroed at the first analysed shot. Evaluated two ways:
  raw     : exactly the N/E the Jetson produced (what would go to the Pixhawk), re-zeroed only
  aligned : one rotation fitted on leg 1, same as every other variant
Writes onboard.pkl."""
import os, csv, pickle, math
import numpy as np
import vo_methods as V
from lens import PH

HERE = os.path.dirname(os.path.abspath(__file__))
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb")); M, gps, alt = T["meta"], T["gps"], T["alt"]
k0, k1 = T["k_c0"], T["k_al"]
rows = {int(r["shot"]): r for r in csv.DictReader(open(f"{PH}/vo_log.csv", encoding="utf-8-sig")) if r["cam"] == "1"}
f = lambda r, k: float(r[k]) if r[k] != "" else np.nan
NE = np.array([[f(rows[m["shot"]], "vo_cum_east_m"), f(rows[m["shot"]], "vo_cum_north_m")] for m in M])
NE = np.where(np.isnan(NE), np.nan, NE)
for k in range(len(NE)):                           # leading empties (before the first fix) -> first valid value
    if np.isnan(NE[k]).any():
        NE[k] = NE[k - 1] if k else NE[~np.isnan(NE).any(1)][0]
xy = NE - NE[0]
e_raw = np.linalg.norm(xy - gps, axis=1)
th = V.fit_rot(xy[k0:k1 + 1] - xy[k0], gps[k0:k1 + 1] - gps[k0]); va = xy @ V.rot2(th).T
e_al = np.linalg.norm(va - gps, axis=1)
cr = alt > 45
step = np.linalg.norm(np.diff(va, axis=0) - np.diff(gps, axis=0), axis=1)
allr = list(rows.values()); ok = [r for r in allr if r["vo_ok"] == "1"]
air = [r for r in allr if r["h_m"] and float(r["h_m"]) > 3]
summ = dict(variant="J_cam1", n_rows=len(allr), n_ok=len(ok), n_fail_air=sum(r["vo_ok"] != "1" for r in air),
            ms_median=float(np.median([float(r["proc_ms"]) for r in allr])), ms_max=float(max(float(r["proc_ms"]) for r in allr)),
            align_rot_deg=round(math.degrees(th), 2),
            step_err_rms_m=round(float(np.sqrt(np.mean(step[cr[1:]] ** 2))), 2),
            rmse_raw_m=round(float(np.sqrt(np.mean(e_raw ** 2))), 2), end_raw_m=round(float(e_raw[-1]), 2), max_raw_m=round(float(e_raw.max()), 2),
            rmse_m=round(float(np.sqrt(np.mean(e_al ** 2))), 2), end_m=round(float(e_al[-1]), 2), max_m=round(float(e_al.max()), 2),
            cruise_start_raw_m=round(float(e_raw[k0]), 2))
print(summ)
pickle.dump(dict(summ=summ, raw=xy, err_raw=e_raw, vo=va, err=e_al, step_err=np.r_[0, step]), open(os.path.join(HERE, "onboard.pkl"), "wb"))
