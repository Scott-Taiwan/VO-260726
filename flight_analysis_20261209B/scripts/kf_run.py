"""Keyframe VO (kf_vo.KeyframeVO) on the 20261209B cam1 photos (77 deg, hard-mounted), evaluated like vo_methods.py.

Only RECENT keyframes may be referenced (max_ref_age = 30 frames -> loop closure off: when the drone flies back
over earlier ground it does NOT re-anchor to old keyframes). Causal replay, one frame at a time, altitude = Pixhawk
relative altitude, no GPS input, no gimbal data.
Lens: every frame is undistorted with the ChArUco calibration (K, D) and fed as a pinhole camera (f 1179 px,
calibrated principal point); the black undistortion border is masked.
Tilt prior: toward gravity from the Pixhawk roll/pitch (camera = body x mount yaw x mount tilt from approach B2),
or toward nadir with KF_NADIR=1 (the 12/05 gimbal setting).
Alignment: one rotation fitted on the first straight cruise leg only (same window as vo_methods.py).
usage: python kf_run.py [tilt_sigma_deg] [tag]          writes kf_<tag>.pkl
env:   KF_NADIR=1        tilt prior toward nadir instead of the Pixhawk attitude
       KF_MAX_REF_AGE=n  default 30 (recent keyframes only)
"""
import os, sys, math, pickle, time
import numpy as np, cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..")))          # gpsless_VO_image/ (kf_vo.py)
from kf_vo import KeyframeVO  # noqa: E402
import vo_methods as V  # noqa: E402
from lens import PH, K1, D1  # noqa: E402

sig = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
tag = sys.argv[2] if len(sys.argv) > 2 else "cam1"
NADIR = os.environ.get("KF_NADIR") == "1"
AGE = int(os.environ.get("KF_MAX_REF_AGE", "30"))

T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
M, gps, alt = T["meta"], T["gps"], T["alt"]; k0, k1 = T["k_c0"], T["k_al"]
mount, TILT = T["res"]["B2_cam1"]["mount"], T["res"]["B2_cam1"]["tilt"]
f, cx, cy = float(K1[0, 0]), float(K1[0, 2]), float(K1[1, 2])
mask = cv2.erode(cv2.undistort(np.full((720, 1280), 255, np.uint8), K1, D1, None, K1), np.ones((17, 17), np.uint8))
mask[mask < 255] = 0
vo = KeyframeVO(f_px=f, cxy=(cx, cy), tilt_sigma_deg=sig, max_ref_age=AGE, mask=mask)


def down_cam(m):
    """world down in camera coordinates: same chain as vo_methods.ground (model B2) for the hard-mounted cam1."""
    Mf = V.zyx(V.SIGN * m["roll"], V.SIGN * m["pitch"], m["yaw"]) @ V.R_BC @ V.Rz(mount) @ V.Rtilt(TILT)
    return Mf[2, :]


frames, t0 = [], time.perf_counter()
for k, m in enumerate(M):
    g = cv2.undistort(cv2.imread(os.path.join(PH, "cam1", m["file"]), cv2.IMREAD_GRAYSCALE), K1, D1, None, K1)
    r = vo.update(g, m["alt"], t=(m["time"] - M[0]["time"]).total_seconds(), down_cam=None if NADIR else down_cam(m))
    frames.append(r)
    if k % 20 == 0:
        print(f"{m['shot']:3d} {r['status']:12s} refs={r['refs']} age={r['oldest_ref_age']} pts={r['n_points']}", flush=True)
wall = time.perf_counter() - t0

xy = np.array([[r["x"], r["y"]] for r in frames])
ok = np.array([r["ok"] for r in frames])
th = V.fit_rot(xy[k0:k1 + 1] - xy[k0], gps[k0:k1 + 1] - gps[k0])
v = xy @ V.rot2(th).T; e = np.linalg.norm(v - gps, axis=1)
vb = xy @ V.rot2(V.fit_rot(xy, gps)).T; eb = np.linalg.norm(vb - gps, axis=1)
cr = alt > 45
step = np.linalg.norm(np.diff(vb, axis=0) - np.diff(gps, axis=0), axis=1)
a_, b_ = xy[k0:k1 + 1] - xy[k0], gps[k0:k1 + 1] - gps[k0]
st_v = np.linalg.norm(np.diff(xy, axis=0), axis=1); st_g = np.linalg.norm(np.diff(gps, axis=0), axis=1)
mv = (st_g > 1.0) & cr[1:] & ok[1:]
# VO heading (deg, compass convention): start compass yaw + yaw change solved by the keyframe VO
yaw = np.array([r["yaw_deg"] for r in frames]); kst = int(np.argmax(ok))
head = M[kst]["yaw"] - (yaw - yaw[kst])      # kf_vo yaw_deg is counter-clockwise: verified vs compass 1-s changes
summ = dict(variant=f"KF_{tag}", prior="nadir" if NADIR else "pixhawk", tilt_sigma_deg=sig, max_ref_age=AGE, f_px=round(f, 1),
            fail=int((~ok).sum()), wall_s=round(wall, 1), ms_median=round(float(np.median([r["ms"] for r in frames])), 0),
            scale_vo_over_gps=round(float(np.median(st_v[mv] / st_g[mv])), 3),
            step_err_rms_m=round(float(np.sqrt(np.mean(step[cr[1:]] ** 2))), 2),
            rmse_m=round(float(np.sqrt(np.mean(e ** 2))), 2), max_m=round(float(e.max()), 2), end_m=round(float(e[-1]), 2),
            end_pct=round(100 * float(e[-1]) / T["cum_g"][-1], 2), cruise_rmse_m=round(float(np.sqrt(np.mean(e[cr] ** 2))), 2),
            legcal_scale=round(float(np.linalg.norm(b_[-1]) / np.linalg.norm(a_[-1])), 3),
            best_rmse_m=round(float(np.sqrt(np.mean(eb ** 2))), 2),
            max_ref_age_used=int(max(r["oldest_ref_age"] or 0 for r in frames)))
print(summ)
pickle.dump(dict(summ=summ, vo=v, err=e, step_err=np.r_[0, step], frames=frames, head=head),
            open(os.path.join(HERE, f"kf_{tag}.pkl"), "wb"))
