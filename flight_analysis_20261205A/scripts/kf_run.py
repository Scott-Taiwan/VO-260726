"""Keyframe VO (kf_vo.KeyframeVO) on the 20261205A cam1 or cam0 photos, evaluated exactly like approaches A/B/C.

Causal replay: one frame at a time, altitude = Pixhawk relative altitude from the file name, no GPS input.
Alignment: one rotation fitted on the first straight cruise leg only (same window as vo_methods.py).
usage: python kf_run.py [f_px] [tilt_sigma_deg|none] [tag]      writes kf_<tag>.pkl
env:   KF_CAM=0          cam0 (166 deg equidistant fisheye, hard-mounted, landing-gear mask) instead of cam1
       KF_THETA=55       cam0 usable field half-angle (deg)
       KF_ATT=1          cam0: tilt prior toward gravity from the Pixhawk roll/pitch (mount yaw from approach B)
                         instead of toward nadir
       KF_TILT=ax,ay     cam0 mount tilt (deg, rotation vector in camera x/y), from kf_cam0_tilt.py
       KF_MOUNT=deg      cam0 mount yaw override (default: approach B's fitted value)
       KF_PP=dx,dy       cam0 principal-point offset (px) instead of / besides a mount tilt
       KF_MAX_REF_AGE=n  no keyframe older than n frames (n=30: loop closure off)
"""
import os, sys, math, pickle, time
import numpy as np, cv2
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..")))          # gpsless_VO_image/ (kf_vo.py)
from kf_vo import KeyframeVO  # noqa: E402
import vo_methods as V  # noqa: E402

CAM = int(os.environ.get("KF_CAM", "1")); ATT = os.environ.get("KF_ATT") == "1"
PH = f"C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/photo_obtained/20261205A_result/cam{CAM}"
MASK0 = "C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/flight_analysis_20261129/scripts/mask_cam0.png"
f = float(sys.argv[1]) if len(sys.argv) > 1 else 1211.0
tilt = None if len(sys.argv) > 2 and sys.argv[2] == "none" else (float(sys.argv[2]) if len(sys.argv) > 2 else 8.0)
tag = sys.argv[3] if len(sys.argv) > 3 else "cam1"

T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
M, gps, alt = T["meta0" if CAM == 0 else "meta"], T["gps"], T["alt"]; k0, k1 = T["k_c0"], T["k_al"]; n = len(M)
age = int(os.environ["KF_MAX_REF_AGE"]) if os.environ.get("KF_MAX_REF_AGE") else None
if CAM == 0:
    PP = [float(x) for x in os.environ.get("KF_PP", "0,0").split(",")]
    vo = KeyframeVO(f_px=f, tilt_sigma_deg=tilt, max_ref_age=age, lens="equidist", cxy=(639.5 + PP[0], 359.5 + PP[1]),
                    max_theta_deg=float(os.environ.get("KF_THETA", "55")), mask=cv2.imread(MASK0, 0))
    mount = math.radians(float(os.environ["KF_MOUNT"])) if os.environ.get("KF_MOUNT") else T["res"]["B_cam0"]["mount"]
else:
    vo = KeyframeVO(f_px=f, tilt_sigma_deg=tilt, max_ref_age=age)


TILT = [float(x) for x in os.environ.get("KF_TILT", "0,0").split(",")]


def down_cam(m, tilt=None):
    """world down in camera coordinates for the hard-mounted cam0 (same chain as vo_methods.ground, model B),
    with an optional mount tilt (camera rotated by rotvec (ax, ay, 0) deg relative to the nominal mount)."""
    ax, ay = TILT if tilt is None else tilt
    Rt = Rotation.from_rotvec(np.radians([ax, ay, 0.0])).as_matrix()
    Mf = V.zyx(V.SIGN * m["roll"], V.SIGN * m["pitch"], m["yaw"]) @ V.R_BC @ V.Rz(mount) @ Rt
    return Mf[2, :]



frames, t0 = [], time.perf_counter()
for k, m in enumerate(M):
    g = cv2.imread(os.path.join(PH, m["file"]), cv2.IMREAD_GRAYSCALE)
    r = vo.update(g, m["alt"], t=(m["time"] - M[0]["time"]).total_seconds(), down_cam=down_cam(m) if CAM == 0 and ATT else None)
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
dstep = np.diff(vb, axis=0) - np.diff(gps, axis=0); step = np.linalg.norm(dstep, axis=1)
a_, b_ = xy[k0:k1 + 1] - xy[k0], gps[k0:k1 + 1] - gps[k0]
k_sc = float(np.linalg.norm(b_[-1]) / np.linalg.norm(a_[-1]))
summ = dict(variant=f"KF_{tag}", cam=CAM, att_prior=ATT, mount_tilt_deg=TILT, pp_px=PP if CAM == 0 else None, mount_yaw_deg=round(math.degrees(mount), 1) if CAM == 0 else None, f_px=f, tilt_sigma_deg=tilt, fail=int((~ok).sum()), wall_s=round(wall, 1),
            ms_median=round(float(np.median([r["ms"] for r in frames])), 0),
            step_err_rms_m=round(float(np.sqrt(np.mean(step[cr[1:]] ** 2))), 2),
            rmse_m=round(float(np.sqrt(np.mean(e ** 2))), 2), max_m=round(float(e.max()), 2), end_m=round(float(e[-1]), 2),
            end_pct=round(100 * float(e[-1]) / T["cum_g"][-1], 2), cruise_rmse_m=round(float(np.sqrt(np.mean(e[cr] ** 2))), 2),
            legcal_scale=round(k_sc, 3), best_rmse_m=round(float(np.sqrt(np.mean(eb ** 2))), 2),
            loop_frames=int(sum(1 for r in frames if r["oldest_ref_age"] and r["oldest_ref_age"] > 30)))
print(summ)
pickle.dump(dict(summ=summ, vo=v, err=e, step_err=np.r_[0, step], frames=frames),
            open(os.path.join(HERE, f"kf_{tag}.pkl"), "wb"))
