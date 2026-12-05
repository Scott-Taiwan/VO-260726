"""Calibrate the cam0 mount tilt from the vertical take-off climb, without GPS.

Assumption: during the climb (shot 59 -> start of cruise, 7 m -> 50 m) the drone moves straight up, so the
keyframe-VO horizontal displacement should be zero. A camera tilt error alpha shows up as a drift of
h * tan(alpha) while climbing. Gauss-Newton on (ax, ay) = mount-tilt rotation vector (deg), using
finite differences of climb-only keyframe runs.
usage: python kf_cam0_tilt.py [f_px] [tilt_sigma_deg]
env:   KF_MODE=pp   fit a principal-point offset (px) instead of a mount tilt;  KF_MOUNT=deg  mount yaw override
"""
import os, sys, pickle
import numpy as np, cv2
os.environ.setdefault("KF_CAM", "0"); os.environ.setdefault("KF_ATT", "1")
sys.argv = sys.argv[:3]
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..")))
from kf_vo import KeyframeVO  # noqa: E402
import vo_methods as V  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

f = float(sys.argv[1]) if len(sys.argv) > 1 else 610.0
sig = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
PH = "C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/photo_obtained/20261205A_result/cam0"
MASK0 = "C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/flight_analysis_20261129/scripts/mask_cam0.png"
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb")); M = T["meta0"]; k0 = T["k_c0"]
import math
mount = math.radians(float(os.environ["KF_MOUNT"])) if os.environ.get("KF_MOUNT") else T["res"]["B_cam0"]["mount"]
PPMODE = os.environ.get("KF_MODE") == "pp"; STEP = 5.0 if PPMODE else 1.0; mask = cv2.imread(MASK0, 0)
sh = np.array([m["shot"] for m in M]); ka = int(np.where(sh == 59)[0][0])
imgs = [cv2.imread(os.path.join(PH, m["file"]), cv2.IMREAD_GRAYSCALE) for m in M[:k0 + 1]]


def down(m, t):
    Rt = Rotation.from_rotvec(np.radians([t[0], t[1], 0.0])).as_matrix()
    return (V.zyx(V.SIGN * m["roll"], V.SIGN * m["pitch"], m["yaw"]) @ V.R_BC @ V.Rz(mount) @ Rt)[2, :]


def climb(t):
    c = (639.5 + t[0], 359.5 + t[1]) if PPMODE else None
    vo = KeyframeVO(f_px=f, tilt_sigma_deg=sig, lens="equidist", max_theta_deg=55, mask=mask, cxy=c)
    xy = []
    for k, m in enumerate(M[:k0 + 1]):
        r = vo.update(imgs[k], m["alt"], t=(m["time"] - M[0]["time"]).total_seconds(), down_cam=down(m, (0, 0) if PPMODE else t))
        xy.append((r["x"], r["y"]))
    xy = np.array(xy); return xy[k0] - xy[ka]


t = np.zeros(2)
for it in range(4):
    d = climb(t); print(f"iter {it}: {'pp px' if PPMODE else 'tilt deg'} ({t[0]:+.2f}, {t[1]:+.2f}) -> climb drift ({d[0]:+.2f}, {d[1]:+.2f}) m", flush=True)
    if np.linalg.norm(d) < 0.15: break
    J = np.column_stack([(climb(t + STEP * e) - d) / STEP for e in np.eye(2)])
    t = t - np.linalg.solve(J, d)
print("PP" if PPMODE else "TILT", f"{t[0]:.2f},{t[1]:.2f}")
