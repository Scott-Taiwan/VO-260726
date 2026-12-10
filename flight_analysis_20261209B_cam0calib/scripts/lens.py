"""Lens models (shadows flight_analysis_20261209B/scripts/lens.py when its functions are imported).
MODE "new": cam0 = calibrated fisheye calib_cam0.json (2026-12-10).   MODE "old": the f 610 px estimate of the first report.
"""
import os, json, numpy as np, cv2
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
MODE = "new"
FLIGHT = os.environ.get("VO_FLIGHT", "B")
PH = f"{ROOT}/photo_obtained/20261209{FLIGHT}_result"
W, H = 1280, 720; C = np.array([W / 2, H / 2])
_c0 = json.load(open(f"{ROOT}/calib_cam0.json")); _c1 = json.load(open(f"{ROOT}/calib_cam1.json"))
assert _c0["model"] == "fisheye"
K0, D0 = np.array(_c0["K"], float), np.array(_c0["D"], float).reshape(4, 1)
K1, D1 = np.array(_c1["K"], float), np.array(_c1["D"], float)
MAXTH = 66.0                                       # widest off-axis angle covered by the calibration photos
F = {0: 610.0, 1: float(K1[0, 0])}


def normalize(p, cam):
    """pixels -> (x/z, y/z), jacobian (1/px, approx), validity mask"""
    p = np.asarray(p, np.float64).reshape(-1, 2)
    if cam == 1:
        n = cv2.undistortPoints(p.reshape(-1, 1, 2), K1, D1).reshape(-1, 2)
        return n, np.full(len(n), 1 / F[1]), np.ones(len(n), bool)
    if MODE == "old":
        d = p - C; r = np.linalg.norm(d, axis=1); th = r / 610.0; mx = 68.0
        n = d * (np.tan(np.minimum(th, 1.5)) / np.maximum(r, 1e-9))[:, None]
    else:
        n = cv2.fisheye.undistortPoints(p.reshape(-1, 1, 2), K0, D0).reshape(-1, 2)
        th = np.arctan(np.linalg.norm(n, axis=1)); mx = MAXTH
    return n, 1 / (F[0] * np.cos(np.minimum(th, 1.5)) ** 2), th < np.radians(mx)


def rays(pix, cam):
    n, _, _ = normalize(pix, cam); return np.c_[n, np.ones(len(n))]
