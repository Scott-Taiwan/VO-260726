"""Lens models for 20261213B (shared by vo_pairs.py and vo_methods.py).

cam0  166 deg fisheye, CALIBRATED (calib_cam0_used.json, OpenCV fisheye, f 603 px, principal point (667, 416),
      rms 0.30 px) - the same file the Jetson used live. Valid up to 66 deg off-axis (calibration coverage).
cam1  77 deg, ChArUco calibration calib_cam1_used.json (pinhole + 5-term distortion, f 1179 px, rms 0.31 px).
"""
import json, os, numpy as np, cv2

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
PH = f"{ROOT}/photo_obtained/20261213B"
W, H = 1280, 720
_c0 = json.load(open(f"{PH}/cam0/calib_cam0_used.json")); _c1 = json.load(open(f"{PH}/cam1/calib_cam1_used.json"))
assert _c0["model"] == "fisheye"
K0, D0 = np.array(_c0["K"], float), np.array(_c0["D"], float).reshape(4, 1)
K1, D1 = np.array(_c1["K"], float), np.array(_c1["D"], float)
F0, F1 = float(K0[0, 0]), float(K1[0, 0])
MAXTH = 66.0
F = {0: F0, 1: F1}


def normalize(p, cam):
    """pixels -> normalised image plane (x/z, y/z), jacobian (1/px, approx) and validity mask."""
    p = np.asarray(p, np.float64).reshape(-1, 2)
    if cam == 1:
        n = cv2.undistortPoints(p.reshape(-1, 1, 2), K1, D1).reshape(-1, 2)
        return n, np.full(len(n), 1 / F1), np.ones(len(n), bool)
    n = cv2.fisheye.undistortPoints(p.reshape(-1, 1, 2), K0, D0).reshape(-1, 2)
    th = np.arctan(np.linalg.norm(n, axis=1))
    return n, 1 / (F0 * np.cos(np.minimum(th, 1.5)) ** 2), th < np.radians(MAXTH)


def rays(pix, cam):
    n, _, _ = normalize(pix, cam); return np.c_[n, np.ones(len(n))]
