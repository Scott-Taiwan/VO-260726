"""Lens models for 20261209A (shared by vo_pairs.py and vo_methods.py).

cam0  166 deg fisheye, equidistant, f 610 px (20261205A/B leg-1 value), principal point = image centre.
      Any principal-point / mount-tilt error is handled by approach B2 (climb calibration) in vo_methods.py.
cam1  77 deg, ChArUco calibration calib_cam1_used.json (pinhole + 5-term distortion, f 1179 px, rms 0.31 px).
"""
import json, numpy as np, cv2

PH = "C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/photo_obtained/20261209A_result"
W, H = 1280, 720; C = np.array([W / 2, H / 2])
F0, MAXTH0 = 610.0, 68.0
_cal = json.load(open(f"{PH}/calib_cam1_used.json"))
K1, D1 = np.array(_cal["K"]), np.array(_cal["D"]); F1 = float(K1[0, 0])
F = {0: F0, 1: F1}


def normalize(p, cam):
    """pixels -> normalised image plane (x/z, y/z), jacobian (1/px, approx) and validity mask."""
    p = np.asarray(p, np.float64)
    if cam == 1:
        n = cv2.undistortPoints(p.reshape(-1, 1, 2), K1, D1).reshape(-1, 2)
        return n, np.full(len(n), 1 / F1), np.ones(len(n), bool)
    d = p - C; r = np.linalg.norm(d, axis=1); th = r / F0
    n = d * (np.tan(np.minimum(th, 1.5)) / np.maximum(r, 1e-9))[:, None]
    return n, 1 / (F0 * np.cos(np.minimum(th, 1.5)) ** 2), th < np.radians(MAXTH0)


def rays(pix, cam):
    n, _, _ = normalize(pix, cam); return np.c_[n, np.ones(len(n))]
