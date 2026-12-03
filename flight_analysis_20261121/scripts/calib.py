import cv2, numpy as np, glob, os
from scipy.optimize import least_squares
B = r"C:\Claude-Code\Jetson_drone\gpsless_VO_run1\gpsless_VO_image\photo_obtained"
W, H = 1280, 720
c = np.array([W / 2, H / 2])
mask0 = np.full((H, W), 255, np.uint8); mask0[440:, 225:375] = 0; mask0[440:, 925:1065] = 0
sift = cv2.SIFT_create(8000)
F1 = 1005.0
allp0, allp1 = [], []
jobs = [("20261121_091510_photo_dualcam_camboth", s) for s in range(56, 164, 3)] + \
       [("20261121_093557_photo_dualcam_camboth", s) for s in range(56, 184, 3)]
for d, shot in jobs:
    g = glob.glob(os.path.join(B, d, f"*_{shot}_cam0.png"))
    if not g or not os.path.exists(g[0].replace("cam0", "cam1")):
        continue
    g0 = cv2.imread(g[0], 0)
    g1 = cv2.resize(cv2.imread(g[0].replace("cam0", "cam1"), 0), None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
    k0, d0 = sift.detectAndCompute(g0, mask0); k1, d1 = sift.detectAndCompute(g1, None)
    if d0 is None or d1 is None: continue
    m = cv2.BFMatcher().knnMatch(d1, d0, k=2)
    good = [a for a, b in m if a.distance < 0.8 * b.distance]
    if len(good) < 12: continue
    p1 = np.float32([k1[a.queryIdx].pt for a in good]) * 2
    p0 = np.float32([k0[a.trainIdx].pt for a in good])
    Hm, inl = cv2.findHomography(p1, p0, cv2.RANSAC, 10)
    if Hm is None or inl.sum() < 10: continue
    inl = inl.ravel() > 0
    print(d[:15], shot, len(good), inl.sum())
    allp0.append(p0[inl]); allp1.append(p1[inl])
P0 = np.vstack(allp0); P1 = np.vstack(allp1)
np.savez("xcam_pts.npz", P0=P0, P1=P1)
n1 = (P1 - c) / F1

def model(p, kind, n1=n1):
    f0, ang, tx, ty, cx, cy = p[:6]
    R = np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]])
    v = n1 @ R.T + [tx, ty]
    rt = np.linalg.norm(v, axis=1); th = np.arctan(rt)
    if kind == 'equidist': r = f0 * th
    elif kind == 'equisolid': r = 2 * f0 * np.sin(th / 2)
    elif kind == 'stereo': r = 2 * f0 * np.tan(th / 2)
    elif kind == 'pinhole': r = f0 * rt
    elif kind == 'poly': r = f0 * th * (1 + p[6] * th ** 2 + p[7] * th ** 4)
    return np.c_[np.full(len(v), cx), np.full(len(v), cy)] + v * (r / np.maximum(rt, 1e-9))[:, None]

for kind in ['pinhole', 'equidist', 'equisolid', 'stereo', 'poly']:
    x0 = [550, 0, 0, 0, 640, 360] + ([0, 0] if kind == 'poly' else [])
    res = least_squares(lambda p: (model(p, kind) - P0).ravel(), x0, loss='huber', f_scale=3)
    e = np.linalg.norm(model(res.x, kind) - P0, axis=1)
    print(kind, np.round(res.x, 4), 'median err px', np.median(e).round(2), 'n', len(e),
          'max r0', np.linalg.norm(P0 - c, axis=1).max().round(0))
