"""Stage 1 (20261205A): frame-to-frame matches per camera.

Same matcher as flight_analysis_20261129 (CLAHE + RootSIFT, mutual ratio test,
RANSAC similarity in lens-normalised coords, guided re-match, refine), but the
inlier PIXEL correspondences are kept too, so stage 2 can re-project them to the
ground with any attitude model (A: nadir, B: body attitude, C: body+gimbal).
Writes pairs.pkl next to this script.
"""
import cv2, numpy as np, glob, os, pickle
from concurrent.futures import ProcessPoolExecutor
from scipy.spatial import cKDTree

B = "C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/photo_obtained/20261205A_result"
HERE = os.path.dirname(os.path.abspath(__file__))
MASKS = "C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/flight_analysis_20261129/scripts"
W, H = 1280, 720
C = np.array([W / 2, H / 2])
CAM = {0: dict(model="equidist", f=533.0, max_theta_deg=68.0),   # 166 deg fisheye, hard-mounted
       1: dict(model="pinhole", f=1005.0, max_theta_deg=90.0)}   # 77 deg, on the gimbal


def normalize(p, cam):
    d = p - C
    r = np.linalg.norm(d, axis=1)
    cfg = CAM[cam]
    if cfg["model"] == "pinhole":
        th = np.arctan(r / cfg["f"]); n = d / cfg["f"]; jac = np.full(len(r), 1 / cfg["f"])
    else:
        th = r / cfg["f"]; n = d * (np.tan(th) / np.maximum(r, 1e-9))[:, None]; jac = 1 / (cfg["f"] * np.cos(th) ** 2)
    return n, jac, th < np.radians(cfg["max_theta_deg"])


def feats(args):
    path, cam = args
    g = cv2.createCLAHE(2.0, (8, 8)).apply(cv2.imread(path, 0))
    mask = cv2.imread(os.path.join(MASKS, f"mask_cam{cam}.png"), 0)
    k, d = cv2.SIFT_create(nfeatures=6000, contrastThreshold=0.02).detectAndCompute(g, mask)
    if not k:
        return None
    p = np.float32([x.pt for x in k])
    n, jac, keep = normalize(p, cam)
    d = d[keep]; d = np.sqrt(d / (d.sum(1, keepdims=True) + 1e-7)).astype(np.float32)
    return dict(p=p[keep], n=n[keep].astype(np.float32), jac=jac[keep], d=d)


def ransac(a, b, thr):
    return cv2.estimateAffinePartial2D(a, b, method=cv2.RANSAC, ransacReprojThreshold=thr, confidence=0.999, maxIters=10000)


def pair(args):
    A, Bf, cam = args
    out = dict(n_matches=0, n_inliers=0, ok=False)
    if A is None or Bf is None or len(A["n"]) < 8 or len(Bf["n"]) < 8:
        return out
    thr = 4.0 / CAM[cam]["f"]
    bf = cv2.BFMatcher(cv2.NORM_L2)
    back = {m.queryIdx: m.trainIdx for m in bf.match(Bf["d"], A["d"])}
    good = [x[0] for x in bf.knnMatch(A["d"], Bf["d"], k=2) if len(x) == 2 and x[0].distance < 0.8 * x[1].distance
            and back.get(x[0].trainIdx) == x[0].queryIdx]
    out["n_matches"] = len(good)
    if len(good) < 8:
        return out
    ia = np.array([g.queryIdx for g in good]); ib = np.array([g.trainIdx for g in good])
    M, inl = ransac(A["n"][ia], Bf["n"][ib], thr)
    if M is None or inl.sum() < 8:
        return out
    pred = A["n"] @ M[:, :2].T + M[:, 2]
    rad = 12.0 * A["jac"] * max(1.0, np.sqrt(abs(np.linalg.det(M[:, :2]))))
    tree = cKDTree(Bf["n"]); ga, gb = [], []
    for i in range(len(A["n"])):
        cand = np.array(tree.query_ball_point(pred[i], rad[i]), dtype=int)
        if len(cand) == 0: continue
        dd = np.linalg.norm(Bf["d"][cand] - A["d"][i], axis=1); o = np.argsort(dd)
        if dd[o[0]] > 0.55 or (len(o) > 1 and dd[o[0]] > 0.9 * dd[o[1]]): continue
        ga.append(i); gb.append(cand[o[0]])
    nm = len(good)
    if len(ga) >= len(good) * 0.5 and len(ga) >= 8:
        ga, gb = np.array(ga), np.array(gb)
        M2, inl2 = ransac(A["n"][ga], Bf["n"][gb], thr)
        if M2 is not None and inl2.sum() >= inl.sum():
            M, inl, nm, ia, ib = M2, inl2, len(ga), ga, gb
    sel = inl.ravel().astype(bool)
    ni = int(sel.sum()); s = float(np.sqrt(abs(np.linalg.det(M[:, :2]))))
    ok = (ni >= 20 or (ni >= 12 and ni / nm >= 0.3)) and 0.6 < s < 1.7
    out.update(n_matches=int(nm), n_inliers=ni, M=M, ok=bool(ok),
               pa=A["p"][ia[sel]].astype(np.float32), pb=Bf["p"][ib[sel]].astype(np.float32))
    return out


def frames(cam):
    fs = glob.glob(os.path.join(B, f"cam{cam}", f"*_cam{cam}_*.png"))
    return sorted(fs, key=lambda f: int(os.path.basename(f).split("_")[2]))


if __name__ == "__main__":
    res = {}
    with ProcessPoolExecutor(6) as ex:
        for cam in (0, 1):
            fs = frames(cam)
            F = list(ex.map(feats, [(f, cam) for f in fs], chunksize=2))
            r = list(ex.map(pair, [(F[i], F[i + 1], cam) for i in range(len(fs) - 1)], chunksize=2))
            res[f"cam{cam}"] = dict(frames=[os.path.basename(f) for f in fs], pairs=r)
            print(f"cam{cam}", len(fs), "frames", sum(x["ok"] for x in r), "/", len(r), "pairs ok", flush=True)
    pickle.dump(res, open(os.path.join(HERE, "pairs.pkl"), "wb"))
