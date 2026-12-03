"""Stage 1: frame-to-frame similarity transforms in NORMALIZED ground coords
(unit altitude, nadir assumption), per camera, using a lens model per camera.
Features cached per frame; two-pass matching (ratio test -> RANSAC -> guided
re-match around the predicted position -> RANSAC refine)."""
import cv2, numpy as np, glob, os, json
from concurrent.futures import ProcessPoolExecutor

B = r"C:\Claude-Code\Jetson_drone\gpsless_VO_run1\gpsless_VO_image\photo_obtained"
FLIGHTS = {"F1_50m": "20261121_091510_photo_dualcam_camboth",
           "F2_60m": "20261121_093557_photo_dualcam_camboth"}
W, H = 1280, 720
C = np.array([W / 2, H / 2])
CAM = {0: dict(model="equidist", f=533.0, max_theta_deg=68.0),   # 166 deg fisheye
       1: dict(model="pinhole", f=1005.0, max_theta_deg=90.0)}   # 77 deg

def make_mask(cam):
    m = np.full((H, W), 255, np.uint8)
    if cam == 0:            # landing-gear legs visible in cam0
        m[430:, 220:380] = 0
        m[430:, 920:1070] = 0
    return m


def normalize(p, cam):
    d = p - C
    r = np.linalg.norm(d, axis=1)
    cfg = CAM[cam]
    if cfg["model"] == "pinhole":
        th = np.arctan(r / cfg["f"]); n = d / cfg["f"]
    else:
        th = r / cfg["f"]; n = d * (np.tan(th) / np.maximum(r, 1e-9))[:, None]
    # local pixel->normalized stretch factor (for per-point tolerance)
    if cfg["model"] == "pinhole":
        jac = np.full(len(r), 1 / cfg["f"])
    else:
        jac = 1 / (cfg["f"] * np.cos(th) ** 2)
    keep = th < np.radians(cfg["max_theta_deg"])
    return n, jac, keep


def feats(args):
    path, cam = args
    g = cv2.imread(path, 0)
    g = cv2.createCLAHE(2.0, (8, 8)).apply(g)
    sift = cv2.SIFT_create(nfeatures=6000, contrastThreshold=0.02)
    k, d = sift.detectAndCompute(g, make_mask(cam))
    if not k:
        return None
    p = np.float32([x.pt for x in k])
    n, jac, keep = normalize(p, cam)
    d = d[keep]
    d = np.sqrt(d / (d.sum(1, keepdims=True) + 1e-7)).astype(np.float32)  # RootSIFT
    return dict(n=n[keep].astype(np.float32), jac=jac[keep], d=d)


def ransac(a, b, thr):
    return cv2.estimateAffinePartial2D(a, b, method=cv2.RANSAC, ransacReprojThreshold=thr,
                                       confidence=0.999, maxIters=10000)


def pair(args):
    A, Bf, cam = args
    out = dict(n_matches=0, n_inliers=0, ok=False)
    if A is None or Bf is None or len(A["n"]) < 8 or len(Bf["n"]) < 8:
        return out
    f = CAM[cam]["f"]
    bf = cv2.BFMatcher(cv2.NORM_L2)
    m12 = bf.knnMatch(A["d"], Bf["d"], k=2)
    m21 = bf.match(Bf["d"], A["d"])
    back = {m.queryIdx: m.trainIdx for m in m21}
    good = [x[0] for x in m12 if len(x) == 2 and x[0].distance < 0.8 * x[1].distance
            and back.get(x[0].trainIdx) == x[0].queryIdx]
    if len(good) < 8:
        out["n_matches"] = len(good); return out
    ia = np.array([g.queryIdx for g in good]); ib = np.array([g.trainIdx for g in good])
    thr = 4.0 / f
    M, inl = ransac(A["n"][ia], Bf["n"][ib], thr)
    if M is None or inl.sum() < 8:
        out["n_matches"] = len(good); return out
    # guided re-match: predict where every A point lands, accept best descriptor
    # among B points within a radius (per-point tolerance from lens stretch)
    pred = A["n"] @ M[:, :2].T + M[:, 2]
    rad = 12.0 * A["jac"] * max(1.0, np.sqrt(abs(np.linalg.det(M[:, :2]))))
    from scipy.spatial import cKDTree
    tree = cKDTree(Bf["n"])
    ga, gb = [], []
    if True:
        for i in range(len(A["n"])):
            cand = np.array(tree.query_ball_point(pred[i], rad[i]), dtype=int)
            if len(cand) == 0: continue
            dd = np.linalg.norm(Bf["d"][cand] - A["d"][i], axis=1)
            o = np.argsort(dd)
            if dd[o[0]] > 0.55: continue
            if len(o) > 1 and dd[o[0]] > 0.9 * dd[o[1]]: continue
            ga.append(i); gb.append(cand[o[0]])
    if len(ga) >= len(good) * 0.5 and len(ga) >= 8:
        ga, gb = np.array(ga), np.array(gb)
        M2, inl2 = ransac(A["n"][ga], Bf["n"][gb], thr)
        if M2 is not None and inl2.sum() >= inl.sum():
            M, inl, nm = M2, inl2, len(ga)
        else:
            nm = len(good)
    else:
        nm = len(good)
    ni = int(inl.sum())
    s = float(np.sqrt(abs(np.linalg.det(M[:, :2]))))
    ok = (ni >= 20 or (ni >= 12 and ni / nm >= 0.3)) and 0.6 < s < 1.7
    out.update(n_matches=int(nm), n_inliers=ni, M=M.tolist(), ok=bool(ok))
    return out


def frames_for(folder, cam):
    fs = glob.glob(os.path.join(B, folder, f"*_cam{cam}.png"))
    return sorted(fs, key=lambda f: int(os.path.basename(f).split("_")[2]))


if __name__ == "__main__":
    res = {}
    with ProcessPoolExecutor(6) as ex:
        for fl, folder in FLIGHTS.items():
            for cam in (0, 1):
                fs = frames_for(folder, cam)
                F = list(ex.map(feats, [(f, cam) for f in fs], chunksize=2))
                jobs = [(F[i], F[i + 1], cam) for i in range(len(fs) - 1)]
                r = list(ex.map(pair, jobs, chunksize=2))
                key = f"{fl}_cam{cam}"
                res[key] = dict(frames=[os.path.basename(f) for f in fs], pairs=r)
                nok = sum(x["ok"] for x in r)
                print(key, len(fs), "frames", nok, "/", len(r), "pairs ok", flush=True)
    json.dump(res, open("pairs.json", "w"))
