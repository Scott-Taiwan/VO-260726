"""Cross-camera timing check: cam1 frame k vs cam0 frames k-2..k+2 (same 'shot' = same intended instant).

Both images are projected to the ground (cam0: body attitude, cam1: body+gimbal); the same ground point X gives
c1 - c0 = g0 - g1. With simultaneous exposures c1 - c0 ~ 0. A non-zero offset along the flight direction,
divided by the ground speed, is cam1's real capture-time error relative to cam0.
Writes cross_cam.pkl.
"""
import os, pickle, numpy as np, cv2
from concurrent.futures import ProcessPoolExecutor
import vo_pairs as P
import vo_methods as V

HERE = os.path.dirname(os.path.abspath(__file__))


def match(args):
    f0, f1 = args
    A, B = P.feats((f0, 0)), P.feats((f1, 1))
    if A is None or B is None:
        return None
    bf = cv2.BFMatcher(cv2.NORM_L2)
    back = {m.queryIdx: m.trainIdx for m in bf.match(B["d"], A["d"])}
    good = [x[0] for x in bf.knnMatch(A["d"], B["d"], k=2) if len(x) == 2 and x[0].distance < 0.85 * x[1].distance
            and back.get(x[0].trainIdx) == x[0].queryIdx]
    if len(good) < 10:
        return None
    pa = A["p"][[g.queryIdx for g in good]]; pb = B["p"][[g.trainIdx for g in good]]
    a = V.rays(pa, 0)[:, :2].astype(np.float32); b = V.rays(pb, 1)[:, :2].astype(np.float32)
    M, inl = cv2.estimateAffinePartial2D(a, b, method=cv2.RANSAC, ransacReprojThreshold=4 / 1211, maxIters=10000)
    if M is None or inl.sum() < 10:
        return None
    s = inl.ravel().astype(bool)
    return dict(pa=pa[s], pb=pb[s], n=int(s.sum()))


if __name__ == "__main__":
    T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
    R = pickle.load(open(os.path.join(HERE, "pairs.pkl"), "rb"))
    f0 = [os.path.join(P.B, "cam0", f) for f in R["cam0"]["frames"]]
    f1 = [os.path.join(P.B, "cam1", f) for f in R["cam1"]["frames"]]
    n = len(f0); ks = [k for k in range(n) if T["alt"][k] > 45]
    jobs = [(k, d) for k in ks for d in (0,)]
    with ProcessPoolExecutor(6) as ex:
        out = list(ex.map(match, [(f0[k + d], f1[k]) for k, d in jobs], chunksize=2))
    pickle.dump(dict(jobs=jobs, res=out), open(os.path.join(HERE, "cross_cam.pkl"), "wb"))
    print("done", sum(o is not None for o in out), "/", len(out))
