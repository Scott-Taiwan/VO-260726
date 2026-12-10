"""Stage 1: frame-to-frame matches with the calibrated lens (matcher = flight_analysis_20261209B/scripts/vo_pairs.py, unchanged)."""
import os, sys, glob, pickle
HERE = os.path.dirname(os.path.abspath(__file__))
import lens
sys.path.append(os.path.join(lens.ROOT, "flight_analysis_20261209B", "scripts"))
import vo_pairs as VP
from concurrent.futures import ProcessPoolExecutor
def frames(cam): return sorted(glob.glob(f"{lens.PH}/cam{cam}/*_cam{cam}_*.png"), key=lambda f: int(os.path.basename(f).split("_")[2]))
if __name__ == "__main__":
    import cv2; cv2.setNumThreads(1)
    res = {}
    for cam in [int(c) for c in os.environ.get("CAMS", "0,1").split(",")]:
        fs = frames(cam)
        with ProcessPoolExecutor(3) as ex:
            F = list(ex.map(VP.feats, [(f, cam) for f in fs], chunksize=2))
            r = list(ex.map(VP.pair, [(F[i], F[i + 1], cam) for i in range(len(fs) - 1)], chunksize=2))
        res[f"cam{cam}"] = dict(frames=[os.path.basename(f) for f in fs], pairs=r)
        print(cam, len(fs), sum(x["ok"] for x in r), flush=True)
    pickle.dump(res, open(f"{HERE}/pairs_{lens.FLIGHT}.pkl", "wb"))
