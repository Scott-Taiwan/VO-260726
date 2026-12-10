"""Keyframe VO (kf_vo.KeyframeVO, unchanged) on cam0 with the calibrated fisheye model calib_cam0.json.
Causal, no GPS input: altitude + roll/pitch from the Pixhawk, heading from the images only.
usage: kf_cam0.py <sigma_deg|none> <max_ref_age|none> <tilt_x,tilt_y> <tag>"""
import sys, cv2
from common import *
sys.path.append(lens.ROOT)
from kf_vo import KeyframeVO
cv2.setNumThreads(1)


class CalibratedFisheyeVO(KeyframeVO):
    """rays from K, D of the calibration; pixel mask and angle limit as in the pair VO"""
    def rays(self, p): return lens.rays(p, 0)


def run(sigma, age, tilt, tag, n_features=4000):
    fs = sorted([x for x in os.listdir(f"{lens.PH}/cam0") if x.endswith(".png") and "_cam0_" in x], key=lambda f: int(f.split("_")[2]))
    f = Flight(fs); M = f.M
    mask = cv2.imread(f"{lens.ROOT}/flight_analysis_20261209B/scripts/mask_cam0.png", 0)
    vo = CalibratedFisheyeVO(f_px=607.4 if lens.MODE == "new" else 610.0, cxy=(lens.K0[0, 2], lens.K0[1, 2]), mask=mask, lens="equidist", max_theta_deg=lens.MAXTH,
                             tilt_sigma_deg=sigma, max_ref_age=age, n_features=n_features, ransac_px=3.0)
    T = V.Rtilt(tilt); fr = []
    for k, m in enumerate(M):
        Mf = V.zyx(m["roll"], m["pitch"], m["yaw"]) @ V.R_BC @ T
        fr.append(vo.update(cv2.imread(f"{lens.PH}/cam0/{m['file']}", 0), m["alt"], t=f.t[k], down_cam=Mf[2]))
    xy = np.array([[r["x"], r["y"]] for r in fr]); fail = np.array([not r["ok"] for r in fr])
    yaw = np.array([r["yaw_deg"] for r in fr]); ks = int(np.argmax(~fail))
    sc = f.score(tag, xy, fail, tilt=np.array(tilt)); print(tag, "npts median", np.median([r["n_points"] for r in fr]),
        "climb drift", np.round(xy[f.k0] - xy[f.kcl], 2), "tilt-vs-nadir", np.round(np.median([r["tilt_deg"] for r in fr]), 1), "ms", np.median([r["ms"] for r in fr]), flush=True)
    pickle.dump(dict(score=sc, xy=xy, fail=fail, frames=fr, head=M[ks]["yaw"] - (yaw - yaw[ks])), open(f"{HERE}/kf_{tag}_{lens.FLIGHT}.pkl", "wb"))


if __name__ == "__main__":
    n = lambda s, t: None if s == "none" else t(s)
    if len(sys.argv) > 5: lens.MODE = sys.argv[5]; lens.K0 = lens.K0 if lens.MODE == "new" else np.array([[610, 0, 640], [0, 610, 360], [0, 0, 1.]])
    run(n(sys.argv[1], float), n(sys.argv[2], int), [float(x) for x in sys.argv[3].split(",")], sys.argv[4])
