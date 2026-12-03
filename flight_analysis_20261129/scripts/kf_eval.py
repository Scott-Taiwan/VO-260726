"""Evaluate kf_<tag>.json runs, GPS lost from take-off.
 - origin fixed at the take-off point (Home), no position correction afterwards
 - one constant heading (stand-in for the Pixhawk compass at take-off): rotation fitted on GPS of shots 65-95
   (rotation only; no scale, no translation). Sensitivity to compass error is reported separately.
 - focal-length calibration factor k: 20 s net-displacement VO/GPS ratio, first half (shot <= 145) only.
usage: python kf_eval.py tag [tag ...]
"""
import json, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
R_EARTH = 6378137.0
HALF_SHOT = 145


def load(tag):
    J = json.load(open(os.path.join(HERE, f"kf_{tag}.json")))
    F = J["frames"]; shots = np.array([r["shot"] for r in F])
    lat0, lon0 = F[0]["lat"], F[0]["lon"]
    G = np.array([(r["lon"] - lon0) * math.radians(1) * R_EARTH * math.cos(math.radians(lat0)) + 1j * (r["lat"] - lat0) * math.radians(1) * R_EARTH for r in F])
    V = np.array([r["x"] + 1j * r["y"] for r in F])
    return J, F, shots, G, V


def k_factor(V, G, shots, lo=None, hi=None, w=20):
    m_rng = np.ones(len(shots), bool)
    if lo is not None: m_rng &= shots >= lo
    if hi is not None: m_rng &= shots <= hi
    idx = np.where(m_rng)[0]; idx = idx[idx + w < len(shots)]; idx = idx[m_rng[idx + w]]
    dg = np.abs(G[idx + w] - G[idx]); dv = np.abs(V[idx + w] - V[idx]); m = dg > 0.5 * w
    return float(np.median(dv[m] / dg[m]))


def heading_rot(V, G, shots, lo=65, hi=95):
    m = (shots >= lo) & (shots <= hi)
    a = V[m]; b = G[m]
    z = np.vdot(a, b); return z / abs(z)          # unit complex: rotation only, origin fixed


def evaluate(V, G, shots, rot, k=1.0):
    E = rot * V / k; e = np.abs(E - G)
    sec = lambda lo, hi: e[(shots >= lo) & (shots <= hi)]
    return dict(rmse=float(np.sqrt(np.mean(e ** 2))), max=float(e.max()), end=float(e[-1]),
                rmse_2nd=float(np.sqrt(np.mean(sec(HALF_SHOT + 1, 999) ** 2))),
                rmse_cruise=float(np.sqrt(np.mean(sec(65, 204) ** 2)))), E, e


if __name__ == "__main__":
    for tag in sys.argv[1:]:
        J, F, shots, G, V = load(tag)
        k1 = k_factor(V, G, shots, hi=HALF_SHOT); k2 = k_factor(V, G, shots, lo=HALF_SHOT + 1)
        rot = heading_rot(V / k1, G, shots)
        raw, _, _ = evaluate(V, G, shots, heading_rot(V, G, shots))
        cal, _, _ = evaluate(V, G, shots, rot, k1)
        fails = sum(r["status"].startswith("FAIL") for r in F)
        ms = np.array([r["ms"] for r in F if r["ms"] > 0])
        print(f"[{tag}] f={J['f_px']:.0f} tilt_prior={J['tilt_sigma_deg']} fails={fails} "
              f"k(1st half)={k1:.3f} k(2nd half)={k2:.3f} -> f_cal={J['f_px'] * k1:.0f} px | ms median {np.median(ms):.0f} p95 {np.percentile(ms, 95):.0f}")
        print(f"     uncalibrated: RMSE {raw['rmse']:6.2f}  cruise {raw['rmse_cruise']:6.2f}  2nd-half {raw['rmse_2nd']:6.2f}  max {raw['max']:6.2f}  end {raw['end']:6.2f}")
        print(f"     calibrated  : RMSE {cal['rmse']:6.2f}  cruise {cal['rmse_cruise']:6.2f}  2nd-half {cal['rmse_2nd']:6.2f}  max {cal['max']:6.2f}  end {cal['end']:6.2f}")
        tilt = np.array([r["tilt_deg"] for r in F if r["ok"]])
        print(f"     tilt median {np.median(tilt):.1f} deg, p95 {np.percentile(tilt, 95):.1f}, max {tilt.max():.1f}")
