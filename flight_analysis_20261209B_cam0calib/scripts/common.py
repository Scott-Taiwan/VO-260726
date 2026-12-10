"""Shared evaluation. Geometry functions come unchanged from flight_analysis_20261209B/scripts/vo_methods.py."""
import os, sys, math, pickle
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import lens
sys.path.append(os.path.join(lens.ROOT, "flight_analysis_20261209B", "scripts"))
import vo_methods as V


def old_pairs(flight):
    """pairs.pkl of the first report (written with numpy 2)"""
    import numpy.core.multiarray as m, numpy.core.numeric as n
    sys.modules.update({"numpy._core": np.core, "numpy._core.multiarray": m, "numpy._core.numeric": n})
    return pickle.load(open(f"{lens.ROOT}/flight_analysis_20261209{flight}/scripts/pairs.pkl", "rb"))


class Flight:
    """Everything that does not depend on the VO method: metadata, GPS track, cruise/climb/alignment windows."""
    def __init__(s, frames, cam=0):
        s.M = M = V.load_meta(cam, frames); s.n = len(M)
        la, lo = M[0]["lat"], M[0]["lon"]; k = math.radians(1) * V.R_E
        s.gps = np.array([[(m["lon"] - lo) * k * math.cos(math.radians(la)), (m["lat"] - la) * k] for m in M])
        s.cum = np.r_[0, np.cumsum(np.linalg.norm(np.diff(s.gps, axis=0), axis=1))]
        s.alt = np.array([m["alt"] for m in M]); s.h = np.maximum(s.alt + V.CAM_H, 0.3)
        s.cruise = s.alt > 45; s.k0 = int(np.argmax(s.alt > 45)); s.kcl = int(np.argmax(s.alt > 7))
        ks = int(np.searchsorted(s.cum, s.cum[s.k0] + 10)); d0 = s.gps[ks] - s.gps[s.k0]; d0 /= np.linalg.norm(d0)
        ka = ks
        while ka + 5 < s.n:
            d = s.gps[ka + 5] - s.gps[ka]
            if np.linalg.norm(d) > 2 and d @ d0 < math.cos(math.radians(30)) * np.linalg.norm(d): break
            ka += 1
        s.ka = ka + 2
        ic = np.where(s.cruise)[0]; ic = ic[ic >= s.k0]
        poly = cv2.approxPolyDP(s.gps[ic].astype(np.float32).reshape(-1, 1, 2), 4.0, False).reshape(-1, 2)
        co = [int(ic[np.argmin(np.linalg.norm(s.gps[ic] - c, axis=1))]) for c in poly]
        s.legs = [(a, b) for a, b in zip(co[:-1], co[1:]) if s.cum[b] - s.cum[a] > 8]
        s.t = np.array([(m["time"] - M[0]["time"]).total_seconds() for m in M])

    def align(s, xy): return V.fit_rot(xy[s.k0:s.ka + 1] - xy[s.k0], s.gps[s.k0:s.ka + 1] - s.gps[s.k0])

    def cal_mount(s, pairs, mt, mount, tilt, cam=0):
        sgn = None
        for _ in range(8):
            xy, fail = V.chain_proj(pairs, mt, s.h, cam, "B", mount, tilt); th = s.align(xy)
            if sgn is None:
                sgn = -np.sign(s.align(V.chain_proj(pairs, mt, s.h, cam, "B", mount + .1, tilt)[0]) - th)
            if abs(th) < 1e-4: break
            mount += sgn * th
        return mount, xy, fail

    def drift(s, pairs, mt, mount, tilt, cam=0):
        P, _ = V.chain_proj(pairs[:s.k0], mt[:s.k0 + 1], s.h[:s.k0 + 1], cam, "B", mount, tilt); return P[s.k0] - P[s.kcl]

    def cal_tilt(s, pairs, mt, mount, tilt, cam=0):
        t = np.array(tilt, float)
        for _ in range(6):
            d = s.drift(pairs, mt, mount, t, cam)
            if np.linalg.norm(d) < .05: break
            J = np.column_stack([(s.drift(pairs, mt, mount, t + .5 * e, cam) - d) / .5 for e in np.eye(2)])
            t = t - np.linalg.lstsq(J, d, rcond=None)[0]
        return t

    def score(s, name, xy, fail=None, **extra):
        th = s.align(xy); vo = xy @ V.rot2(th).T; e = np.linalg.norm(vo - s.gps, axis=1)
        vb = xy @ V.rot2(V.fit_rot(xy, s.gps)).T
        fail = np.zeros(s.n, bool) if fail is None else fail
        sg = np.linalg.norm(np.diff(s.gps, axis=0), axis=1); sv = np.linalg.norm(np.diff(vo, axis=0), axis=1)
        ok = ~fail[1:] & s.cruise[1:]; mv = ok & (sg > 1)
        st = np.linalg.norm(np.diff(vo, axis=0) - np.diff(s.gps, axis=0), axis=1)
        legs = []
        for a, b in s.legs:
            dv, dg = vo[b] - vo[a], s.gps[b] - s.gps[a]
            legs.append((np.linalg.norm(dv) / np.linalg.norm(dg), -math.degrees(V.fit_rot(dg[None], dv[None]))))
        r = dict(name=name, vo=vo, err=e, step=np.r_[0, st], legs=legs, fail=int(fail.sum()), rmse=float(np.sqrt(np.mean(e ** 2))),
                 max=float(e.max()), end=float(e[-1]), end_pct=100 * float(e[-1]) / s.cum[-1], start=float(e[s.k0]),
                 scale=float(np.median(sv[mv] / sg[mv])), step_rms=float(np.sqrt(np.mean(st[ok] ** 2))),
                 best=float(np.sqrt(np.mean(np.sum((vb - s.gps) ** 2, 1)))), **extra)
        print(f"{name:14s} rmse {r['rmse']:5.2f} max {r['max']:5.2f} end {r['end']:5.2f} start {r['start']:4.2f} scale {r['scale']:.3f} "
              f"step {r['step_rms']:.2f} best {r['best']:.2f} fail {r['fail']} | " + " ".join(f"x{a:.2f}/{b:+.1f}" for a, b in legs)
              + (f" tilt {np.round(extra['tilt'],2)}" if 'tilt' in extra else ''), flush=True)
        return r


def image_heading(pairs, M, h, tilt, mount, cam=0):
    """compass-sense heading change (deg) from consecutive photos, AFTER levelling both photos with roll/pitch and the
    mount tilt, so that tilt cannot leak into the rotation (the first report used the un-levelled photos)."""
    out = np.zeros(len(M))
    for k in range(1, len(M)):
        out[k] = out[k - 1]; p = pairs[k - 1]
        if not p["ok"]: continue
        a, oa = V.ground(p["pa"], cam, dict(M[k - 1], yaw=0), h[k - 1], "B", mount, tilt)
        b, ob = V.ground(p["pb"], cam, dict(M[k], yaw=0), h[k], "B", mount, tilt); o = oa & ob; a, b = a[o], b[o]
        keep = np.ones(len(a), bool)
        for _ in range(4):
            A, B = a - a[keep].mean(0), b - b[keep].mean(0); th = V.fit_rot(A[keep], B[keep])
            r = np.linalg.norm(A @ V.rot2(th).T - B, axis=1); keep = r < 3 * 1.4826 * np.median(r[keep]) + .02
        out[k] += math.degrees(th)        # (E,N): ground turns CCW = heading turns CW
    return out
