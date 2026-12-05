"""
kf_vo.py — causal (real-time) keyframe visual odometry for a downward-looking gimbal camera.

Algorithm (after the ChatGPT 2026-11-29 analysis, made strictly causal for live use):
  * SIFT on a down-scaled frame; descriptors matched (FLANN, Lowe 0.75) against stored
    keyframes whose ground footprint should overlap the predicted position — OLDEST first,
    so when the drone comes back over earlier ground it re-anchors to old keyframes
    (implicit loop closure) — plus the most recent frame. Up to `max_refs` references used.
  * Each keyframe keeps its feature points projected to the ground plane (camera rays ×
    Pixhawk relative altitude). For the current frame a homography-RANSAC (on normalized
    rays) keeps ground-consistent matches, then the full camera pose — 3-axis rotation
    (gimbal residual tilt + yaw) and horizontal position — is solved by minimizing the
    reprojection error of those ground points (robust soft-L1).
  * Tilt handling (`tilt_sigma_deg`): None = free 3-axis rotation (unstable with a narrow lens:
    tilt and translation are nearly indistinguishable); >0 = prior pulling the optical axis to
    nadir (gimbal); 0 = gimbal assumed perfect, only yaw + position are solved.
  * Lens: `lens="pinhole"` (default) or `lens="equidist"` (fisheye, r = f*theta) with `max_theta_deg`
    limiting features to the usable field; for the fisheye, residuals and the RANSAC threshold are in
    fisheye pixel units (theta*u), not in the tangent plane where edge points would be over-weighted.
  * Optional gravity prior: update(..., down_cam=(x, y, z)) gives the world 'down' direction in camera
    coordinates (from Pixhawk roll/pitch for a hard-mounted camera); the tilt prior then pulls toward it
    instead of toward nadir.
  * Output frame: X = right, Y = forward (up in the first image), origin = take-off point.
    Use `local_to_enu()` with the compass heading at take-off to get East/North.

Usage (per frame, in capture order):
    vo = KeyframeVO(f_px=1211)
    r = vo.update(gray_image, rel_alt_m, t_seconds)      # -> dict (see update())
"""
import math
import time

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

R_EARTH = 6378137.0


def local_to_enu(x, y, heading_deg):
    """VO local (x right, y forward of the first image) -> (east, north).
    heading_deg = true compass heading of the first image's 'up' direction (deg clockwise from North)."""
    a = math.radians(heading_deg)
    return x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a)


def enu_to_latlon(e, n, lat0, lon0):
    lat = lat0 + math.degrees(n / R_EARTH)
    lon = lon0 + math.degrees(e / (R_EARTH * math.cos(math.radians(lat0))))
    return lat, lon


class KeyframeVO:
    def __init__(self, f_px, size=(1280, 720), cxy=None, work_scale=0.7, n_features=2500, contrast=0.012,
                 kf_every=10, max_refs=3, max_tries=6, min_inliers=12, min_hull_px2=10000.0,
                 ransac_px=4.8, start_alt=3.0, ground_alt=1.0, tilt_sigma_deg=None,
                 max_speed=20.0, hacc0=1.5, mask=None, max_ref_age=None, lens="pinhole", max_theta_deg=None):
        W, H = size
        self.lens = lens
        self.max_theta = math.radians(max_theta_deg) if max_theta_deg else (math.pi / 2 * 0.95 if lens != "pinhole" else None)
        self.f = float(f_px); self.W, self.H = W, H
        self.c = np.array(cxy if cxy is not None else ((W - 1) / 2, (H - 1) / 2), float)
        self.ws = work_scale; self.wsize = (int(round(W * work_scale)), int(round(H * work_scale)))
        self.sift = cv2.SIFT_create(n_features, contrastThreshold=contrast)
        if mask is None:
            mask = np.zeros(self.wsize[::-1], np.uint8); mask[4:-4, 4:-4] = 255
        elif mask.shape[:2] != self.wsize[::-1]:
            mask = cv2.resize(mask, self.wsize, interpolation=cv2.INTER_NEAREST)
        self.mask = mask
        self.kf_every, self.max_refs, self.max_tries = kf_every, max_refs, max_tries
        self.min_inliers, self.min_hull = min_inliers, min_hull_px2
        self.thr = ransac_px / self.f
        self.start_alt, self.ground_alt = start_alt, ground_alt
        self.tilt_sigma = None if tilt_sigma_deg is None else math.radians(tilt_sigma_deg)
        self.max_speed, self.hacc0 = max_speed, hacc0
        self.max_ref_age = max_ref_age            # frames; None = any age (loop closure on)
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self):
        self.R = np.eye(3); self.pos = np.zeros(2); self.vel = np.zeros(2)
        self.refs, self.last = [], None
        self.started = False; self.frame = 0; self.n_ok = 0; self.t_prev = None
        self.hacc = self.hacc0; self.fail_run = 0

    def rays(self, p):
        if self.lens == "pinhole":
            q = (p - self.c) / self.f
        else:                                                    # equidistant fisheye: theta = r / f
            d = p - self.c; r = np.linalg.norm(d, axis=1); th = r / self.f
            q = d * (np.tan(th) / np.maximum(r, 1e-9))[:, None]
        return np.column_stack((q, np.ones(len(q))))

    @staticmethod
    def _eq(xyz):
        """camera-frame directions -> equidistant normalized coords theta*u (= fisheye pixel offset / f)."""
        rho = np.hypot(xyz[:, 0], xyz[:, 1]); th = np.arctan2(rho, xyz[:, 2])
        return xyz[:, :2] * (th / np.maximum(rho, 1e-12))[:, None]

    def _features(self, gray):
        im = cv2.resize(gray, self.wsize, interpolation=cv2.INTER_AREA)
        kp, ds = self.sift.detectAndCompute(im, self.mask)
        if ds is None or len(kp) < self.min_inliers:
            return None, None
        pts = np.float32([k.pt for k in kp]) / self.ws
        if self.lens != "pinhole":
            keep = np.linalg.norm(pts - self.c, axis=1) < self.f * self.max_theta
            pts, ds = pts[keep], ds[keep]
            if len(pts) < self.min_inliers:
                return None, None
        return pts, ds

    def _record(self, pts, ds, h):
        world = self.rays(pts) @ self.R.T
        ground = world[:, :2] / world[:, 2, None] * h + self.pos
        flt = cv2.FlannBasedMatcher(dict(algorithm=1, trees=3), dict(checks=40))
        flt.add([ds]); flt.train()
        return dict(frame=self.frame, flt=flt, pts=pts, ground=ground, pos=self.pos.copy(), h=h, hacc=self.hacc)

    def _candidates(self, pred, h):
        """keyframes whose footprint should overlap the predicted position, oldest first; then the last frame."""
        out = []
        for r in self.refs:
            if self.max_ref_age is not None and self.frame - r["frame"] > self.max_ref_age:
                continue
            if self.lens == "pinhole":
                reach = 0.8 * min(r["h"], h) * self.H / self.f        # ~ footprint short side
            else:
                reach = 0.8 * min(r["h"], h) * 2 * math.tan(min(self.H / 2 / self.f, self.max_theta))
            if np.linalg.norm(r["pos"] - pred) < reach and 0.55 < h / r["h"] < 1.8:
                out.append(r)
                if len(out) >= self.max_tries: break
        if self.last is not None and all(r is not self.last for r in out):
            out.append(self.last)
        return out

    # ------------------------------------------------------------------ main
    def update(self, gray, h, t=None, down_cam=None):
        """gray: full-res grayscale frame; h: Pixhawk relative altitude (m); t: timestamp (s).
        Returns dict: status, ok, x, y (m, local frame), yaw_deg, tilt_deg, n_points, refs, oldest_ref_age,
        hacc, vx, vy, ms (compute time).
        down_cam: optional world-down unit vector in camera coordinates (gravity prior for the tilt)."""
        dn = None if down_cam is None else np.asarray(down_cam, float) / np.linalg.norm(down_cam)
        t0 = time.perf_counter(); self.frame += 1
        t = self.frame if t is None else t
        dt = 1.0 if self.t_prev is None else max(t - self.t_prev, 1e-3)
        self.t_prev = t
        res = dict(status="", ok=False, refs=[], oldest_ref_age=0, n_points=0)

        if not self.started:
            if h < self.start_alt:
                return self._out(res, "WAIT_ALT", t0)
            pts, ds = self._features(gray)
            if pts is None:
                return self._out(res, "WAIT_FEAT", t0)
            self.started = True
            if dn is not None:                                   # start with the camera tilted as the attitude says
                self.R = Rotation.align_vectors([[0.0, 0.0, 1.0]], [dn])[0].as_matrix()
            self.last = self._record(pts, ds, h); self.refs.append(self.last); self.n_ok = 1
            return self._out(res, "INIT", t0, ok=True)
        if h < self.ground_alt:
            self.vel[:] = 0
            return self._out(res, "ON_GROUND", t0)

        pts, ds = self._features(gray)
        pred = self.pos + self.vel * dt
        cand_g, cand_v, used = [], [], []
        if pts is not None:
            for ref in self._candidates(pred, h):
                m = [a for a, b in ref["flt"].knnMatch(ds, k=2) if a.distance < 0.75 * b.distance]
                if len(m) < self.min_inliers: continue
                idx = [x.trainIdx for x in m]; q = [x.queryIdx for x in m]
                u, v = self.rays(ref["pts"][idx]), self.rays(pts[q])
                if self.lens == "pinhole":
                    Hm, inl = cv2.findHomography(u[:, :2], v[:, :2], cv2.RANSAC, self.thr)
                    if Hm is None: continue
                    ok = inl.ravel().astype(bool)
                else:                    # loose RANSAC in the tangent plane, then the real test in fisheye pixels
                    Hm, inl = cv2.findHomography(u[:, :2], v[:, :2], cv2.RANSAC, 3 * self.thr / math.cos(self.max_theta) ** 2)
                    if Hm is None: continue
                    pu = cv2.perspectiveTransform(u[:, None, :2].astype(np.float64), Hm)[:, 0]
                    ok = inl.ravel().astype(bool) & (np.linalg.norm(
                        self._eq(np.column_stack((pu, np.ones(len(pu))))) - self._eq(v), axis=1) < self.thr)
                if ok.sum() < self.min_inliers: continue
                if cv2.contourArea(cv2.convexHull(pts[np.array(q)[ok]])) < self.min_hull: continue
                cand_g.append(ref["ground"][idx][ok]); cand_v.append(v[ok]); used.append(ref)
                if len(used) >= self.max_refs: break

        if not used:
            return self._fail(res, "FAIL(no match)", pred, dt, t0)

        g = np.concatenate(cand_g); v = np.concatenate(cand_v); R0 = self.R
        yaw_only = self.tilt_sigma == 0.0                        # gimbal holds nadir: solve yaw + position only
        w_tilt = None if (self.tilt_sigma is None or yaw_only) else 0.003 * math.sqrt(len(g)) / self.tilt_sigma
        expand = (lambda z: np.r_[0.0, 0.0, z]) if yaw_only else (lambda z: z)

        fish = self.lens != "pinhole"
        v_eq = self._eq(v) if fish else None

        def residual(z):
            x = expand(z)
            Rm = Rotation.from_rotvec(x[:3]).as_matrix() @ R0
            xyz = np.column_stack((g - x[3:], np.full(len(g), h))) @ Rm
            if fish:
                r = (self._eq(xyz) - v_eq).ravel()
            else:
                r = (xyz[:, :2] / xyz[:, 2, None] - v[:, :2]).ravel()
            if w_tilt is not None:
                if dn is None:
                    r = np.r_[r, w_tilt * Rm[0, 2], w_tilt * Rm[1, 2]]      # optical axis -> nadir (gimbal)
                else:
                    r = np.r_[r, w_tilt * (Rm[2, 0] - dn[0]), w_tilt * (Rm[2, 1] - dn[1])]   # gravity from attitude
            return r

        n_data = 2 * len(g)

        def loss(zz):              # soft-L1 on image residuals, plain quadratic on the tilt prior (not down-weighted)
            out = np.empty((3, zz.size)); d = zz[:n_data]; s = np.sqrt(1 + d)
            out[0, :n_data] = 2 * (s - 1); out[1, :n_data] = 1 / s; out[2, :n_data] = -1 / (2 * s ** 3)
            out[0, n_data:] = zz[n_data:]; out[1, n_data:] = 1.0; out[2, n_data:] = 0.0
            return out

        z0 = np.r_[0.0, pred] if yaw_only else np.r_[0.0, 0.0, 0.0, pred]
        x = expand(least_squares(residual, z0, loss=loss, f_scale=0.003).x)
        new_pos = x[3:]
        if np.linalg.norm(new_pos - self.pos) > self.max_speed * dt:
            return self._fail(res, "FAIL(jump)", pred, dt, t0)

        self.R = Rotation.from_rotvec(x[:3]).as_matrix() @ R0
        self.vel = (new_pos - self.pos) / dt; self.pos = new_pos; self.fail_run = 0; self.n_ok += 1
        step = float(np.linalg.norm(self.vel) * dt)
        # accuracy: inherit from the most accurate reference used (old keyframe = loop closure) + growth
        self.hacc = min(r["hacc"] for r in used) + 0.3 + 0.04 * step
        self.last = self._record(pts, ds, h)
        if self.n_ok % self.kf_every == 0:
            self.refs.append(self.last)
        res.update(refs=[r["frame"] for r in used], oldest_ref_age=self.frame - min(r["frame"] for r in used),
                   n_points=int(len(g)))
        return self._out(res, "OK", t0, ok=True)

    def _fail(self, res, status, pred, dt, t0):
        self.fail_run += 1
        if self.fail_run <= 3:                       # short gap: dead-reckon with last velocity
            self.pos = pred
        else:
            self.vel[:] = 0
        self.hacc += 3.0
        return self._out(res, status, t0)

    def _out(self, res, status, t0, ok=False):
        z = self.R[:, 2]
        yaw = math.degrees(math.atan2(self.R[1, 0], self.R[0, 0]))
        res.update(status=status, ok=ok, x=float(self.pos[0]), y=float(-self.pos[1]),
                   vx=float(self.vel[0]), vy=float(-self.vel[1]), yaw_deg=-yaw,
                   tilt_deg=math.degrees(math.acos(max(-1.0, min(1.0, z[2])))), hacc=float(self.hacc),
                   ms=round(1000 * (time.perf_counter() - t0), 1))
        return res
