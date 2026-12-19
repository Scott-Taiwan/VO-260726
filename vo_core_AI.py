#!/usr/bin/env python3
"""
vo_core.py -- copy of vo_imghead.py (2026-12-13) for the new program set vo_cap.py / vo_fc.py; the old
photo_capture_dualcam_GPS_ATT_VO_imghead*.py programs keep using vo_imghead.py, unchanged.

vo_imghead.py -- per-camera live VO core with IMAGE HEADING (no cv2 camera / MAVLink code here, so the
same class runs on the Jetson inside photo_capture_dualcam_GPS_ATT_VO_imghead.py and on a PC in
replay_vo_imghead.py over a recorded flight).

What it does per photo (same matching as photo_capture_dualcam_GPS_ATT_VO.py):
  CLAHE + SIFT, ratio test -> calibrated rays -> projected onto the ground with the Pixhawk ROLL / PITCH
  and the relative altitude -> RANSAC similarity fit between the two ground point sets.

What is new (flight 2026-12-09A analysis, fig8_vo_imghead_zh.png):
  1. HEADING FROM THE IMAGES, NOT THE COMPASS. The rays are projected with the image-integrated heading
     (psi_rel, starts at 0) instead of the compass yaw. The rotation left in the ground fit is the
     heading change between the two photos; psi_rel accumulates it. The old program used the compass
     yaw for every frame, so the compass drift (~6-7 deg after the first leg on 12/09A) went straight
     into every step direction.
  2. MOUNT YAW (--mount-yaw1, default -7 deg for CAM1): camera image-up vs. the nose, inside the camera
     rotation (it matters together with roll/pitch).
  3. ONE ABSOLUTE ANCHOR, NO GPS: psi_rel is relative, so the absolute heading is
         heading = psi_rel + anchor,   anchor = circular mean of (compass - psi_rel)
     over an anchor window: the first --anchor-frames VO steps flown HORIZONTALLY (VO speed >=
     --anchor-min-speed m/s) above --anchor-min-alt metres. Averaging many 1-Hz compass samples cancels their
     +-3 deg noise; after the window the compass is NOT used any more. Until the window is complete the
     running mean of the samples collected so far is used (and before the first one, the current
     compass) -- the cumulative track is always (anchor rotation) x (track in the psi_rel frame), so
     when the anchor settles the whole track is rotated consistently.
  4. FAILED STEP -> COMPASS CHANGE (fail_yaw_bridge, default on; added 2026-12-13): once the anchor window has
     started, a step whose matching fails adds the compass yaw CHANGE between the two photos to psi, so a turn
     during a failed second is not lost for the rest of the flight. Only the change is used, so a constant
     compass offset never enters psi.
  5. FAILED STEP -> MEAN VELOCITY (fail_fill, default on): in flight (>= anchor_min_alt) a failed step moves the
     position by the mean velocity of the last fill_window (3) good steps x its dt, for at most fill_max_s (3) s
     in a row; after that the position is held until VO recovers. No double counting: the next good step is matched against
     THIS photo, so it measures only the following interval.
GPS is never used for the VO; it is only logged next to it for comparison.
"""
import math
from collections import deque

import cv2
import numpy as np


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rot2(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def camera_rotation(roll, pitch, yaw, mount_yaw, gim=None):
    """Camera (image-up = forward, right, down) -> NED, degrees. ArduPilot Rz(yaw) Ry(pitch) Rx(roll),
    then the gimbal (if given) and the camera mount yaw -- same convention as photo_capture_dualcam_GPS_ATT_VO."""
    r = math.radians
    R = _rz(r(yaw)) @ _ry(r(pitch)) @ _rx(r(roll))
    if gim is not None:
        R = R @ _rz(r(gim['yaw'])) @ _ry(r(gim['pitch'])) @ _rx(r(gim['roll']))
    return R @ _rz(r(mount_yaw))


def rays_to_ground(rays, R, h, max_tan):
    """rays (N,3) [x right, y down, 1] -> ground (N,2) (north, east) metres from the nadir, valid mask."""
    x, y = rays[:, 0], rays[:, 1]
    valid = np.hypot(x, y) <= max_tan
    ned = R @ np.vstack([-y, x, np.ones_like(x)])          # body FRD: forward = image-up
    valid &= ned[2] / np.linalg.norm(ned, axis=0) > 0.2    # ray must point clearly down
    with np.errstate(divide='ignore', invalid='ignore'):
        g = (h * ned[:2] / ned[2]).T
    g[~valid] = 0.0
    return g, valid


class ImageHeadingVO:
    """One camera. process() once per photo; returns a dict (see RESULT KEYS at the end of process())."""

    def __init__(self, calib, pixels_to_rays, tilt='body', mount_yaw=-7.0, ground_offset_m=0.3,
                 n_features=2000, max_ray_deg=70.0, min_inliers=20, heading='image',
                 anchor_frames=20, anchor_min_alt=10.0, anchor_min_speed=1.0, fail_yaw_bridge=True,
                 fail_fill=True, fill_window=3, fill_max_s=3.0):
        self.cal, self.p2r = calib, pixels_to_rays
        self.tilt, self.mount_yaw, self.heading = tilt, mount_yaw, heading
        self.ground_offset_m, self.min_inliers = ground_offset_m, min_inliers
        self.max_tan = math.tan(math.radians(max_ray_deg))
        self.anchor_frames, self.anchor_min_alt, self.anchor_min_speed = anchor_frames, anchor_min_alt, anchor_min_speed
        self.clahe = cv2.createCLAHE(2.0, (8, 8))
        self.sift = cv2.SIFT_create(nfeatures=n_features)
        self.bf = cv2.BFMatcher(cv2.NORM_L2)
        self.prev = None
        self.psi = 0.0                     # image-integrated heading change since the first frame, deg
        self.cum_rel = np.zeros(2)         # track in the psi frame (heading = psi), north/east m
        self.cum_compass = np.zeros(2)     # heading='compass' track (old program behaviour, + mount yaw)
        self.anc_s = []                    # anchor samples: compass - psi
        self.anchor_locked = False
        self.fail_yaw_bridge = fail_yaw_bridge   # failed step after the anchor window started: psi += compass change
        self._prev_att = None
        self.yaw_bridged_deg = 0.0         # total heading change taken from the compass on failed steps
        self.n_yaw_bridged = 0
        # failed step -> position moved by the mean velocity of the last good steps (see _fill)
        self.fail_fill, self.fill_max_s = fail_fill, fill_max_s
        # optional plausibility check of a step BEFORE it is accumulated (vo_fc.py, review 20261219b P0-1):
        # step_check(step_ne_m, dt_s, att, prev_att) -> None (accept) or the reason; a rejected step is a failed
        # step (no position, no image rotation: the yaw bridge and the fill take over)
        self.step_check = None
        self._recent = deque(maxlen=fill_window)   # (step_rel, step_cmp, dt) of the last good steps
        self._gap_s = 0.0                  # seconds filled since the last good step
        self._dt, self._prev_h = 1.0, None
        self.n_filled, self.filled_m = 0, 0.0

    # ── take-off: new position origin ──
    def reset_origin(self):
        """Zero the cumulative track (both headings) so the VO position restarts at the CURRENT frame. The image
        heading psi, the anchor samples and the previous frame are kept: only the position origin moves.
        Called at take-off (photo_capture_dualcam_GPS_ATT_VO_imghead.py --origin-reset-alt): a move on the ground
        after the program started (20261213A: carried 16.7 m, VO failed on almost every pair because the camera
        was < 0.7 m above the ground) would otherwise stay in the VO position for the whole flight."""
        self.cum_rel = np.zeros(2)
        self.cum_compass = np.zeros(2)

    # ── anchor ──
    def anchor(self, compass_now):
        if self.anc_s:
            a = np.radians(self.anc_s)
            return math.degrees(math.atan2(np.sin(a).mean(), np.cos(a).mean()))
        return wrap180(compass_now - self.psi)

    def _attitude(self, att, gim, yaw):
        roll, pitch = (0.0, 0.0) if self.tilt == 'none' else (att['roll'], att['pitch'])
        return camera_rotation(roll, pitch, yaw, self.mount_yaw, gim if self.tilt == 'body_gimbal' else None)

    def process(self, gray, rel_alt, att, gim=None, dt=1.0):
        """gray: image; rel_alt: metres above home (None -> fail); att: dict roll/pitch/yaw in degrees;
        dt: seconds since this camera's previous photo (for the anchor-window speed test)."""
        kp, des = self.sift.detectAndCompute(self.clahe.apply(gray), None)
        pts = np.float32([k.pt for k in kp]) if kp else np.zeros((0, 2), np.float32)
        cur = {'pts': pts, 'des': des, 'rays': self.p2r(pts, self.cal) if len(pts) else np.zeros((0, 3)),
               'h': None if rel_alt is None else max(rel_alt + self.ground_offset_m, 0.5), 'att': att, 'gim': gim}
        prev, self.prev = self.prev, cur
        self._prev_att = None if prev is None else prev['att']
        self._dt, self._prev_h = dt, None if prev is None else prev['h']
        out = dict(ok=False, reason='', matches=0, inliers=0)
        if prev is None:
            out['reason'] = 'first frame'
            return self._finish(out, att)
        if cur['h'] is None or prev['h'] is None:
            out['reason'] = 'no relative altitude'
            return self._finish(out, att)
        if att is None or prev['att'] is None:
            out['reason'] = 'no attitude'
            return self._finish(out, att)
        if des is None or prev['des'] is None or len(pts) < 8 or len(prev['pts']) < 8:
            out['reason'] = 'too few features'
            return self._finish(out, att)
        good = [m for m, n in (x for x in self.bf.knnMatch(prev['des'], des, k=2) if len(x) == 2)
                if m.distance < 0.75 * n.distance]
        out['matches'] = len(good)
        if len(good) < self.min_inliers:
            out['reason'] = f'only {len(good)} matches'
            return self._finish(out, att)
        ia = np.array([m.queryIdx for m in good]); ib = np.array([m.trainIdx for m in good])
        # both frames projected with the SAME image heading psi (no compass); roll/pitch from the Pixhawk
        ga, va = rays_to_ground(prev['rays'][ia], self._attitude(prev['att'], prev['gim'], self.psi), prev['h'], self.max_tan)
        gb, vb = rays_to_ground(cur['rays'][ib], self._attitude(att, gim, self.psi), cur['h'], self.max_tan)
        ok = va & vb
        if ok.sum() < self.min_inliers:
            out['reason'] = f'only {int(ok.sum())} usable rays'
            return self._finish(out, att)
        thr = 3.0 * (prev['h'] + cur['h']) / 2 / self.cal['K'][0, 0]          # ~3 px on the ground, in metres
        A, inl = cv2.estimateAffinePartial2D(ga[ok].astype(np.float32), gb[ok].astype(np.float32),
                                             method=cv2.RANSAC, ransacReprojThreshold=thr, maxIters=5000)
        n_inl = 0 if inl is None else int(inl.sum())
        out['inliers'] = n_inl
        if A is None or n_inl < self.min_inliers:
            out['reason'] = f'only {n_inl} RANSAC inliers'
            return self._finish(out, att)
        # g_cur = s R(rot) g_prev + t. The cur frame was projected with the old heading psi; its true heading
        # is psi - rot, i.e. the cur ground points must be turned by -rot. The prev nadir sits at t in the
        # cur frame, so the drone moved -R(-rot) t (north/east, in the psi_prev frame).
        rot = math.degrees(math.atan2(A[1, 0], A[0, 0]))
        scale = math.hypot(A[0, 0], A[1, 0])
        step_rel = -(rot2(-rot) @ A[:, 2].astype(np.float64))
        # old behaviour (compass yaw for both frames) for comparison: the same step rotated by the compass
        # heading relative to psi at the PREVIOUS frame (both frames used psi_prev here)
        step_cmp = rot2(wrap180(prev['att']['yaw'] - self.psi)) @ (-A[:, 2].astype(np.float64))
        if self.step_check is not None:
            anc = self.anchor(att['yaw']) if self.anc_s else wrap180(att['yaw'] - (self.psi - rot))
            why = self.step_check(rot2(anc) @ step_rel, dt, att, prev['att'])
            if why:
                out['reason'] = f'rejected: {why}'
                return self._finish(out, att)
        self.cum_rel += step_rel
        self.cum_compass += step_cmp
        self.psi -= rot
        out.update(ok=True, rot_deg=rot, scale=scale, step_rel=step_rel)
        self._recent.append((step_rel, step_cmp, max(dt, 1e-3)))
        self._gap_s = 0.0
        # anchor window: horizontal flight above anchor_min_alt
        if not self.anchor_locked and cur['h'] >= self.anchor_min_alt and np.linalg.norm(step_rel) >= self.anchor_min_speed * max(dt, 1e-3):
            self.anc_s.append(wrap180(att['yaw'] - self.psi))
            if len(self.anc_s) >= self.anchor_frames:
                self.anchor_locked = True
        return self._finish(out, att)

    def _bridge_yaw(self, out, att):
        """A failed step measures no image rotation, so a turn during that second would be missing from psi for the
        rest of the flight (after the anchor the compass is not used any more). Bridge it with the CHANGE of the
        compass yaw between the two photos -- only the difference: a constant compass offset (12/09, 12/13: ~5 deg
        after the first turn) does not get into psi this way. Only once the anchor window has started: before
        that the heading is the current compass anyway (anchor = compass - psi), so psi errors there cancel."""
        if (not self.fail_yaw_bridge or out.get('ok') or out.get('reason') == 'first frame' or not self.anc_s
                or att is None or self._prev_att is None):
            return
        d = wrap180(att['yaw'] - self._prev_att['yaw'])
        self.psi += d
        self.yaw_bridged_deg += d
        self.n_yaw_bridged += 1
        out['yaw_bridge_deg'] = d

    def _fill(self, out):
        """A failed step leaves no displacement: at 2 m/s every failed second is 2 m missing from the track. Fill it
        with the MEAN velocity of the last fill_window good steps x this step's dt (fixed psi frame, so a heading
        change does not matter). The mean, not the last step or an acceleration extrapolation: single VO steps
        zig-zag by ~1 m sideways from one second to the next (it cancels in the track), and extrapolating from
        the last two steps amplified that into wrong directions (12/13A replay with forced failures).
        Only in flight (previous frame >= anchor_min_alt: on the ground / in the climb the drone hardly moves
        sideways and those steps are not trustworthy), only with >= 2 good steps of history, and only for
        fill_max_s seconds in a row: after that the position is held until VO recovers.
        Known weakness: a failure while braking into a corner is filled at the cruise speed (overshoot ~2-3 m)."""
        if (not self.fail_fill or out.get('ok') or out.get('reason') == 'first frame' or len(self._recent) < 2
                or self._prev_h is None or self._prev_h < self.anchor_min_alt or self._gap_s + self._dt > self.fill_max_s + 1e-6):
            return
        T = sum(x[2] for x in self._recent)
        f_rel = sum(x[0] for x in self._recent) / T * self._dt
        f_cmp = sum(x[1] for x in self._recent) / T * self._dt
        self.cum_rel += f_rel
        self.cum_compass += f_cmp
        self._gap_s += self._dt
        self.n_filled += 1
        self.filled_m += float(np.linalg.norm(f_rel))
        out['fill_rel'] = f_rel

    def _finish(self, out, att):
        self._bridge_yaw(out, att)
        self._fill(out)
        comp = att['yaw'] if att else 0.0
        anc = self.anchor(comp)
        R = rot2(anc)
        out.update(psi_deg=self.psi, anchor_deg=anc, anchor_n=len(self.anc_s), anchor_locked=self.anchor_locked,
                   heading_deg=(self.psi + anc) % 360.0)
        out['cum_ne'] = (R @ self.cum_rel) if self.heading == 'image' else self.cum_compass.copy()
        out['cum_ne_image'] = R @ self.cum_rel
        out['cum_ne_compass'] = self.cum_compass.copy()
        if out.get('ok'):
            out['step_ne'] = R @ out['step_rel']
        if 'fill_rel' in out:
            out['fill_ne'] = R @ out['fill_rel']
        return out
