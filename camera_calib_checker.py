#!/usr/bin/env python3
"""
camera_calib_checker.py -- camera calibration with a PLAIN black/white checkerboard
(camera_calib.py / camera_calib_live.py need a ChArUco board; both are imported, not modified).

Default board: 10 x 7 squares of 25 mm (35 black squares, 250 mm wide) = 9 x 6 inner corners.
Every part of a checkerboard is itself a smaller checkerboard, so a board that is only partly
in view still counts (at least 5 x 4 inner corners) -- needed for the edges of the fisheye.

  python3 camera_calib_checker.py capture --cam 0                      # live window, saves photos
  python3 camera_calib_checker.py calibrate <folder> --model fisheye --label cam0

capture: same window as camera_calib_live.py. SPACE = save now, q / ESC = finish.
The saved PNGs are the raw camera frames. calibrate writes calib_<label>.json + preview images.
"""
import argparse
import glob
import os
import re
import sys
import time
from datetime import datetime

sys.path.insert(0, '/usr/lib/python3/dist-packages')
import cv2  # noqa: E402
import numpy as np  # noqa: E402

import camera_calib as cc  # noqa: E402
import camera_calib_live as L  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
MIN_LONG, MIN_SHORT = 5, 4          # smallest usable piece of the board, in inner corners


class CheckerDetector:
    """gray -> (corners (N, 2), ids (N,)), like camera_calib.Detector. ids index a square grid of
    `long` x `long` corners, so a piece found in either orientation maps to valid board points."""

    def __init__(self, sx, sy, accurate=False):
        self.long, self.short = max(sx, sy) - 1, min(sx, sy) - 1
        self.flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_LARGER
        if accurate:
            self.flags |= cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY

    def object_points(self, square):
        r, c = np.mgrid[0:self.long, 0:self.long]
        return np.column_stack([c.ravel() * square, r.ravel() * square, np.zeros(self.long ** 2)])

    def __call__(self, gray):
        for pat in ((MIN_LONG, MIN_SHORT), (MIN_SHORT, MIN_LONG)):
            ok, cor, meta = cv2.findChessboardCornersSBWithMeta(gray, pat, self.flags)
            if not ok:
                continue
            rows, cols = meta.shape[:2]
            if len(cor) != rows * cols or max(rows, cols) > self.long or min(rows, cols) > self.short:
                continue                            # not our board
            r, c = np.mgrid[0:rows, 0:cols]
            return cor.reshape(-1, 2).astype(np.float64), (r * self.long + c).ravel()
        return None, None


def cmd_capture(a):
    from photo_capture_nopx import open_camera
    if not os.environ.get("DISPLAY"):
        raise SystemExit("no display: run on the Jetson desktop, or start with  DISPLAY=:0 python3 ...")
    det = CheckerDetector(*a.squares)
    n_total = det.long * det.short
    lo, hi = a.exposure_ms
    cap = open_camera(a.cam, (int(lo * 1e6), int(hi * 1e6)), 0)
    ok, f = cap.read()
    if not ok or f is None:
        cap.release()
        raise SystemExit("ERROR: camera delivers NO frames.  Fix: sudo systemctl restart nvargus-daemon")
    out = a.out_dir or os.path.join(HERE, "photo_obtained", "calib",
                                    datetime.now().strftime("%Y%m%d_%H%M%S") + f"_calib_cam{a.cam}")
    os.makedirs(out, exist_ok=True)
    print(f"camera OK\nsaving to {out}\nboard {a.squares[0]}x{a.squares[1]} squares, {n_total} inner corners", flush=True)
    cv2.namedWindow("camera calibration", cv2.WINDOW_AUTOSIZE)
    cover = np.zeros((L.GY, L.GX), int)
    descs, n, t_save, fails = [], 0, 0.0, 0
    last = last_pts = None
    try:
        while n < a.shots:
            ok, frame = cap.read()
            if not ok or frame is None:
                fails += 1
                if fails >= 30:
                    print("ERROR: the camera stopped. Fix: sudo systemctl restart nvargus-daemon")
                    break
                time.sleep(0.05)
                continue
            fails = 0
            now = time.time()
            H, W = frame.shape[:2]
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            pts, ids = det(gray)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            save = False
            if pts is None:
                status, color = "NO BOARD", L.RED
            else:
                x, y, w, h = cv2.boundingRect(pts.astype(np.float32))
                x, y = max(x, 0), max(y, 0)
                sharp = cv2.Laplacian(gray[y:y + h, x:x + w], cv2.CV_64F).var()
                dsc = cc.view_descriptor(pts, W, H)
                same = bool(descs) and min(np.linalg.norm(dsc - q) for q in descs) < a.min_change
                cnt = f"({len(ids)}/{n_total})"
                if key == 32:
                    save = True
                elif sharp < a.min_sharpness:
                    status, color = f"BLURRY - hold still {cnt}", L.YELLOW
                elif same:
                    status, color = f"SAME VIEW - move / tilt {cnt}", L.YELLOW
                elif now - t_save >= a.interval:
                    save = True
                else:
                    status, color = f"OK {cnt}", L.GREEN
            if save:
                t_save = now
                descs.append(dsc)
                for cell in {(min(int(py / H * L.GY), L.GY - 1), min(int(px / W * L.GX), L.GX - 1)) for px, py in pts}:
                    cover[cell] += 1
                n += 1
                name = f"calib_cam{a.cam}_{n:03d}.png"
                cv2.imwrite(os.path.join(out, name), frame)
                last, last_pts = frame.copy(), pts.copy()
                print(f"saved {n}/{a.shots}  {name}  corners {len(ids)}  sharpness {sharp:.0f}", flush=True)
            if now - t_save < 1.0:
                status, color = f"SAVED {n}/{a.shots}", L.GREEN
            for i in range(1, L.GX):
                cv2.line(frame, (i * W // L.GX, 0), (i * W // L.GX, H), L.GREY, 1)
            for i in range(1, L.GY):
                cv2.line(frame, (0, i * H // L.GY), (W, i * H // L.GY), L.GREY, 1)
            L.draw_corners(frame, pts, 1.0)
            cv2.imshow("camera calibration",
                       L.compose(frame, status, color, last, last_pts, cover, n, a.shots, now - t_save < 1.0))
    except KeyboardInterrupt:
        print("stopped")
    finally:
        cap.release()
        cv2.destroyAllWindows()
    print(f"{n} frames in {out}\ncoverage (views per region, ## = 3 or more):\n{cc.coverage_text(cover)}")


def cmd_calibrate(a):
    files = [f for f in sorted(glob.glob(os.path.join(a.folder, "*.png"))) if re.search(r"_\d{3}\.png$", f)]
    if not files:
        raise SystemExit(f"no calibration photos in {a.folder}")
    images = [(os.path.basename(f), cv2.imread(f, cv2.IMREAD_GRAYSCALE)) for f in files]
    size = images[0][1].shape[::-1]
    det = CheckerDetector(*a.squares, accurate=True)
    views = cc.detect_views(images, det, det.object_points(a.square_mm), MIN_LONG * MIN_SHORT)
    print(f"{len(views)} of {len(images)} images usable")
    if len(views) < 10:
        raise SystemExit("need at least 10 usable views (30+ recommended)")
    f0 = a.f_guess or (610.0 if a.model == "fisheye" else 1180.0)
    rms, K, D, err, views = cc.solve(views, a.model, size, f0)
    cc.report(a.model, K, D, rms, err, views, size, a.label, a.out_dir or a.folder, images)
    if a.model == "fisheye":
        p = np.vstack([v["img"] for v in views]).reshape(-1, 1, 2)
        u = cv2.fisheye.undistortPoints(p, K, D.reshape(4, 1)).reshape(-1, 2)
        ang = np.degrees(np.arctan(np.hypot(u[:, 0], u[:, 1])))
        print("corners by angle off the optical axis: " + "  ".join(
            f"{lo}-{lo + 10}deg:{int(((ang >= lo) & (ang < lo + 10)).sum())}" for lo in range(0, 90, 10)))
        print(f"widest corner {ang.max():.0f} deg -- beyond that the model is extrapolated")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("capture", help="live window, save calibration photos")
    p.add_argument("--cam", type=int, choices=[0, 1], default=0)
    p.add_argument("--shots", type=int, default=60)
    p.add_argument("--interval", type=float, default=0.7)
    p.add_argument("--min-change", type=float, default=0.08)
    p.add_argument("--min-sharpness", type=float, default=60.0)
    p.add_argument("--exposure-ms", type=float, nargs=2, default=(1.0, 20.0), metavar=("MIN", "MAX"),
                   help="longer than in flight: paper indoors is dark (default 1 20)")
    p.add_argument("--out-dir")
    p.set_defaults(fn=cmd_capture)
    q = sub.add_parser("calibrate", help="solve K, D from a photo folder")
    q.add_argument("folder")
    q.add_argument("--model", choices=["fisheye", "pinhole"], default="fisheye")
    q.add_argument("--label", default="cam0")
    q.add_argument("--square-mm", type=float, default=25.0)
    q.add_argument("--f-guess", type=float)
    q.add_argument("--out-dir")
    q.set_defaults(fn=cmd_calibrate)
    for s in (p, q):
        s.add_argument("--squares", type=int, nargs=2, default=(10, 7), metavar=("X", "Y"))
    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
