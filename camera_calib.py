#!/usr/bin/env python3
"""
camera_calib.py -- ChArUco (checkerboard + ArUco markers) intrinsic calibration for the
IMX219 CSI cameras: cam0 = 166 deg fisheye (OpenCV fisheye model), cam1 = 77 deg (pinhole model).

Why ChArUco: every corner has an ID, so a board that is only partly in view still counts --
that is how you get points into the fisheye's edges, where the model needs them most.

Sub-commands
  board      make a print-ready PDF (+ PNG) of the board, exact physical size, with a 100 mm scale bar
  capture    (Jetson) open the camera EXACTLY like the photo-capture scripts (same 1280x720 pipeline /
             sensor mode, same exposure settings) and auto-save frames whenever the board is seen
             in a new position; prints which image regions still need coverage
  calibrate  (PC or Jetson) detect the board in a folder of images and solve K, D; writes
             calib_<label>.json + coverage / undistortion previews, and compares the result with
             the values estimated from flight 20261205A (cam0: f 610 px equidistant, principal
             point offset ~(35, 98) px; cam1: f 1211 / 1137 px)
  selftest   render synthetic fisheye / pinhole views of the board with a KNOWN lens and check that
             calibrate recovers it (no camera needed)

Typical workflow
  python3 camera_calib.py board                                   # print calib_board_A3.pdf at 100 %
  python3 camera_calib.py capture --cam 0 --shots 40              # on the Jetson, move the board around
  python3 camera_calib.py calibrate photo_obtained/calib/<folder> --model fisheye --label cam0
  python3 camera_calib.py calibrate photo_obtained/calib/<folder> --model pinhole --label cam1

Board scale (square size) only affects the board pose, not the intrinsics (K, D), so a small
print-scale error does not matter -- but the board MUST be flat (glue it to a rigid plate).

Using the result:  calib = load_calib("calib_cam0.json"); rays = pixels_to_rays(pts, calib)
returns (N, 3) rays [x, y, 1] (x, y = tan of the off-axis angle components), the same form as
kf_vo.KeyframeVO.rays().
"""
import argparse
import glob
import json
import math
import os
import sys
import time
from datetime import datetime

# Same JetPack-vs-pip-opencv workaround as the capture scripts (GStreamer-enabled cv2 on the Jetson);
# harmless where that folder does not exist.
sys.path.insert(0, '/usr/lib/python3/dist-packages')
import cv2  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
HAVE_ARUCO = hasattr(cv2, "aruco")
W0, H0 = 1280, 720
# flight-20261205A estimates the calibration is compared against
EXPECT = {"fisheye": dict(f=610.0, pp=(35.35, 97.68), note="cam0, flight 20261205A: equidistant f 610 px, "
                                                           "principal point offset from the climb"),
          "pinhole": dict(f=1211.0, f_alt=1137.0, note="cam1: 11/29 calibration 1211 px; keyframe VO preferred 1137 px")}


# ───────────────────────────── board (works with the old and the new aruco API) ─────────────────────────────

def make_board(sx, sy, square, marker, dict_name):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    if hasattr(cv2.aruco, "CharucoBoard_create"):                       # OpenCV <= 4.6
        b = cv2.aruco.CharucoBoard_create(sx, sy, square, marker, d)
    else:                                                               # OpenCV >= 4.7
        b = cv2.aruco.CharucoBoard((sx, sy), square, marker, d)
    return b, d


def board_corners(board):
    c = board.getChessboardCorners() if hasattr(board, "getChessboardCorners") else board.chessboardCorners
    return np.asarray(c, np.float64).reshape(-1, 3)


def board_image(board, size):
    return board.generateImage(size, marginSize=0, borderBits=1) if hasattr(board, "generateImage") else board.draw(size)


class Detector:
    def __init__(self, board, dictionary):
        self.board, self.dict = board, dictionary
        self.new = hasattr(cv2.aruco, "CharucoDetector")
        if self.new:
            self.det = cv2.aruco.CharucoDetector(board)

    def __call__(self, gray):
        """-> (corners (N, 2) float, ids (N,) int) or (None, None)"""
        if self.new:
            cc, ci, _, _ = self.det.detectBoard(gray)
        else:
            mc, mi, _ = cv2.aruco.detectMarkers(gray, self.dict)
            if mi is None or len(mi) == 0:
                return None, None
            _, cc, ci = cv2.aruco.interpolateCornersCharuco(mc, mi, gray, self.board)
        if ci is None or len(ci) == 0:
            return None, None
        return cc.reshape(-1, 2).astype(np.float64), ci.ravel().astype(int)


def add_board_args(p):
    g = p.add_argument_group("board (must match the printed board)")
    g.add_argument("--squares", type=int, nargs=2, default=(12, 9), metavar=("X", "Y"),
                   help="squares across / down (default 12 9; an odd Y avoids the OpenCV 4.6 legacy-pattern ambiguity)")
    g.add_argument("--square-mm", type=float, default=28.0, help="square side in mm (default 28)")
    g.add_argument("--marker-mm", type=float, default=21.0, help="marker side in mm (default 21)")
    g.add_argument("--dict", default="DICT_5X5_100", help="ArUco dictionary (default DICT_5X5_100)")


def board_from_args(a):
    if not HAVE_ARUCO:
        raise SystemExit("this OpenCV build has no cv2.aruco module -- install opencv-contrib-python, "
                         "or run this step on the PC")
    return make_board(a.squares[0], a.squares[1], a.square_mm, a.marker_mm, a.dict)


# ───────────────────────────── board: printable PDF ─────────────────────────────

def cmd_board(a):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    board, _ = board_from_args(a)
    sx, sy = a.squares
    bw, bh = sx * a.square_mm, sy * a.square_mm
    PW, PH = {"A3": (420.0, 297.0), "A4": (297.0, 210.0)}[a.paper]
    if bw > PW - 20 or bh > PH - 30:
        raise SystemExit(f"board {bw:.0f} x {bh:.0f} mm does not fit on {a.paper} landscape ({PW:.0f} x {PH:.0f} mm) "
                         f"with margins -- use smaller --square-mm or fewer --squares")
    ppsq = 100                                                     # pixels per square in the embedded raster
    img = board_image(board, (sx * ppsq, sy * ppsq))
    out = os.path.join(a.out_dir, f"calib_board_{a.paper}")
    cv2.imwrite(out + ".png", img)
    fig = plt.figure(figsize=(PW / 25.4, PH / 25.4))
    x0, y0 = (PW - bw) / 2, (PH - bh) / 2 + 5
    ax = fig.add_axes([x0 / PW, y0 / PH, bw / PW, bh / PH]); ax.imshow(img, cmap="gray", interpolation="nearest", vmin=0, vmax=255)
    ax.set_axis_off()
    sb = fig.add_axes([x0 / PW, 6 / PH, 100 / PW, 3 / PH]); sb.add_patch(plt.Rectangle((0, 0), 1, 1, color="k"))
    sb.set_xlim(0, 1); sb.set_ylim(0, 1); sb.set_axis_off()
    fig.text((x0 + 103) / PW, 6.5 / PH, "<- this bar must measure exactly 100 mm", fontsize=8)
    fig.text(0.5, (PH - 7) / PH, f"ChArUco {sx}x{sy}  square {a.square_mm:g} mm  marker {a.marker_mm:g} mm  {a.dict}   "
             f"PRINT AT 100 % (actual size, no 'fit to page'), matte paper, glue to a FLAT rigid plate",
             ha="center", fontsize=8)
    fig.savefig(out + ".pdf")
    print(f"wrote {out}.pdf  (board {bw:.0f} x {bh:.0f} mm on {a.paper} landscape)\n"
          f"      {out}.png\n"
          f"After printing: check the 100 mm bar, measure one square with calipers; use that value as --square-mm.")


# ───────────────────────────── capture (Jetson) ─────────────────────────────

def view_descriptor(pts, W, H):
    """position / size / shape of the detected board in the image, for 'is this view new?'"""
    (cx, cy), (w, h), ang = cv2.minAreaRect(pts.astype(np.float32))
    hull = cv2.convexHull(pts.astype(np.float32))
    size = math.sqrt(max(cv2.contourArea(hull), 1.0)) / W
    aspect = min(w, h) / max(w, h, 1e-6)
    return np.array([cx / W, cy / H, size, aspect, (ang % 90) / 90.0])


def coverage_text(cover):
    rows = []
    for r in cover:
        rows.append(" ".join(f"[{'##' if c >= 3 else ('{:2d}'.format(c) if c else ' .')}]" for c in r))
    return "\n".join(rows)


def cmd_capture(a):
    import config
    from photo_capture_nopx import open_camera
    lo, hi = a.exposure_ms if a.exposure_ms else (config.EXPOSURE_TIME_RANGE_NS[0] / 1e6, config.EXPOSURE_TIME_RANGE_NS[1] / 1e6)
    cap = open_camera(a.cam, (int(lo * 1e6), int(hi * 1e6)), a.tnr_mode)
    det = None
    if HAVE_ARUCO:
        board, d = board_from_args(a); det = Detector(board, d)
    else:
        print("WARNING: this OpenCV has no cv2.aruco -- saving a frame every --interval seconds WITHOUT checking "
              "for the board. Calibrate on the PC afterwards; frames without a board are skipped there.")
    out = a.out_dir or os.path.join(HERE, "photo_obtained", "calib",
                                    datetime.now().strftime("%Y%m%d_%H%M%S") + f"_calib_cam{a.cam}")
    os.makedirs(out, exist_ok=True)
    print(f"saving to {out}\nmove the board slowly through the WHOLE image: centre, 4 corners, 4 edges, "
          f"tilted +-30-45 deg, near and far. Hold still for a moment at each spot. Ctrl-C to stop.")
    GX, GY = 4, 3
    cover = np.zeros((GY, GX), int); descs = []; n = 0; t_last = 0.0
    try:
        while n < a.shots:
            ok, frame = cap.read()
            if not ok or frame is None:
                continue
            now = time.time()
            if a.preview:
                cv2.imshow("calib", cv2.resize(frame, None, fx=0.5, fy=0.5))
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
            if now - t_last < a.interval:
                continue
            t_last = now
            H, W = frame.shape[:2]
            if det is not None:
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                pts, ids = det(gray)
                if pts is None or len(ids) < a.min_corners:
                    print(f"\r  board not found ({0 if ids is None else len(ids)} corners)        ", end="", flush=True)
                    continue
                x0, y0, w, h = cv2.boundingRect(pts.astype(np.float32))
                sharp = cv2.Laplacian(gray[y0:y0 + h, x0:x0 + w], cv2.CV_64F).var()
                if sharp < a.min_sharpness:
                    print(f"\r  blurry (sharpness {sharp:.0f} < {a.min_sharpness:.0f}) -- hold the board still   ", end="", flush=True)
                    continue
                dsc = view_descriptor(pts, W, H)
                if descs and min(np.linalg.norm(dsc - q) for q in descs) < a.min_change:
                    print(f"\r  same view as before -- move / tilt the board  ({len(ids)} corners)       ", end="", flush=True)
                    continue
                descs.append(dsc)
                cells = {(min(int(y / H * GY), GY - 1), min(int(x / W * GX), GX - 1)) for x, y in pts}
                for c in cells:
                    cover[c] += 1
            n += 1
            fn = os.path.join(out, f"calib_cam{a.cam}_{n:03d}.png")
            cv2.imwrite(fn, frame)
            print(f"\rsaved {n}/{a.shots}  {os.path.basename(fn)}" + (f"  corners {len(ids)}" if det else "") + " " * 20)
            if det is not None:
                print("coverage (views per region, ## = 3 or more):\n" + coverage_text(cover))
    except KeyboardInterrupt:
        print("\nstopped")
    cap.release()
    if a.preview:
        cv2.destroyAllWindows()
    print(f"{n} frames in {out}")
    if det is not None and (cover < 3).any():
        print("regions with fewer than 3 views (row, col):", [tuple(int(v) for v in c) for c in np.argwhere(cover < 3)],
              "-- capture more there for a good fisheye edge model")


# ───────────────────────────── calibrate ─────────────────────────────

def detect_views(images, det, objall, min_corners):
    views = []
    for name, gray in images:
        pts, ids = det(gray)
        if pts is None or len(ids) < min_corners:
            print(f"  {name}: {0 if ids is None else len(ids)} corners -- skipped")
            continue
        views.append(dict(name=name, img=pts, obj=objall[ids], ids=ids))
    return views


def _fflag(name, v4):
    """fisheye calibration flag: cv2.fisheye.<name> in OpenCV 4, cv2.<name> (different value) in OpenCV 5."""
    if hasattr(cv2.fisheye, name):
        return getattr(cv2.fisheye, name)
    return getattr(cv2, name) if int(cv2.__version__.split(".")[0]) >= 5 else v4


def _solve(views, model, size, f0):
    W, H = size
    K0 = np.array([[f0, 0, (W - 1) / 2], [0, f0, (H - 1) / 2], [0, 0, 1]], np.float64)
    crit = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 200, 1e-10)
    if model == "fisheye":
        obj = [v["obj"].reshape(1, -1, 3).astype(np.float64) for v in views]      # (1, N, 3): OpenCV 5 rejects (N, 1, 3)
        img = [v["img"].reshape(1, -1, 2).astype(np.float64) for v in views]
        flags = (_fflag("CALIB_RECOMPUTE_EXTRINSIC", 2) | _fflag("CALIB_FIX_SKEW", 8) |
                 _fflag("CALIB_USE_INTRINSIC_GUESS", 1) | _fflag("CALIB_CHECK_COND", 4))
        rms, K, D, rv, tv = cv2.fisheye.calibrate(obj, img, size, K0, np.zeros((4, 1)), flags=flags, criteria=crit)
        proj = [cv2.fisheye.projectPoints(o, r, t, K, D)[0] for o, r, t in zip(obj, rv, tv)]
    else:
        obj = [v["obj"].astype(np.float32) for v in views]
        img = [v["img"].astype(np.float32) for v in views]
        rms, K, D, rv, tv = cv2.calibrateCamera(obj, img, size, K0, None, flags=cv2.CALIB_USE_INTRINSIC_GUESS, criteria=crit)
        proj = [cv2.projectPoints(o, r, t, K, D)[0] for o, r, t in zip(obj, rv, tv)]
    err = [float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - v["img"]) ** 2, 1)))) for p, v in zip(proj, views)]
    return float(rms), K, D.ravel(), err


def solve(views, model, size, f0, min_views=10):
    """calibrate, dropping ill-conditioned views (fisheye CHECK_COND) and reprojection outliers."""
    views = list(views)
    for _ in range(len(views)):
        try:
            rms, K, D, err = _solve(views, model, size, f0)
        except cv2.error as e:                                    # "...Ill-conditioned matrix for input array 7"
            import re
            m = re.search(r"input array (\d+)", str(e))
            if not m or len(views) <= min_views:
                raise
            print(f"  dropping ill-conditioned view {views[int(m.group(1))]['name']}")
            views.pop(int(m.group(1)))
            continue
        med = float(np.median(err)); bad = [i for i, e in enumerate(err) if e > max(2.5 * med, 1.0)]
        if not bad or len(views) - len(bad) < min_views:
            return rms, K, D, err, views
        for i in sorted(bad, reverse=True):
            print(f"  dropping outlier view {views[i]['name']} (error {err[i]:.2f} px, median {med:.2f})")
            views.pop(i)
    raise RuntimeError("calibration did not converge")


def radial_table(model, K, D, size):
    """image radius r(theta) of the calibrated lens vs. off-axis angle, plus 'equivalent' simple-model focal lengths."""
    f = (K[0, 0] + K[1, 1]) / 2; W, H = size
    rmax = math.hypot(max(K[0, 2], W - K[0, 2]), max(K[1, 2], H - K[1, 2]))
    rows = []
    for deg in range(5, 90, 5):
        th = math.radians(deg)
        if model == "fisheye":
            k1, k2, k3, k4 = D[:4]
            r = f * th * (1 + k1 * th ** 2 + k2 * th ** 4 + k3 * th ** 6 + k4 * th ** 8)
        else:
            if deg >= 80: break
            x = math.tan(th); k1, k2 = D[0], D[1]; k3 = D[4] if len(D) > 4 else 0.0
            r = f * x * (1 + k1 * x ** 2 + k2 * x ** 4 + k3 * x ** 6)
        if r > rmax * 1.02: break
        rows.append((deg, r, r / th, r / math.tan(th)))
    return rows


def report(model, K, D, rms, err, views, size, label, out_dir, images):
    W, H = size
    c0 = np.array([(W - 1) / 2, (H - 1) / 2]); pp = np.array([K[0, 2], K[1, 2]]); off = pp - c0
    rows = radial_table(model, K, D, size)
    print(f"\n=== {label}: {model} model, {len(views)} views, RMS reprojection {rms:.3f} px "
          f"(per view median {np.median(err):.2f}, max {max(err):.2f}) ===")
    print(f"fx {K[0, 0]:.2f}  fy {K[1, 1]:.2f}  cx {K[0, 2]:.2f}  cy {K[1, 2]:.2f}   "
          f"principal-point offset from image centre ({off[0]:+.1f}, {off[1]:+.1f}) px")
    print("D =", np.array2string(D, precision=5))
    ok_rms = rms < (1.0 if model == "fisheye" else 0.5)
    print(f"quality: RMS {'OK' if ok_rms else 'TOO HIGH -- remove blurry frames / check board flatness'}")
    print("\n off-axis  image radius   equidistant f = r/theta   pinhole f = r/tan(theta)")
    for deg, r, fe, fp in rows:
        print(f"  {deg:3d} deg   {r:7.1f} px      {fe:7.1f}                  {fp:7.1f}")
    out = dict(label=label, model=model, image_size=[W, H], K=K.tolist(), D=D.tolist(), rms_px=round(rms, 4),
               n_views=len(views), views=[v["name"] for v in views], per_view_err_px=[round(e, 3) for e in err],
               pp_offset_px=[round(float(off[0]), 2), round(float(off[1]), 2)],
               radial=[dict(deg=d, r_px=round(r, 2), f_equidist=round(fe, 2), f_pinhole=round(fp, 2)) for d, r, fe, fp in rows],
               created=datetime.now().isoformat(timespec="seconds"), opencv=cv2.__version__)
    ex = EXPECT[model]
    if model == "fisheye":
        sel = [(math.radians(d), r) for d, r, _, _ in rows if d <= 55]
        th = np.array([s[0] for s in sel]); rr = np.array([s[1] for s in sel])
        f_eq = float(th @ rr / (th @ th)); out["f_equidist_0_55deg"] = round(f_eq, 1)
        print(f"\ncompare with {ex['note']}:\n  principal-point offset  calibrated ({off[0]:+.1f}, {off[1]:+.1f})  vs flight "
              f"({ex['pp'][0]:+.1f}, {ex['pp'][1]:+.1f}) px\n  best equidistant f over 0-55 deg  {f_eq:.1f} px  vs flight {ex['f']:.0f} px")
    else:
        sel = [fp for d, _, _, fp in rows if d <= 30]
        print(f"\ncompare with {ex['note']}:\n  fx {K[0, 0]:.1f} px; effective pinhole f at 5-30 deg off-axis "
              f"{min(sel):.0f}-{max(sel):.0f} px  vs {ex['f']:.0f} / {ex['f_alt']:.0f} px")
    os.makedirs(out_dir, exist_ok=True)
    jp = os.path.join(out_dir, f"calib_{label}.json")
    json.dump(out, open(jp, "w", encoding="utf-8"), indent=1)
    # previews: where the corners were (coverage) and an undistorted sample
    canvas = np.full((H, W, 3), 255, np.uint8)
    for x in range(1, 4): cv2.line(canvas, (x * W // 4, 0), (x * W // 4, H), (200, 200, 200), 1)
    for y in range(1, 3): cv2.line(canvas, (0, y * H // 3), (W, y * H // 3), (200, 200, 200), 1)
    for v, e in zip(views, err):
        col = (0, 160, 0) if e < 2 * np.median(err) else (0, 0, 255)
        for x, y in v["img"]:
            cv2.circle(canvas, (int(round(x)), int(round(y))), 2, col, -1)
    cv2.drawMarker(canvas, (int(round(pp[0])), int(round(pp[1]))), (255, 0, 0), cv2.MARKER_CROSS, 30, 2)
    cv2.drawMarker(canvas, (int(round(c0[0])), int(round(c0[1]))), (120, 120, 120), cv2.MARKER_CROSS, 20, 1)
    cv2.imwrite(os.path.join(out_dir, f"calib_{label}_coverage.png"), canvas)
    name0 = views[0]["name"]; g = dict(images)[name0]
    if model == "fisheye":
        Kn = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(K, D.reshape(4, 1), size, np.eye(3), balance=0.3)
        und = cv2.fisheye.undistortImage(g, K, D.reshape(4, 1), Knew=Kn, new_size=size)
    else:
        und = cv2.undistort(g, K, D)
    cv2.imwrite(os.path.join(out_dir, f"calib_{label}_undistorted.png"), np.hstack([g, und]))
    print(f"\nwrote {jp}\n      calib_{label}_coverage.png (blue cross = principal point, grey = image centre; "
          f"red dots = weaker views)\n      calib_{label}_undistorted.png (left original, right undistorted: lines should be straight)")
    if (cover_cells(views, size) < 2).any():
        print("WARNING: some image regions have almost no corners -- the model there is extrapolated")
    return out


def cover_cells(views, size, gx=4, gy=3):
    W, H = size; c = np.zeros((gy, gx), int)
    for v in views:
        for cell in {(min(int(y / H * gy), gy - 1), min(int(x / W * gx), gx - 1)) for x, y in v["img"]}:
            c[cell] += 1
    return c


def run_calibration(images, a, label, out_dir):
    board, d = board_from_args(a)
    det = Detector(board, d); objall = board_corners(board)
    size = images[0][1].shape[::-1]
    if size != (W0, H0):
        print(f"NOTE: images are {size[0]}x{size[1]}, flight photos are {W0}x{H0} -- the calibration only applies "
              f"to this exact resolution / sensor mode")
    views = detect_views(images, det, objall, a.min_corners)
    print(f"{len(views)} of {len(images)} images usable")
    if len(views) < 10:
        raise SystemExit("need at least 10 usable views (20-40 recommended)")
    f0 = a.f_guess or (600.0 if a.model == "fisheye" else 1150.0)
    rms, K, D, err, views = solve(views, a.model, size, f0)
    return report(a.model, K, D, rms, err, views, size, label, out_dir, images)


def cmd_calibrate(a):
    files = sorted(sum((glob.glob(os.path.join(a.folder, e)) for e in ("*.png", "*.jpg", "*.jpeg", "*.bmp")), []))
    if not files:
        raise SystemExit(f"no images in {a.folder}")
    images = [(os.path.basename(f), cv2.imread(f, cv2.IMREAD_GRAYSCALE)) for f in files]
    label = a.label or ("cam0" if a.model == "fisheye" else "cam1")
    run_calibration(images, a, label, a.out_dir or a.folder)


# ───────────────────────────── using a calibration ─────────────────────────────

def load_calib(path):
    c = json.load(open(path, encoding="utf-8"))
    c["K"] = np.array(c["K"], np.float64); c["D"] = np.array(c["D"], np.float64)
    return c


def pixels_to_rays(pts, calib):
    """pixel coordinates (N, 2) -> camera rays (N, 3) = [x, y, 1] (lens distortion removed)."""
    p = np.asarray(pts, np.float64).reshape(-1, 1, 2)
    if calib["model"] == "fisheye":
        n = cv2.fisheye.undistortPoints(p, calib["K"], calib["D"].reshape(4, 1))
    else:
        n = cv2.undistortPoints(p, calib["K"], calib["D"])
    n = n.reshape(-1, 2)
    return np.column_stack((n, np.ones(len(n))))


# ───────────────────────────── selftest: synthetic views of the board through a known lens ─────────────────────────────

def cmd_selftest(a):
    board, d = board_from_args(a); det = Detector(board, d); objall = board_corners(board)
    sx, sy = a.squares; ppmm = 4.0
    bimg = board_image(board, (int(sx * a.square_mm * ppmm), int(sy * a.square_mm * ppmm)))
    # board-object (mm) -> board-image (px) mapping, measured on the clean board image (no axis-convention guessing)
    pts, ids = det(bimg)
    A, _ = cv2.estimateAffine2D(objall[ids][:, :2].astype(np.float32), pts.astype(np.float32))
    W, H = W0, H0; rng = np.random.default_rng(1)
    cases = {"fisheye": (np.array([[610.0, 0, 639.5 + 35], [0, 610.0, 359.5 + 98], [0, 0, 1]]), np.array([0.03, -0.012, 0.004, -0.0005])),
             "pinhole": (np.array([[1180.0, 0, 652.0], [0, 1180.0, 371.0], [0, 0, 1]]), np.array([-0.08, 0.12, 0.0, 0.0, -0.05]))}
    model = a.model
    K, D = cases[model]
    u, v = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
    pix = np.stack([u.ravel(), v.ravel()], 1).reshape(-1, 1, 2)
    ray = (cv2.fisheye.undistortPoints(pix, K, D.reshape(4, 1)) if model == "fisheye" else cv2.undistortPoints(pix, K, D)).reshape(-1, 2)
    ray = np.column_stack((ray, np.ones(len(ray))))
    if model == "fisheye":                                        # drop pixels beyond ~85 deg, where undistortPoints is unreliable
        ray[np.hypot(ray[:, 0], ray[:, 1]) > math.tan(math.radians(85))] = np.nan
    bw, bh = sx * a.square_mm, sy * a.square_mm
    images = []
    print(f"rendering {a.n} synthetic {model} views (true fx {K[0, 0]:.0f}, pp offset "
          f"({K[0, 2] - 639.5:+.0f}, {K[1, 2] - 359.5:+.0f}), D {D})")
    while len(images) < a.n:
        rvec = rng.uniform(-0.7, 0.7, 3); rvec[2] = rng.uniform(-math.pi, math.pi)
        R = cv2.Rodrigues(rvec)[0]
        z = rng.uniform(300, 650) if model == "fisheye" else rng.uniform(450, 900)
        # aim the board centre at a random image point (including the edges)
        tp = np.array([[rng.uniform(0.05, 0.95) * W, rng.uniform(0.05, 0.95) * H]]).reshape(-1, 1, 2)
        dirc = (cv2.fisheye.undistortPoints(tp, K, D.reshape(4, 1)) if model == "fisheye" else cv2.undistortPoints(tp, K, D)).ravel()
        centre = np.array([dirc[0], dirc[1], 1.0]) * z
        t = centre - R @ np.array([bw / 2, bh / 2, 0.0])
        n_ = R[:, 2]; s = (n_ @ t) / (ray @ n_)
        P = ray * s[:, None]; B = (P - t) @ R                     # board coordinates (mm)
        ok = (s > 0) & np.isfinite(s)
        bx = A[0, 0] * B[:, 0] + A[0, 1] * B[:, 1] + A[0, 2]; by = A[1, 0] * B[:, 0] + A[1, 1] * B[:, 1] + A[1, 2]
        bx[~ok] = -1; by[~ok] = -1
        im = cv2.remap(bimg, bx.reshape(H, W).astype(np.float32), by.reshape(H, W).astype(np.float32),
                       cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=140)
        im = cv2.GaussianBlur(im, (3, 3), 0.6)
        im = np.clip(im.astype(np.float32) + rng.normal(0, 2.0, im.shape), 0, 255).astype(np.uint8)
        p2, i2 = det(im)
        if p2 is not None and len(i2) >= a.min_corners:
            images.append((f"synthetic_{len(images):02d}", im))
    out_dir = a.out_dir or os.path.join(HERE, "photo_obtained", "calib", f"selftest_{model}")
    os.makedirs(out_dir, exist_ok=True)
    for nme, im in images[:4]:
        cv2.imwrite(os.path.join(out_dir, nme + ".png"), im)
    a.f_guess = None
    res = run_calibration(images, a, f"selftest_{model}", out_dir)
    Kc = np.array(res["K"]); Dc = np.array(res["D"])
    print(f"\nSELFTEST {model}: true fx {K[0, 0]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}  ->  "
          f"recovered fx {Kc[0, 0]:.1f} cx {Kc[0, 2]:.1f} cy {Kc[1, 2]:.1f}")
    # compare the two lenses where it matters: projected radius at several angles
    errs = []
    for deg in (10, 30, 50, 65) if model == "fisheye" else (5, 15, 25, 30):
        th = math.radians(deg); pt = np.array([[[math.tan(th), 0.0]]])
        if model == "fisheye":
            pt3 = np.array([[[math.sin(th), 0.0, math.cos(th)]]])
            r_t = cv2.fisheye.projectPoints(pt3, np.zeros(3), np.zeros(3), K, D.reshape(4, 1))[0].ravel()
            r_c = cv2.fisheye.projectPoints(pt3, np.zeros(3), np.zeros(3), Kc, Dc.reshape(4, 1))[0].ravel()
        else:
            pt3 = np.array([[math.tan(th), 0.0, 1.0]])
            r_t = cv2.projectPoints(pt3, np.zeros(3), np.zeros(3), K, D)[0].ravel()
            r_c = cv2.projectPoints(pt3, np.zeros(3), np.zeros(3), Kc, Dc)[0].ravel()
        errs.append(float(np.linalg.norm(r_t - r_c)))
        print(f"  {deg:2d} deg off-axis: projection difference {errs[-1]:.2f} px")
    print("SELFTEST", "PASS" if max(errs) < 1.0 and abs(Kc[0, 2] - K[0, 2]) < 2 and abs(Kc[1, 2] - K[1, 2]) < 2 else "FAIL")


# ───────────────────────────── CLI ─────────────────────────────

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("board", help="make the printable board PDF"); add_board_args(p)
    p.add_argument("--paper", choices=["A3", "A4"], default="A3")
    p.add_argument("--out-dir", default=HERE)
    p = sub.add_parser("capture", help="(Jetson) auto-capture calibration frames"); add_board_args(p)
    p.add_argument("--cam", type=int, choices=[0, 1], required=True, help="CSI port: 0 = fisheye, 1 = gimbal camera")
    p.add_argument("--shots", type=int, default=40, help="frames to save (default 40)")
    p.add_argument("--interval", type=float, default=0.7, help="seconds between checks (default 0.7)")
    p.add_argument("--min-corners", type=int, default=12)
    p.add_argument("--min-change", type=float, default=0.08, help="how different a view must be to be saved (default 0.08)")
    p.add_argument("--min-sharpness", type=float, default=60.0, help="Laplacian variance on the board (default 60)")
    p.add_argument("--exposure-ms", type=float, nargs=2, metavar=("MIN", "MAX"),
                   help="shutter range in ms (default: config.py, same as the flights; indoors e.g. 2 20)")
    p.add_argument("--tnr-mode", type=int, choices=[0, 1, 2], default=0)
    p.add_argument("--preview", action="store_true", help="show a live window (needs a display); q = quit")
    p.add_argument("--out-dir", default=None)
    p = sub.add_parser("calibrate", help="solve K, D from a folder of board images"); add_board_args(p)
    p.add_argument("folder")
    p.add_argument("--model", choices=["fisheye", "pinhole"], required=True, help="fisheye for cam0, pinhole for cam1")
    p.add_argument("--label", default=None, help="name for the output files (default cam0 / cam1)")
    p.add_argument("--min-corners", type=int, default=12)
    p.add_argument("--f-guess", type=float, default=None, help="initial focal length (default 600 fisheye / 1150 pinhole)")
    p.add_argument("--out-dir", default=None, help="default: the image folder")
    p = sub.add_parser("selftest", help="synthetic check, no camera needed"); add_board_args(p)
    p.add_argument("--model", choices=["fisheye", "pinhole"], default="fisheye")
    p.add_argument("--n", type=int, default=30, help="synthetic views (default 30)")
    p.add_argument("--min-corners", type=int, default=12)
    p.add_argument("--out-dir", default=None)
    a = ap.parse_args()
    {"board": cmd_board, "capture": cmd_capture, "calibrate": cmd_calibrate, "selftest": cmd_selftest}[a.cmd](a)


if __name__ == "__main__":
    main()
