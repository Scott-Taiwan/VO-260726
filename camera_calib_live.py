#!/usr/bin/env python3
"""
camera_calib_live.py -- camera_calib.py "capture" WITH a live window, so you can see whether
each calibration shot worked.

Same board detection, same "is this a new view?" rules and the same output folder / file names
as `camera_calib.py capture` (photo_obtained/calib/<yyyymmdd_hhmmss>_calib_cam<N>/calib_cam<N>_NNN.png),
so `camera_calib.py calibrate <folder> ...` uses the result unchanged. camera_calib.py itself is
not modified -- its functions are imported.

Window (needs the Jetson desktop, DISPLAY=:0):
  left   live camera image; detected ChArUco corners drawn in green; status line on top:
           NO BOARD / BLURRY / SAME VIEW - MOVE / OK - HOLD STILL / SAVED n/N
  right  the LAST SAVED shot with its corners, and the 4x3 coverage grid
           (number = saved views per region; red < 3, green >= 3)
  A green frame flashes for ~1 s every time a shot is saved.
Keys:  SPACE = save the current frame now (board must be detected; skips the "new view" test)
       q / ESC = finish

The saved PNGs are the RAW camera frames -- the drawings are only on screen.

Usage (on the Jetson desktop terminal; over SSH prefix with DISPLAY=:0):
  python3 camera_calib_live.py --cam 0 --squares 9 7 --square-mm 15.58 --marker-mm 11.69
  python3 camera_calib_live.py --cam 0 --shots 40 --squares 9 7 --square-mm 15.58 --marker-mm 11.69
"""
import argparse
import os
import sys
import time
from datetime import datetime

sys.path.insert(0, '/usr/lib/python3/dist-packages')
import cv2  # noqa: E402
import numpy as np  # noqa: E402

import camera_calib as cc  # noqa: E402  (board definition, detector, view descriptor)

HERE = os.path.dirname(os.path.abspath(__file__))
GX, GY = 4, 3                 # coverage grid, same as camera_calib.py capture
LIVE_W, LIVE_H = 960, 540     # left panel
SIDE_W = 480                  # right panel width
GREEN, RED, YELLOW, WHITE, GREY = (0, 200, 0), (0, 0, 230), (0, 210, 255), (255, 255, 255), (60, 60, 60)


def put(img, text, org, scale=0.8, color=WHITE, thick=2):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def draw_corners(img, pts, scale, color=GREEN):
    if pts is None:
        return
    for x, y in pts:
        cv2.circle(img, (int(x * scale), int(y * scale)), 4, color, -1, cv2.LINE_AA)


def grid_panel(cover, w, h):
    """4x3 coverage grid: count per region, red < 3, green >= 3."""
    g = np.full((h, w, 3), 30, np.uint8)
    cw, ch = w // GX, h // GY
    for r in range(GY):
        for c in range(GX):
            n = int(cover[r, c])
            col = (0, 140, 0) if n >= 3 else ((0, 0, 150) if n == 0 else (0, 90, 170))
            cv2.rectangle(g, (c * cw + 2, r * ch + 2), ((c + 1) * cw - 2, (r + 1) * ch - 2), col, -1)
            put(g, str(n), (c * cw + cw // 2 - 10, r * ch + ch // 2 + 10), 0.9)
    return g


def compose(live, status, status_color, last_saved, last_pts, cover, n, shots, flash):
    H, W = live.shape[:2]
    s = LIVE_W / W
    left = cv2.resize(live, (LIVE_W, LIVE_H))
    if flash:
        cv2.rectangle(left, (0, 0), (LIVE_W - 1, LIVE_H - 1), GREEN, 14)
    cv2.rectangle(left, (0, 0), (LIVE_W, 44), (0, 0, 0), -1)
    put(left, status, (12, 32), 0.9, status_color)
    put(left, f"saved {n}/{shots}", (LIVE_W - 210, 32), 0.9, WHITE)
    put(left, "SPACE = save now   q = finish", (12, LIVE_H - 14), 0.6, WHITE, 1)

    side_h_img = int(SIDE_W * H / W)
    side = np.full((LIVE_H, SIDE_W, 3), 20, np.uint8)
    put(side, "last saved shot", (10, 26), 0.7, WHITE)
    if last_saved is not None:
        thumb = cv2.resize(last_saved, (SIDE_W, side_h_img))
        draw_corners(thumb, last_pts, SIDE_W / W)
        side[36:36 + side_h_img] = thumb
    else:
        put(side, "(none yet)", (150, 36 + side_h_img // 2), 0.8, GREY)
    gy0 = 36 + side_h_img + 30
    put(side, "coverage (need 3+ per box)", (10, gy0 - 8), 0.6, WHITE, 1)
    gh = LIVE_H - gy0 - 6
    side[gy0:gy0 + gh] = grid_panel(cover, SIDE_W, gh)
    return np.hstack([left, side])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cam", type=int, choices=[0, 1], default=0,
                    help="sensor id (with only ONE camera attached it is always 0)")
    ap.add_argument("--shots", type=int, default=40, help="frames to save (default 40)")
    ap.add_argument("--interval", type=float, default=0.7, help="seconds between automatic checks (default 0.7)")
    ap.add_argument("--min-corners", type=int, default=12)
    ap.add_argument("--min-change", type=float, default=0.08,
                    help="how different a view must be to be saved (default 0.08, same as camera_calib.py)")
    ap.add_argument("--min-sharpness", type=float, default=60.0)
    ap.add_argument("--exposure-ms", type=float, nargs=2, metavar=("MIN", "MAX"))
    ap.add_argument("--tnr-mode", type=int, choices=[0, 1, 2], default=0)
    ap.add_argument("--out-dir", default=None)
    ap.add_argument("--no-window", action="store_true", help=argparse.SUPPRESS)   # for testing only
    cc.add_board_args(ap)
    a = ap.parse_args()
    if not cc.HAVE_ARUCO:
        raise SystemExit("this OpenCV has no cv2.aruco module -- cannot detect the board")
    if not a.no_window and not os.environ.get("DISPLAY"):
        raise SystemExit("no display: run this on the Jetson desktop, or over SSH start it with  DISPLAY=:0 python3 ...")

    import config
    from photo_capture_nopx import open_camera
    lo, hi = a.exposure_ms if a.exposure_ms else (config.EXPOSURE_TIME_RANGE_NS[0] / 1e6,
                                                  config.EXPOSURE_TIME_RANGE_NS[1] / 1e6)
    board, d = cc.board_from_args(a)
    det = cc.Detector(board, d)
    n_total = (a.squares[0] - 1) * (a.squares[1] - 1)
    out = a.out_dir or os.path.join(HERE, "photo_obtained", "calib",
                                    datetime.now().strftime("%Y%m%d_%H%M%S") + f"_calib_cam{a.cam}")
    print(f"board {a.squares[0]}x{a.squares[1]} squares ({n_total} corners), square {a.square_mm} mm, "
          f"marker {a.marker_mm} mm")
    cap = open_camera(a.cam, (int(lo * 1e6), int(hi * 1e6)), a.tnr_mode)
    # cap.isOpened() is True even when Argus failed, so prove real frames arrive first
    # (same check as the photo-capture programs) -- otherwise the loop would spin silently.
    ok, test = cap.read()
    if not ok or test is None:
        cap.release()
        raise SystemExit("ERROR: camera opened but delivers NO frames (Argus capture session failed).\n"
                         "Fix:  sudo systemctl restart nvargus-daemon   then re-run.  Still failing -> reboot.")
    print("camera OK (test frame received)")
    os.makedirs(out, exist_ok=True)
    print(f"saving to {out}")
    if not a.no_window:
        cv2.namedWindow("camera calibration", cv2.WINDOW_AUTOSIZE)

    cover = np.zeros((GY, GX), int)
    descs, n, t_check = [], 0, 0.0
    last_saved = last_pts = None
    status, status_color, flash_until = "starting ...", WHITE, 0.0
    pts = ids = None
    fails = 0
    try:
        while n < a.shots:
            ok, frame = cap.read()
            if not ok or frame is None:
                fails += 1
                if fails >= 30:
                    print("\nERROR: the camera stopped delivering frames (30 failed reads in a row).\n"
                          "Fix:  sudo systemctl restart nvargus-daemon   then re-run (shots already saved are kept).")
                    break
                time.sleep(0.05)
                continue
            fails = 0
            now = time.time()
            H, W = frame.shape[:2]
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            key = -1
            # detection on every frame for the live overlay
            pts, ids = det(gray)
            nfound = 0 if ids is None else len(ids)

            save_reason = None
            if not a.no_window:
                key = cv2.waitKey(1) & 0xFF
                if key in (ord('q'), 27):
                    break
            if pts is None or nfound < a.min_corners:
                status, status_color = f"NO BOARD  ({nfound}/{n_total} corners)", RED
            else:
                x0, y0, w, h = cv2.boundingRect(pts.astype(np.float32))
                sharp = cv2.Laplacian(gray[y0:y0 + h, x0:x0 + w], cv2.CV_64F).var()
                dsc = cc.view_descriptor(pts, W, H)
                same = bool(descs) and min(np.linalg.norm(dsc - q) for q in descs) < a.min_change
                if key == 32:                                   # SPACE: manual save
                    save_reason = "manual"
                elif sharp < a.min_sharpness:
                    status, status_color = f"BLURRY - hold still  ({nfound}/{n_total})", YELLOW
                elif same:
                    status, status_color = f"SAME VIEW - move / tilt  ({nfound}/{n_total})", YELLOW
                elif now - t_check >= a.interval:
                    save_reason = "auto"
                else:
                    status, status_color = f"OK - hold still  ({nfound}/{n_total})", GREEN
                if save_reason:
                    t_check = now
                    descs.append(dsc)
                    for c in {(min(int(y / H * GY), GY - 1), min(int(x / W * GX), GX - 1)) for x, y in pts}:
                        cover[c] += 1
                    n += 1
                    fn = os.path.join(out, f"calib_cam{a.cam}_{n:03d}.png")
                    cv2.imwrite(fn, frame)                      # raw frame, no drawings
                    last_saved, last_pts = frame.copy(), pts.copy()
                    flash_until = now + 1.0
                    status, status_color = f"SAVED {n}/{a.shots}  ({nfound} corners, {save_reason})", GREEN
                    print(f"saved {n}/{a.shots}  {os.path.basename(fn)}  corners {nfound}  sharpness {sharp:.0f}"
                          f"  ({save_reason})")
            if now < flash_until and not save_reason:
                status, status_color = f"SAVED {n}/{a.shots}", GREEN

            if not a.no_window:
                live = frame.copy()
                cv2.rectangle(live, (int(W / GX), 0), (int(W / GX), H), GREY, 1)  # light grid guide
                for c in range(1, GX):
                    cv2.line(live, (int(c * W / GX), 0), (int(c * W / GX), H), GREY, 1)
                for r in range(1, GY):
                    cv2.line(live, (0, int(r * H / GY)), (W, int(r * H / GY)), GREY, 1)
                draw_corners(live, pts, 1.0)
                cv2.imshow("camera calibration",
                           compose(live, status, status_color, last_saved, last_pts, cover, n, a.shots,
                                   now < flash_until))
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        cap.release()
        if not a.no_window:
            cv2.destroyAllWindows()
    print(f"\n{n} frames in {out}")
    print("coverage (views per region, ## = 3 or more):\n" + cc.coverage_text(cover))
    if (cover < 3).any():
        print("regions with fewer than 3 views (row, col):",
              [tuple(int(v) for v in c) for c in np.argwhere(cover < 3)])
    print("\nnext step:\n  python3 camera_calib.py calibrate " + os.path.relpath(out, HERE) +
          f" --model pinhole --label cam1 --squares {a.squares[0]} {a.squares[1]}"
          f" --square-mm {a.square_mm:g} --marker-mm {a.marker_mm:g}")


if __name__ == "__main__":
    main()
