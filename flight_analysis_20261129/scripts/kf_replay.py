"""Causal replay of the 20261129 cam1 photos through kf_vo.KeyframeVO (exactly as in flight:
one frame at a time, altitude = Pixhawk relative altitude of that frame, no GPS input).

usage: python kf_replay.py <f_px> <tag> [tilt_sigma_deg]
writes scripts/kf_<tag>.json
"""
import glob, json, os, sys, time
import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..")))          # gpsless_VO_image/
from kf_vo import KeyframeVO  # noqa: E402

PH = "C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/photo_obtained/20261129_result/cam1"


def parse(fn):
    b = os.path.basename(fn)[:-4].split("_")
    return int(b[2]), b[1], float(b[4]), float(b[5]), float(b[6][:-1])


if __name__ == "__main__":
    f = float(sys.argv[1]); tag = sys.argv[2]
    tilt = float(sys.argv[3]) if len(sys.argv) > 3 and sys.argv[3] != "none" else None
    files = sorted(glob.glob(f"{PH}/*_cam1_*.png"), key=lambda p: parse(p)[0])
    age = int(os.environ["KF_MAX_REF_AGE"]) if os.environ.get("KF_MAX_REF_AGE") else None
    vo = KeyframeVO(f_px=f, tilt_sigma_deg=tilt, max_ref_age=age)
    out = []
    t_start = time.perf_counter()
    for k, fn in enumerate(files):
        shot, ts, lat, lon, h = parse(fn)
        gray = cv2.imread(fn, cv2.IMREAD_GRAYSCALE)
        r = vo.update(gray, h, t=float(k))          # photos are 1 s apart (timestamps in name are 1 s resolution)
        r.update(shot=shot, file=os.path.basename(fn), lat=lat, lon=lon, rel_alt=h)
        out.append(r)
        print(f"{shot:3d} h={h:5.1f} {r['status']:15s} x={r['x']:8.2f} y={r['y']:8.2f} tilt={r['tilt_deg']:5.1f} "
              f"pts={r['n_points']:4d} refs={r['refs']} hacc={r['hacc']:.1f} {r['ms']:.0f} ms", flush=True)
    json.dump(dict(f_px=f, tilt_sigma_deg=tilt, wall_s=time.perf_counter() - t_start, frames=out),
              open(os.path.join(HERE, f"kf_{tag}.json"), "w"))
