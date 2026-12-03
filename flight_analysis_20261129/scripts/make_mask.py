"""cam0 landing-gear mask (hand-drawn polygons, 1280x720) for the 20261129 airframe setup; cam1 has no gear in view."""
import cv2, glob, sys, os, numpy as np
R = r"C:\Claude-Code\Jetson_drone\gpsless_VO_run1\gpsless_VO_image\photo_obtained\20261129_result"
W, H = 1280, 720
polys = [
    [(245, 150), (365, 150), (375, 720), (235, 720)],            # left leg (vertical)
    [(0, 520), (330, 420), (360, 560), (0, 720)],                # left arm (diagonal)
    [(1080, 260), (1200, 260), (1200, 720), (1010, 720)],        # right leg
    [(1040, 540), (1280, 560), (1280, 720), (1000, 720)],        # right arm
]
m0 = np.full((H, W), 255, np.uint8)
for p in polys: cv2.fillPoly(m0, [np.array(p, np.int32)], 0)
cv2.imwrite("mask_cam0.png", m0); cv2.imwrite("mask_cam1.png", np.full((H, W), 255, np.uint8))
print(f"cam0 masked {100 * (m0 == 0).mean():.1f}%")
fs = sorted(glob.glob(f"{R}/cam0/*.png"), key=lambda f: int(os.path.basename(f).split("_")[2]))
tiles = []
for f in [fs[20], fs[100], fs[180]]:
    img = cv2.imread(f); img[m0 == 0] = (img[m0 == 0] * 0.35 + np.array([0, 0, 170]) * 0.65).astype(np.uint8)
    tiles.append(cv2.resize(img, None, fx=0.4, fy=0.4))
cv2.imwrite(sys.argv[1] + "/masks.jpg", np.hstack(tiles))
