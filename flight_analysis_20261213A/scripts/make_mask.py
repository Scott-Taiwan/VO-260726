"""cam0 landing-gear mask for 20261213A (polygons from 20261209A/B (same polygons as 20261209B, same airframe) (hand-drawn polygons, 1280x720).
The legs sit further right/lower than in the 20261129 mask, which no longer covers them.
cam1 (77 deg, hard-mounted) has no airframe in view -> all-valid mask."""
import cv2, glob, os, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
R = "C:/Claude-Code/Jetson_drone/gpsless_VO_run1/gpsless_VO_image/photo_obtained/20261213A"
W, H = 1280, 720
polys = [[(315, 335), (405, 335), (450, 720), (295, 720)],      # left leg
         [(1060, 395), (1135, 395), (1130, 720), (985, 720)]]   # right leg
m0 = np.full((H, W), 255, np.uint8)
for p in polys: cv2.fillPoly(m0, [np.array(p, np.int32)], 0)
cv2.imwrite(os.path.join(HERE, "mask_cam0.png"), m0); cv2.imwrite(os.path.join(HERE, "mask_cam1.png"), np.full((H, W), 255, np.uint8))
print(f"cam0 masked {100 * (m0 == 0).mean():.1f}%")
fs = sorted(glob.glob(f"{R}/cam0/*.png"), key=lambda f: int(os.path.basename(f).split("_")[2]))
tiles = []
for f in (fs[3], fs[15], fs[30], fs[60], fs[90], fs[120]):
    img = cv2.imread(f); img[m0 == 0] = (img[m0 == 0] * 0.35 + np.array([0, 0, 170]) * 0.65).astype(np.uint8)
    tiles.append(cv2.resize(img, None, fx=0.4, fy=0.4))
cv2.imwrite(os.path.join(os.path.dirname(HERE), "masks.jpg"), np.vstack([np.hstack(tiles[:3]), np.hstack(tiles[3:])]))
