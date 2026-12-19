# SITL test of the review_1219 vo_fc.py fixes (2026-12-19, ArduCopter SITL, Windows)

Review: ChatGPT `review_1219/審查.md` (5 risks of `--vo-to-fc nav`). Same set-up as `../sitl_vo_fc_20261219/`:
VO = SITL true position + the 20261213A cam1 VO error, 1 photo/s, VO 0.5 s after the photo, 1.5 m/s, 50 m.
`sitl_vo_fc.py` now runs `vo_fc.fc_check()` first (as on the Jetson), prints `CHECK PASS/FAIL` lines and a
`RESULTS` summary, and restores through `fc.stop()` while the link is still read.

| folder | command extra | result |
|---|---|---|
| `new_default/` | (none) | 8/8 PASS. denied EKF - true RMS 1.26 m, max 2.41 m, no glitch; home 1.54 m; fallback stays GPS 1; lost: LAND after 3.1 s; end: GPS_PRIMARY 0, GPS_AUTO_SWITCH 1 back |
| `new_gps1off/` | `--gps1-off-ground-s 30` (SITL boots with GPS 1 off) | 9/9 PASS. 30 s on the ground with only the VO: **EKF horizontal position none** (GPS_AUTO_SWITCH 0 from the start), then GPS 1 on, normal flight |
| `old_gps1off/` | same, `--fc-module` = vo_fc.py of 7226800 (before the fixes) | **FAIL**: EKF horizontal position **from the VO (GPS 2)** on the ground: GPS_AUTO_SWITCH 1 took the VO by itself (review risk 1, reproduced) |
| `new_drop_leftover/` | `--drop-param-s 8 --param GPS_PRIMARY 1 --param GPS_AUTO_SWITCH 0` | 8/8 PASS. Start: leftover GPS_PRIMARY 1 / AUTO_SWITCH 0 detected and corrected before sending; nav request: 11 PARAM_SETs dropped for 8 s, "NOT confirmed after 10 sends, still trying", confirmed after the drop (old code gave up after 10); end: restored to 0 / 1 |

Finding on the way: GPS2 reporting **no fix** before nav (first idea for risk 1) makes ArduPilot refuse to arm
(`PreArm: GPS 2: Bad fix`). So nav mode keeps the 3D fix and sets GPS_AUTO_SWITCH 0 + GPS_PRIMARY 0 at the start
instead; nav = GPS_PRIMARY 1, back = 0; the start values are restored (and confirmed) at the end.

Not tested in SITL (offline test with a fake Pixhawk instead): no PARAM_VALUE for the back-to-GPS-1 request,
GPS_INPUT exceptions, filled-step timeout, the vmax on the final velocity, the EKF-origin block. SITL has no images:
stale attitude / height and the origin re-take were checked by the 20261219 photo replay only for "no change".

Each folder: console.txt, sitl_log.csv, vo_fc_log.csv (new columns obs_age_s, engaged, fc_primary, fc_auto_switch),
statustext.txt, sitl_vo_fc.png.
