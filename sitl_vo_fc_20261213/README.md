# SITL test of vo_fc.py --vo-to-fc nav (2026-12-13, ArduCopter SITL 4.8.0)

VO = SITL true position + the VO error recorded on 20261213A cam1 (replay with take-off origin reset,
`track_20261213A_cam1.csv`), 1 photo/s, VO result 0.5 s after the photo. GPS 1 is switched off while
the 13A route (5 legs, 270 m, 50 m height) is flown on the VO alone. Run:
`python3 sitl_vo_fc.py --track sitl_vo_fc_20261213/track_20261213A_cam1.csv --out <dir>`

| folder | sent velocity | speed | result (denied phase, EKF - true) |
|---|---|---|---|
| nav1 | smoothed VO velocity, position moved on with it | 5 m/s | oscillation +-6 m, GPS glitch, EKF failsafe LAND, 78 m off |
| nav2 | Pixhawk's own velocity | 5 m/s | glitch 83 % of the time, EKF drifted 7 m from a correct VO |
| vo_5ms / none_5ms | VO step velocity + EKF change / none (EK3_SRC1_VELXY 0) | 5 m/s | RMS 2.1 / 2.3 m, no glitch |
| **vo** (default) | VO step velocity + EKF change | 1.5 m/s | **RMS 1.30 m, max 2.62 m**, no glitch |
| none | none (EK3_SRC1_VELXY 0) | 1.5 m/s | RMS 1.30 m, max 2.59 m, no glitch |

nav2 / vo / none: VO lost 6 s with GPS 1 on -> back to GPS 1 after 2.5 s, back on VO after 5 new
good steps; GPS 1 off + VO lost -> EKF failsafe LAND after 9.7 s.
Each folder: sitl_log.csv (5 Hz), vo_fc_log.csv (what was sent), statustext.txt, console.txt,
summary.txt, sitl_vo_fc.png.
