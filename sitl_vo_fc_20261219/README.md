# SITL test of the 20261219 vo_fc.py fixes (2026-12-19, ArduCopter SITL, Windows)

Same set-up as `sitl_vo_fc_20261213/`: VO = SITL true position + the VO error recorded on 20261213A cam1
(`../sitl_vo_fc_20261213/track_20261213A_cam1.csv`), 1 photo/s, VO result 0.5 s after the photo, 1.5 m/s, 50 m.
`sitl_vo_fc.py` now passes `takeoff` and an emulated heading-anchor lock (20 VO steps >= 10 m high and >= 1 m/s,
as vo_core) to `FcGpsSender`, flies the route on GPS 1 until vo_fc takes the VO (new phase `anchor`), then
switches GPS 1 off. Run:
`python3 sitl_vo_fc.py --track sitl_vo_fc_20261213/track_20261213A_cam1.csv --out <dir> [--fc-renav]`

| check | default | --fc-renav |
|---|---|---|
| ground (15 s, VO good): no nav switch | OK | OK |
| climb to 50 m: nav waits (anchor 0/20) | OK | OK |
| anchor locks on the route (GPS 1), then nav ON | OK, 48 good steps after take-off | OK |
| denied (VO alone, 5 waypoints): EKF - true | RMS 1.23 m, max 2.49 m, no glitch | RMS 1.22 m, max 2.30 m |
| home: true distance from the take-off point | 1.54 m | (similar) |
| fallback: VO cut 6 s with GPS 1 on | back to GPS 1 after 2.5 s, VO back -> **stays GPS 1** | back to GPS 1, VO back -> VO again |
| lost: GPS 1 off + VO cut | EKF failsafe LAND after 3.0 s, landed | LAND after 9.6 s, landed |

For comparison, 20261213 `vo` (nav during the climb): denied RMS 1.30 m, max 2.62 m.

Not tested here (SITL has no images): the VO origin from GPS 1 and the gyro yaw bridge. Those were checked
offline against the 20261219 flight log (see `../flight_analysis_20261219/`).

Each folder: console.txt, sitl_log.csv (5 Hz), vo_fc_log.csv (what was sent), statustext.txt, sitl_vo_fc.png.
