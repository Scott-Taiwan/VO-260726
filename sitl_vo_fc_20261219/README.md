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

## Step speed limit (`--fc-vlim`, added after the 20261219 second LAND)

vo_fc.py now limits the VO velocity sent to the Pixhawk: at most `--fc-vlim` + `--fc-vlim-rel` * |v| m/s
(default 3.0 + 0.3 * speed) away from the Pixhawk's own velocity at the middle of the VO step (= the EKF velocity
innovation), and at most `--fc-vmax` (15 m/s); the part cut off is added to the reported speed accuracy. The
position is not changed. `sitl_vo_fc.py` got `--fc-vlim/--fc-vlim-rel/--fc-vmax` and `--spike-steps N,N,..
--spike-m M --spike-deg D` (VO outliers: denied-phase photo N's step + M m towards D deg, kept in the VO as a real
outlier would be).

| run (folder) | command extra | result |
|---|---|---|
| `vlim_default/` | (none: limit on) | all checks OK; denied EKF - true RMS 1.20 m, max 2.19 m, no glitch; home 1.48 m; fallback stays GPS 1; lost: LAND after 3.0 s. Limit used 0 times in 920 nav sends |
| `spike_vlim_off/` | `--spike-steps 30,31,33 --spike-m 6 --fc-vlim 0` | after the 2nd outlier "EKF variance: over thresholds" -> **EKF Failsafe: changed to Land Mode**, wp 2 not reached (= the 20261219 LAND 2) |
| `spike_vlim_on/` | `--spike-steps 30,31,33 --spike-m 6` | **no LAND**: all 5 waypoints, home, fallback and lost checks as normal; but the route is flown 18 m off (3 x 6 m outliers stay in the VO), EKF GPS glitch 81 % of the denied phase, EKF - true peak 30.8 m |

The limit stops the failsafe, not the outlier's position error. Instances: `--instance 1/2 --connect
tcp:127.0.0.1:5770/5780` to run several at once.
