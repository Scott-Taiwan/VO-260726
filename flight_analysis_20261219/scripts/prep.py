"""20261219 flight: collect per-shot data for the report and the animation -> traj.pkl
inputs (all in this repo):
  ../VO_vs_GPS1_20261219.csv          per-shot flown VO / real GPS1 / EKF (aligned by shot_time_boot_ms)
  ../replay_newversion_vo_log.csv     the 300 cam1 photos replayed through the NEW vo_fc.py (replay_fix.py)
  ../pixhawk_log18_20261219.bin       Pixhawk log 18 (MODE, MSG, GPS[0])
  ../../photo_obtained/20261219_093042_vo_camboth/vo_fc_log.csv   nav_on as flown
"""
import os, csv, math, pickle
import numpy as np
from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE); ROOT = os.path.dirname(OUT)
RUN = os.path.join(ROOT, "photo_obtained", "20261219_093042_vo_camboth")
UNIX_MINUS_BOOT = 1797643412.67

A = list(csv.DictReader(open(os.path.join(OUT, "VO_vs_GPS1_20261219.csv"), encoding="utf-8-sig")))
f = lambda k: np.array([float(r[k]) if r[k] != "" else np.nan for r in A])
shot = f("shot").astype(int); tb = f("tb"); h = f("h")
gps = np.c_[f("g0_e"), f("g0_n")]; vo = np.c_[f("vo_e"), f("vo_n")]; ekf = np.c_[f("ekf_e"), f("ekf_n")]
err_old = f("err_vo_g0"); err_ekf = f("err_ekf_g0"); spd = f("g0spd"); vo_ok = f("vo_ok").astype(int)
att_yaw = f("att_yaw")

# GPS[0] lat/lon at the first aligned shot = origin of the (n, e) frame above
m = mavutil.mavlink_connection(os.path.join(OUT, "pixhawk_log18_20261219.bin"))
g0 = []; modes = []; msgs = []
MODE_ZH = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 5: "LOITER", 9: "LAND"}
while True:
    x = m.recv_match(type=["GPS", "MODE", "MSG"], blocking=False)
    if x is None:
        break
    t = x.TimeUS / 1e6
    if x.get_type() == "GPS" and x.I == 0 and x.Status >= 3:
        g0.append((t, x.Lat, x.Lng))
    elif x.get_type() == "MODE":
        modes.append((t, MODE_ZH.get(x.Mode, str(x.Mode))))
    elif x.get_type() == "MSG":
        msgs.append((t, x.Message))
g0 = np.array(g0)
lat0 = np.interp(tb[0], g0[:, 0], g0[:, 1]); lon0 = np.interp(tb[0], g0[:, 0], g0[:, 2])
n0, e0 = np.interp(tb[0], tb, gps[:, 1]), np.interp(tb[0], tb, gps[:, 0])
R = 6378137.0
ll2en = lambda la, lo: ((lo - lon0) * math.pi / 180 * R * math.cos(math.radians(lat0)) + e0, (la - lat0) * math.pi / 180 * R + n0)

# new version replay -> same (e, n) frame
B = {int(r["shot"]): r for r in csv.DictReader(open(os.path.join(OUT, "replay_newversion_vo_log.csv"), encoding="utf-8-sig"))}
new = np.full_like(vo, np.nan); err_new = np.full(len(shot), np.nan); new_ok = np.zeros(len(shot), int)
fill = np.zeros(len(shot), int); bridge = np.full(len(shot), np.nan)
for k, s in enumerate(shot):
    r = B.get(int(s))
    if r is None or r["vo_lat"] == "":
        continue
    new[k] = ll2en(float(r["vo_lat"]), float(r["vo_lon"]))
    err_new[k] = float(r["cum_err_m"]) if r["cum_err_m"] != "" else np.nan
    new_ok[k] = int(r["vo_ok"] or 0); fill[k] = 1 if r["fill_north_m"] != "" else 0
    bridge[k] = float(r["yaw_bridge_deg"]) if r["yaw_bridge_deg"] != "" else np.nan
k105 = int(np.where(shot == 105)[0][0])
print("frame check @105: new-version VO vs GPS1 %.2f m (replay cum_err %.2f)" % (np.linalg.norm(new[k105] - gps[k105]), err_new[k105]))
# the replay's own error (vs GPS1) and the frame difference must agree
dd = np.linalg.norm(new - gps, axis=1); ok = ~np.isnan(err_new) & (shot > 105)
print("max |frame err - replay cum_err| after 105: %.2f m" % np.nanmax(np.abs(dd[ok] - err_new[ok])))

# nav_on as flown (vo_fc_log, unix time)
V = list(csv.DictReader(open(os.path.join(RUN, "vo_fc_log.csv"))))
vt = np.array([float(r["t"]) - UNIX_MINUS_BOOT for r in V]); vnav = np.array([int(r["nav_on"]) for r in V])
nav = np.array([vnav[max(0, np.searchsorted(vt, t, "right") - 1)] for t in tb])
mode = []
for t in tb:
    mm = [md for tm, md in modes if tm <= t]
    mode.append(mm[-1] if mm else "（未解鎖）")
shot_at = lambda t: int(shot[max(0, np.searchsorted(tb, t, "right") - 1)])

# photo file for every shot (cam1)
files = {}
for fn in os.listdir(RUN):
    if "_cam1_" in fn and fn.endswith(".png"):
        files[int(fn.split("_")[2])] = fn
pickle.dump(dict(shot=shot, tb=tb, h=h, gps=gps, vo=vo, ekf=ekf, new=new, err_old=err_old, err_new=err_new, err_ekf=err_ekf,
                 spd=spd, vo_ok=vo_ok, new_ok=new_ok, fill=fill, bridge=bridge, att_yaw=att_yaw, nav=nav, mode=np.array(mode),
                 modes=modes, msgs=msgs, files=files, run=RUN, nav_t=vt, nav_v=vnav),
            open(os.path.join(HERE, "traj.pkl"), "wb"))
for t, s in modes:
    print("MODE %.1f s shot %d %s" % (t, shot_at(t), s))
for t, s in msgs:
    if any(w in s for w in ("yaw", "Failsafe", "Glitch", "lane", "Mission")):
        print("MSG  %.1f s shot %d %s" % (t, shot_at(t), s))
on = np.flatnonzero(np.diff(vnav) != 0)
for i in on:
    t = vt[i + 1]; print("NAV  %.1f s -> %d (shot %s)" % (t, vnav[i + 1], shot_at(t) if t >= tb[0] else "<94"))
print("old err: max %.1f m at shot %d, end %.1f" % (np.nanmax(err_old), shot[np.nanargmax(err_old)], err_old[-1]))
print("new err: max %.1f m at shot %d, end %.1f" % (np.nanmax(err_new), shot[np.nanargmax(err_new)], err_new[-1]))
