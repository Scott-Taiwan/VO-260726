"""Why does 20261213A end at shot 230 (50 m, mid-air) instead of at the landing?  -> fig6_truncation_zh.png + truncation.pkl

Evidence used (all from the flight folder):
  * the run log (tee'd stdout) stops at shot 72 (09:06:33, still on the ground), photos + photo_log.csv go on to 194;
  * no "Stopped early by user" / "Finishing the VO queue" / "Done:" line, and the last photos were never renamed by the
    VO thread (cam0 194, cam1 193/194 have no _VO suffix; vo_log.csv has no rows for them) -> the finally: block never ran;
  * the program output that SHOULD have followed shot 72 is rebuilt here line by line (shot lines exactly from
    photo_log.csv, VO lines at the mean VO-line length of the log) and its running total is compared with the
    64 KiB Linux pipe buffer between python3 and tee.
"""
import os, io, re, csv, time, glob, pickle, statistics
from datetime import datetime
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from lens import PH

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
plt.rcParams.update({"font.family": ["Microsoft JhengHei", "DejaVu Sans"], "axes.unicode_minus": False, "font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
logf = glob.glob(f"{PH}/*.log")[0]
log = open(logf, encoding="utf-8", errors="replace").read(); L = log.splitlines()
shot_lines = [l for l in L if re.match(r"\[\s*\d+/\d+\]", l)]; vo_lines = [l for l in L if l.startswith("   VO cam")]
last_log_shot = int(re.match(r"\[\s*(\d+)/", shot_lines[-1]).group(1))
vo_len = statistics.mean(len(l.encode()) + 1 for l in vo_lines)
rows = list(csv.DictReader(open(f"{PH}/photo_log.csv", encoding="utf-8-sig")))
by = {}
for r in rows:
    by.setdefault(int(r["shot"]), []).append(r)
shots = sorted(by); last_shot = shots[-1]
vo = list(csv.DictReader(open(f"{PH}/vo_log.csv", encoding="utf-8-sig")))
vo_by = {}
for r in vo:
    vo_by.setdefault(int(r["shot"]), []).append(r)
# bytes the program wrote to stdout after the last line that reached the log file
pend, cum = [], 0.0
for s in range(last_log_shot + 1, last_shot + 1):
    a = by[s]; nm = "  ".join(r["file"] for r in a)
    line = (f"[{s:2d}/300] {nm}  rel_alt={float(a[0]['rel_alt_m']):.2f}m  gps_dt=0ms (interp)  yawrate=+0dps  "
            f"att_dt=0ms (interp)  gim_dt=0ms (interp)\n")
    cum += len(line.encode()) + vo_len * len(vo_by.get(s - 1, []) if s - 1 > last_log_shot - 1 else [])
    pend.append((s, cum))
vo_after = sum(len(v) for k, v in vo_by.items() if k >= last_log_shot)
total = sum(len(("[%2d/300] " % s + "  ".join(r["file"] for r in by[s]) +
                 "  rel_alt=00.00m  gps_dt=0ms (interp)  yawrate=+0dps  att_dt=0ms (interp)  gim_dt=0ms (interp)\n").encode())
            for s in range(last_log_shot + 1, last_shot + 1)) + vo_len * vo_after
t = {s: datetime.fromisoformat(by[s][0]["time"]) for s in shots}
alt = {s: float(by[s][0]["rel_alt_m"]) for s in shots}
unnamed = sorted(os.path.basename(f) for c in (0, 1) for f in glob.glob(f"{PH}/cam{c}/PHOTO_*.png") if "_VO" not in os.path.basename(f))
F = dict(log_file=os.path.basename(logf), log_bytes=len(log.encode()), last_log_shot=last_log_shot,
         last_log_time=t[last_log_shot].strftime("%H:%M:%S"), last_shot=last_shot, last_time=t[last_shot].strftime("%H:%M:%S"),
         last_alt=alt[last_shot], vo_line_bytes=round(vo_len, 1), vo_rows_after=vo_after, missing_bytes=int(round(total)),
         pipe=65536, unnamed=unnamed, has_done=("Done:" in log), has_stop=("Stopped early" in log),
         takeoff_shot=min(s for s in shots if alt[s] > 1.0), shots_planned=300,
         vo_last={c: max(int(r["shot"]) for r in vo if r["cam"] == c) for c in ("0", "1")})
print(F)
pickle.dump(F, open(os.path.join(HERE, "truncation.pkl"), "wb"))

fig, ax = plt.subplots(figsize=(13, 4.4))
ss = np.array(shots); ax.fill_between(ss, [alt[s] for s in ss], color="0.6", alpha=0.25, label="相對高度 (m)（photo_log.csv）")
ax.set_ylabel("相對高度 (m)"); ax.set_ylim(0, 75); ax.set_xlabel("相片序號 (shot)")
ax.axvspan(last_log_shot, last_shot, color="tab:red", alpha=0.06)
ax.axvline(last_log_shot, color="tab:red", lw=1.2, ls="--"); ax.axvline(last_shot, color="k", lw=1.4)
ax.text(last_log_shot + 1, 71, f"log 檔最後一行：shot {last_log_shot}（{F["last_log_time"]}，{alt[last_log_shot]:.0f} m）\n→ 之後的輸出卡在管線裡，沒寫進 log",
        fontsize=9, color="tab:red", va="top")
ax.text(last_shot - 1, 71, f"程式停住：shot {last_shot}\n（{F['last_time']}，{F['last_alt']:.0f} m 空中）", fontsize=9, ha="right", va="top")
a2 = ax.twinx(); ps, pc = np.array(pend).T
a2.plot(ps, pc / 1024, "-", color="tab:red", lw=2.2, label="累積未寫入 log 的輸出量 (KiB)")
a2.axhline(64, color="tab:red", lw=1, ls=":"); a2.text(ss[0] + 1, 64.8, "Linux 管線緩衝區 64 KiB", color="tab:red", fontsize=9)
a2.set_ylim(0, 75); a2.set_ylabel("KiB", color="tab:red"); a2.grid(False)
h1, l1 = ax.get_legend_handles_labels(); h2, l2 = a2.get_legend_handles_labels()
ax.legend(h1 + h2, l1 + l2, loc="center left", fontsize=9)
ax.set_title(f"紀錄為何停在 {F['last_alt']:.0f} m 空中：終端機停止讀取 → tee 卡住 → python 的 print() 填滿 64 KiB 管線後被卡住 → 拍照迴圈停止",
             fontsize=11.5, fontweight="bold")
fig.tight_layout()
buf = io.BytesIO(); fig.savefig(buf, dpi=150, format="png", bbox_inches="tight", pad_inches=0.08); plt.close(fig)
for i in range(20):
    try:
        open(os.path.join(OUT, "fig6_truncation_zh.png"), "wb").write(buf.getvalue()); break
    except OSError:
        time.sleep(0.5)
print("ok")
