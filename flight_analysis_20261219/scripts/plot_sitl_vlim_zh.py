"""SITL 單步速度上限測試圖（繁體中文）：拒止段注入 3 張 VO 跳點（denied photo 30/31/33，各 6 m 往西），
--fc-vlim 0（關閉）vs 預設（開啟）。讀 ../../sitl_vo_fc_20261219/spike_vlim_off|on/sitl_log.csv -> ../fig5_sitl_vlim_zh.png"""
import os, csv, math
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]; plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE); ROOT = os.path.dirname(OUT)
C_OFF, C_ON, INK, INK2 = "#f47230", "#257de0", "#191919", "#666666"
f = lambda x: float(x) if x not in ("", None) else math.nan


def load(name):
    rr = [r for r in csv.DictReader(open(os.path.join(ROOT, "sitl_vo_fc_20261219", name, "sitl_log.csv"))) if r["armed"] == "1"]
    t = [f(r["t"]) for r in rr]
    err = [math.hypot(f(r["ekf_n"]) - f(r["true_n"]), f(r["ekf_e"]) - f(r["true_e"])) for r in rr]
    alt = [f(r["rel_alt"]) for r in rr]
    land = next((f(r["t"]) for r in rr if r["mode"] == "LAND" and r["phase"] in ("denied", "home")), None)
    d0 = next(f(r["t"]) for r in rr if r["phase"] == "denied")
    return t, err, alt, land, d0


R = {"off": load("spike_vlim_off"), "on": load("spike_vlim_on")}
fig, (a, b) = plt.subplots(2, 1, figsize=(12, 6.2), sharex=True)
for k, c, lbl in (("off", C_OFF, "速度上限關閉（--fc-vlim 0，舊版行為）"), ("on", C_ON, "速度上限開啟（新版預設 3.0 + 0.3 × 速度）")):
    t, err, alt, land, d0 = R[k]
    a.plot(t, alt, "-", color=c, lw=2, label=lbl)
    b.plot(t, err, "-", color=c, lw=2, label=lbl)
    if land:
        a.annotate("EKF Failsafe → LAND", (land, 50), (land + 12, 30), fontsize=9.5, color=INK,
                   arrowprops=dict(arrowstyle="->", color=INK2))
t_sp = 126.5                                          # spikes: denied photos 30/31/33 (console: 127-131 s)
for a_ in (a, b):
    a_.axvspan(t_sp, t_sp + 4, color="#999999", alpha=0.18, lw=0)
    a_.grid(alpha=0.25)
    for s in a_.spines.values():
        s.set_color("#cccccc")
a.text(t_sp - 2, 8, "注入 3 張 VO 跳點（各 6 m 往西）→", fontsize=9, color=INK2, ha="right")
b.annotate("GPS 1 重新開啟（fallback 測試）", (281, 18), (225, 27), fontsize=9, color=INK2, arrowprops=dict(arrowstyle="->", color=INK2))
a.set_ylabel("高度 (m)", color=INK2); a.set_ylim(0, 60); a.legend(loc="lower right", fontsize=9)
b.set_ylabel("EKF 位置 − 真值 (m)", color=INK2); b.set_xlabel("SITL 時間 (s)", color=INK2); b.set_ylim(0, 35)
b.text(0.99, 0.95, "開啟時：不降落、航線飛完；但 VO 位置帶著 3 × 6 = 18 m 的跳點誤差（VO 本身的錯，速度上限不會消除）",
       transform=b.transAxes, ha="right", va="top", fontsize=9, color=INK)
a.set_title("SITL：拒止段（只有 VO）注入單張照片 VO 跳點，重現 20261219 第 2 次自動降落", fontsize=11.5, color=INK)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig5_sitl_vlim_zh.png"), dpi=130)
print("ok", {k: (v[3], v[4]) for k, v in R.items()})
