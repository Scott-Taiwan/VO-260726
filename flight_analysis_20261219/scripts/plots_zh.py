"""20261219 報告用圖（繁體中文）：fig3 實飛 vs 新版重播（航跡＋誤差），fig4 飛行時間軸（高度／模式／導航來源）。需先跑 prep.py"""
import os, pickle
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]; plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
shot, gps, vo, new, h, nav, mode = T["shot"], T["gps"], T["vo"], T["new"], T["h"], T["nav"], T["mode"]
eo, en = T["err_old"], T["err_new"]
C_GPS, C_OLD, C_NEW, INK, INK2 = "#257de0", "#f47230", "#00b894", "#191919", "#666666"


def clean(a):
    a.grid(alpha=0.25)
    for s in a.spines.values():
        s.set_color("#cccccc")
    a.tick_params(colors=INK2)


def nav_spans(a):
    on = None
    for k in range(len(shot)):
        if nav[k] and on is None:
            on = shot[k]
        if (not nav[k] or k == len(shot) - 1) and on is not None:
            a.axvspan(on, shot[k], color=C_OLD, alpha=0.09, lw=0); on = None


# ---- fig3
fig, (a, b) = plt.subplots(1, 2, figsize=(13, 5.6), gridspec_kw=dict(width_ratios=[1, 1.15]))
a.plot(*gps.T, "-", color=C_GPS, lw=2.4, label="真實 GPS 1")
a.plot(*vo.T, "-", color=C_OLD, lw=1.8, label="實飛 VO（舊版，送給 Pixhawk）")
a.plot(*new.T, "-", color=C_NEW, lw=1.8, label="新版 vo_fc 重播 VO")
a.plot(0, 0, "^", ms=10, mfc="white", mec=INK, mew=1.5, label="起飛點")
for arr, c in ((gps, C_GPS), (vo, C_OLD), (new, C_NEW)):
    a.plot(*arr[-1], "o", ms=8, color=c, mec="white", mew=1.5)
a.set_aspect("equal", adjustable="datalim"); a.set_xlabel("東 (m)", color=INK2); a.set_ylabel("北 (m)", color=INK2)
a.legend(loc="upper left", fontsize=8.5); a.set_title("航跡（起飛點為原點）", fontsize=11, color=INK); clean(a)
nav_spans(b)
b.plot(shot, eo, "-", color=C_OLD, lw=1.8, label="實飛 VO 與 GPS1 距離")
b.plot(shot, en, "-", color=C_NEW, lw=1.8, label="新版重播 VO 與 GPS1 距離")
for s0, lbl in ((112, "nav ON"), (147, "yaw reset"), (159, "LAND 1"), (242, "LAND 2"), (256, "GPS1"), (276, "自動重新接管")):
    yl = 118 if s0 in (242, 256) else 197
    b.axvline(s0, color=INK2, lw=0.9, ls="--"); b.text(s0 + 1, yl, lbl, fontsize=8, color=INK2, va="top", rotation=90)
for s0 in (200, 250):
    k = int(np.where(shot == s0)[0][0])
    b.annotate(f"{en[k]:.0f} m", (s0, en[k]), (s0 + 2, en[k] + 18), fontsize=8.5, color=INK, arrowprops=dict(arrowstyle="-", color=INK2, lw=0.7))
    b.annotate(f"{eo[k]:.0f} m", (s0, eo[k]), (s0 - 16, eo[k] + 12), fontsize=8.5, color=INK, arrowprops=dict(arrowstyle="-", color=INK2, lw=0.7))
b.set_xlim(shot[0], shot[-1]); b.set_ylim(0, 200); b.set_xlabel("相片序號 shot（淺橘底 = 實飛時 Pixhawk 以 VO 導航）", color=INK2)
b.set_ylabel("與真實 GPS1 的位置誤差 (m)", color=INK2); b.legend(loc="upper left", fontsize=8.5, bbox_to_anchor=(0.0, 0.86))
b.set_title("位置誤差（同一批 300 張 cam1 照片）", fontsize=11, color=INK); clean(b)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig3_old_vs_new_zh.png"), dpi=130); plt.close(fig)

# ---- fig4 timeline
fig, a = plt.subplots(figsize=(13, 4.2))
MC = {"STABILIZE": "#e8e8e8", "AUTO": "#cfe2f7", "LAND": "#f9d3c0", "ALT_HOLD": "#e0e0e0", "LOITER": "#c9efe5"}
k0 = 0
for k in range(1, len(shot) + 1):
    if k == len(shot) or mode[k] != mode[k0]:
        a.axvspan(shot[k0], shot[min(k, len(shot) - 1)], ymin=0.9, ymax=1.0, color=MC.get(mode[k0], "#eee"), lw=0)
        a.text((shot[k0] + shot[min(k, len(shot) - 1)]) / 2, 74, mode[k0], ha="center", va="center", fontsize=8.5, color=INK)
        k0 = k
nav_spans(a)
a.plot(shot, h, "-", color=INK, lw=1.8, label="相對高度 (m)")
fail = T["vo_ok"] == 0
a.plot(shot[fail], np.full(fail.sum(), 1.5), "|", color=C_OLD, ms=9, mew=1.5, label="實飛 VO 失敗的照片")
EV = [(105, "原點重設\n切 GPS1"), (112, "nav ON\nEKF 跳 11 m"), (114, "GPS\nGlitch"), (146, "yaw\nreset"), (159, "LAND 1"),
      (192, "手動\nALT_HOLD"), (242, "LAND 2"), (256, "切 GPS1\n跳 124 m"), (276, "自動接管\n跳 63 m"), (287, "切 GPS1"), (296, "翻倒")]
for i, (s0, lbl) in enumerate(EV):
    k = int(np.where(shot == s0)[0][0]); y = 40 + 11 * (i % 2)
    a.annotate(lbl, (s0, h[k]), (s0, y + (12 if s0 in (159, 242) else 0)), ha="center", fontsize=7.8, color=INK,
               arrowprops=dict(arrowstyle="-", color=INK2, lw=0.7))
a.set_xlim(shot[0], shot[-1]); a.set_ylim(0, 80); a.set_xlabel("相片序號 shot（淺橘底 = Pixhawk 以 VO 導航；上方色帶 = 飛行模式）", color=INK2)
a.set_ylabel("高度 (m)", color=INK2); a.legend(loc="upper left", fontsize=8.5, bbox_to_anchor=(0.0, 0.88)); clean(a)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig4_timeline_zh.png"), dpi=130); plt.close(fig)
print("figs done")
