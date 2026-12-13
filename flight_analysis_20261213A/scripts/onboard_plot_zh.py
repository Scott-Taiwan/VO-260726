"""fig5_onboard_zh.png: Jetson onboard VO (both cameras, image heading = what was sent to Mission Planner, and the
same steps with the compass heading) - RAW output, no GPS alignment - vs GPS and the offline H result."""
import os, io, time, pickle
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
plt.rcParams.update({"font.family": ["Microsoft JhengHei", "DejaVu Sans"], "axes.unicode_minus": False, "font.size": 10, "axes.grid": True, "grid.alpha": 0.3})
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb")); gps, alt, res = T["gps"], T["alt"], T["res"]
S = {s["variant"]: s for s in T["summ"]}; sh = np.array([m["shot"] for m in T["meta"]])
J = pickle.load(open(os.path.join(HERE, "onboard.pkl"), "rb")); js = {k: v["summ"] for k, v in J.items()}
runs = [(f"Jetson cam1 影像航向（送 MP 的值）  RMSE {js['Jimg_cam1']['rmse_raw_m']} m，終點 {js['Jimg_cam1']['end_raw_m']} m", J["Jimg_cam1"]["raw"], J["Jimg_cam1"]["err_raw"], "#2ca02c", "-", 2.2),
        (f"Jetson cam1 同位移改用羅盤航向  RMSE {js['Jcmp_cam1']['rmse_raw_m']} m，終點 {js['Jcmp_cam1']['end_raw_m']} m", J["Jcmp_cam1"]["raw"], J["Jcmp_cam1"]["err_raw"], "#ff7f0e", "--", 1.6),
        (f"Jetson cam0 影像航向（安裝 yaw 0°）  RMSE {js['Jimg_cam0']['rmse_raw_m']} m，終點 {js['Jimg_cam0']['end_raw_m']} m", J["Jimg_cam0"]["raw"], J["Jimg_cam0"]["err_raw"], "#1f77b4", "-.", 1.6),
        (f"離線 H cam1（第 1 段 GPS 對齊）  RMSE {S['H_cam1']['rmse_m']} m，終點 {S['H_cam1']['end_m']} m", res["H_cam1"]["vo"], res["H_cam1"]["err"], "#d62728", "-", 1.1)]
fig = plt.figure(figsize=(15, 7.6))
gs_ = fig.add_gridspec(2, 2, width_ratios=[1.1, 1], height_ratios=[1.2, 1])
ax = fig.add_subplot(gs_[:, 0]); ax.plot(*gps.T, "-", color="k", lw=4, alpha=0.45, label=f"GPS 真值（航程 {S['H_cam1']['gps_path_m']} m）")
for nm, v, e, c, ls, lw in runs:
    ax.plot(*v.T, ls, color=c, lw=lw, label=nm)
    kl = np.where(~np.isnan(v).any(1))[0][-1]; ax.plot(*v[kl], "s", color=c, ms=7, mec="k")
ax.plot(*gps[-1], "D", color="k", ms=8)
ax.plot(0, 0, "o", ms=12, mfc="limegreen", mec="k", label="起飛點")
ax.set_aspect("equal"); ax.set_xlabel("東 (m)"); ax.set_ylabel("北 (m)"); ax.legend(fontsize=8.6, loc="upper center", bbox_to_anchor=(0.5, -0.09))
ax.set_title("Jetson 機上即時 VO 原始輸出（未用 GPS 對齊）", fontweight="bold", fontsize=12)
ax = fig.add_subplot(gs_[0, 1])
for nm, v, e, c, ls, lw in runs:
    ax.plot(sh, e, ls, color=c, lw=lw, label=nm.split("  ")[0])
a2 = ax.twinx(); a2.fill_between(sh, alt, color="0.6", alpha=0.12); a2.set_ylim(0, 60); a2.grid(False); a2.set_ylabel("相對高度 (m)", color="0.4")
ka = js["Jimg_cam1"]["anchor_shot"]; ax.axvline(ka, color="#2ca02c", lw=0.8, ls=":")
ax.text(ka + 1, 5.6, f"航向錨定 shot {ka}", fontsize=8, color="#2ca02c", va="top")
ax.set_ylim(0, 15); ax.set_ylabel("與 GPS 位置誤差 (m)"); ax.legend(fontsize=8.3, loc="upper left")
ax.set_title(f"位置誤差（每張處理 {js['Jimg_cam1']['ms_median']:.0f} ms 中位數）", fontweight="bold")
ax = fig.add_subplot(gs_[1, 1], sharex=ax)
yaw = np.array([m["yaw"] for m in T["meta"]])
ax.plot(sh, yaw, "-", color="0.45", lw=1.2, label="羅盤 yaw（Pixhawk）")
ax.plot(sh, J["Jimg_cam1"]["head"], "-", color="#2ca02c", lw=1.8, label="Jetson cam1 影像航向")
ax.plot(sh, J["Jimg_cam0"]["head"], "-.", color="#1f77b4", lw=1.3, label="Jetson cam0 影像航向")
ax.set_ylim(236, 262); ax.set_xlabel("相片序號 (shot)"); ax.set_ylabel("航向 (°)"); ax.legend(fontsize=8.5, loc="upper left", ncol=3)
ax.set_title("航向：第 1 段轉彎（shot 119）後羅盤比 cam1 影像航向少約 5°", fontweight="bold")
fig.suptitle("2026-12-13 第 A 趟 – Jetson 即時 VO（heading=image，cam1 安裝 yaw −7°，cam0 0°）", fontsize=14, fontweight="bold")
fig.tight_layout()
buf = io.BytesIO(); fig.savefig(buf, dpi=150, format="png", bbox_inches="tight", pad_inches=0.08)
for i in range(20):
    try:
        open(os.path.join(OUT, "fig5_onboard_zh.png"), "wb").write(buf.getvalue()); break
    except OSError:
        time.sleep(0.5)
print("ok")
