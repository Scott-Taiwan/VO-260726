"""Stage 3 (20261129): path diagrams (VO vs GPS, with altitude), 3D view, comparison figure."""
import json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
T = json.load(open(os.path.join(HERE, "traj.json")))
gps = np.array(T["gps"]); baro = np.array(T["baro"]); shots = np.array([m["shot"] for m in T["meta"]])
S = {s["variant"]: s for s in T["summ"]}; n = len(shots); half = n // 2
NAME = {"cam0": "cam0 (166° 廣角)", "cam1": "cam1 (77°)", "fused": "雙鏡頭融合 (cam0+cam1 平均)"}


def path_ax(ax, v, every=10, links=True):
    r = T["res"][v]; vo = np.array(r["vo_init"]); src = r["src"]
    ax.plot(*gps.T, "-", color="black", lw=3, alpha=0.55, zorder=2, label="GPS 真值 (Pixhawk)")
    if links:
        for i in range(0, n, 5):
            ax.plot([vo[i, 0], gps[i, 0]], [vo[i, 1], gps[i, 1]], "-", color="0.6", lw=0.6, zorder=1)
    seg = np.stack([vo[:-1], vo[1:]], axis=1)
    lc = LineCollection(seg, cmap="viridis", linewidths=2, zorder=3); lc.set_array(shots[:-1].astype(float)); ax.add_collection(lc)
    fails = [i for i, s in enumerate(src) if s == "FAIL"]
    if fails:
        ax.scatter(vo[fails, 0], vo[fails, 1], marker="x", c="red", s=50, zorder=5, label=f"配對失敗 ({len(fails)})")
    for i in list(range(0, n, every)) + [n - 1]:
        ax.annotate(str(shots[i]), vo[i], fontsize=7.5, color="0.15", xytext=(3, 3), textcoords="offset points", zorder=6,
                    bbox=dict(boxstyle="round,pad=0.1", fc="white", ec="none", alpha=0.7))
        ax.annotate(str(shots[i]), gps[i], fontsize=7, color="0.45", xytext=(-3, -9), textcoords="offset points", zorder=6)
    ax.plot(0, 0, "o", ms=12, mfc="limegreen", mec="k", zorder=7, label=f"起點 Home (shot {shots[0]})")
    ax.plot(*vo[-1], "s", ms=10, mfc="orange", mec="k", zorder=7, label=f"VO 終點 (誤差 {S[v]['init_end_m']} m)")
    ax.plot(*gps[-1], "D", ms=8, mfc="white", mec="k", zorder=7, label="GPS 降落點")
    ax.set_aspect("equal"); ax.autoscale(); ax.margins(0.06); ax.grid(alpha=0.3)
    ax.set_xlabel("東 E (m)"); ax.set_ylabel("北 N (m)")
    return lc


def path_figure(key, v):
    fig = plt.figure(figsize=(15, 8.2))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1], left=0.05, right=0.97, top=0.9, bottom=0.07, wspace=0.18, hspace=0.32)
    ax = fig.add_subplot(gs[:, 0]); axh = fig.add_subplot(gs[0, 1]); axe = fig.add_subplot(gs[1, 1])
    lc = path_ax(ax, v)
    cb = fig.colorbar(lc, ax=ax, fraction=0.03, pad=0.01); cb.set_label("相片序號 (shot)")
    ax.legend(loc="best", fontsize=8.5)
    ax.set_title("VO 航跡 vs GPS（灰線 = 每 5 張的位置誤差）", fontsize=11)
    # altitude
    r = T["res"][v]; s = S[v]
    vis = T["res"][v.replace("baro", "vision")]["alt"]
    axh.plot(shots, baro, "-", color="tab:blue", lw=2.2, label="Pixhawk 相對高度（本次計算使用）")
    axh.plot(shots, vis, "--", color="tab:purple", lw=1.2, label="純影像推算高度（11/21 方法，僅供比較）")
    axh.set_ylabel("高度 (m)"); axh.grid(alpha=0.3); axh.legend(fontsize=8, loc="lower center")
    axh.set_title("高度剖面", fontsize=11); axh.set_xlim(shots[0], shots[-1])
    # error
    e = np.array(r["err_init"]); eb = np.array(r["err_best"])
    axe.plot(shots, e, "-", color="tab:red", lw=1.8, label=f"起始段對齊  RMSE {s['init_rmse_m']} m")
    axe.plot(shots, eb, "-", color="0.5", lw=1, label=f"全程最佳對齊  RMSE {s['best_rmse_m']} m")
    axe.axvline(shots[half], color="0.4", ls=":", lw=1); axe.text(shots[half] + 1, axe.get_ylim()[1] * 0.92, "← 校正段 | 驗證段 →", fontsize=8, color="0.3")
    axe.set_xlabel("相片序號 (shot)"); axe.set_ylabel("與 GPS 距離 (m)"); axe.grid(alpha=0.3); axe.legend(fontsize=8, loc="upper left")
    axe.set_title("位置誤差", fontsize=11); axe.set_xlim(shots[0], shots[-1])
    txt = (f"GPS 路徑 {s['gps_path_m']} m｜VO 路徑 {s['vo_path_m']} m\n終點誤差 {s['init_end_m']} m（{s['init_end_pct']}% 飛行距離）\n"
           f"最大誤差 {s['init_max_m']} m｜成功配對 {s['ok']}/{s['pairs']}")
    axe.text(0.98, 0.04, txt, transform=axe.transAxes, fontsize=8.5, ha="right", va="bottom", bbox=dict(boxstyle="round", fc="white", ec="0.7"))
    k = f"，焦距校正係數 ÷{s['scale_k']}" if s["scale_k"] != "avg" else "（兩鏡頭各自校正後平均）"
    fig.suptitle(f"2026-11-29  50 m — {NAME[key]}  VO 估算航跡（Pixhawk 高度{k}）", fontsize=14, fontweight="bold")
    fn = os.path.join(OUT, f"VO_path_F3_{key}.png"); fig.savefig(fn, dpi=150); plt.close(fig); print(fn)


def fig3d():
    fig = plt.figure(figsize=(13, 8.5)); ax = fig.add_subplot(projection="3d")
    ax.plot(gps[:, 0], gps[:, 1], baro, "-", color="black", lw=3, alpha=0.6, label="GPS + Pixhawk 高度（真值）")
    for v, c, lab in [("cam1_baro_calib", "tab:blue", "VO cam1"), ("fused_baro_calib", "tab:green", "VO 雙鏡頭融合")]:
        vo = np.array(T["res"][v]["vo_init"]); ax.plot(vo[:, 0], vo[:, 1], baro, "-", color=c, lw=1.6, label=lab)
    ax.plot(gps[:, 0], gps[:, 1], np.zeros(n), "-", color="0.6", lw=1, label="GPS 地面投影")
    for i in range(0, n, 20):
        ax.text(gps[i, 0], gps[i, 1], baro[i] + 1.5, str(shots[i]), fontsize=7, color="0.25")
    ax.scatter([0], [0], [0], s=80, c="limegreen", edgecolors="k", label="Home")
    ax.set_xlabel("東 E (m)"); ax.set_ylabel("北 N (m)"); ax.set_zlabel("相對高度 (m)")
    ax.view_init(elev=24, azim=-58); ax.legend(loc="upper left", fontsize=9)
    ax.set_title("2026-11-29 三維航跡（含高度）：GPS 真值 vs VO", fontsize=14, fontweight="bold")
    fn = os.path.join(OUT, "VO_3D_F3.png"); fig.tight_layout(); fig.savefig(fn, dpi=150); plt.close(fig); print(fn)


def compare():
    fig, axs = plt.subplots(2, 2, figsize=(15, 11)); (a, b), (c, d) = axs
    a.plot(*gps.T, "k-", lw=3, alpha=0.55, label="GPS")
    for v, col, lab in [("cam0_baro_calib", "tab:red", "cam0"), ("cam1_baro_calib", "tab:blue", "cam1"), ("fused_baro_calib", "tab:green", "融合")]:
        a.plot(*np.array(T["res"][v]["vo_init"]).T, "-", color=col, lw=1.3, label=f"{lab}  RMSE {S[v]['init_rmse_m']} m")
    a.plot(0, 0, "o", ms=11, mfc="limegreen", mec="k"); a.set_aspect("equal"); a.grid(alpha=0.3); a.legend(fontsize=9)
    a.set_title("(a) 三種 VO 航跡 vs GPS（已校正焦距、Pixhawk 高度）"); a.set_xlabel("東 E (m)"); a.set_ylabel("北 N (m)")
    b.plot(*gps.T, "k-", lw=3, alpha=0.55, label="GPS")
    for v, col, lab in [("cam1_baro_nominal", "tab:orange", "cam1 未校正 (f=1005 px)"), ("cam1_baro_calib", "tab:blue", f"cam1 校正後 (÷{S['cam1_baro_calib']['scale_k']})")]:
        b.plot(*np.array(T["res"][v]["vo_init"]).T, "-", color=col, lw=1.3, label=f"{lab}  終點誤差 {S[v]['init_end_m']} m")
    b.plot(0, 0, "o", ms=11, mfc="limegreen", mec="k"); b.set_aspect("equal"); b.grid(alpha=0.3); b.legend(fontsize=9)
    b.set_title("(b) 焦距校正前後（cam1）"); b.set_xlabel("東 E (m)"); b.set_ylabel("北 N (m)")
    for v, col, ls, lab in [("cam0_baro_calib", "tab:red", "-", "cam0"), ("cam1_baro_calib", "tab:blue", "-", "cam1"),
                            ("fused_baro_calib", "tab:green", "-", "融合"), ("fused_vision_calib", "tab:green", ":", "融合（純影像高度）")]:
        c.plot(shots, T["res"][v]["err_init"], ls, color=col, lw=1.4, label=lab)
    c.axvline(shots[half], color="0.4", ls=":", lw=1); c.grid(alpha=0.3); c.legend(fontsize=9)
    c.set_title("(c) 位置誤差隨時間（起始段對齊）"); c.set_xlabel("相片序號 (shot)"); c.set_ylabel("與 GPS 距離 (m)")
    for v, col, lab in [("cam0_baro_calib", "tab:red", "cam0"), ("cam1_baro_calib", "tab:blue", "cam1")]:
        d.plot(shots, T["res"][v]["head"], "-", color=col, lw=1.3, label=f"{lab} 累積航向")
    h0 = np.array(T["res"]["cam0_baro_calib"]["head"]); h1 = np.array(T["res"]["cam1_baro_calib"]["head"])
    d2 = d.twinx(); d2.plot(shots, h0 - h1, "-", color="0.4", lw=1, label="兩鏡頭航向差"); d2.set_ylabel("航向差 (°)", color="0.4")
    d.grid(alpha=0.3); d.legend(fontsize=9, loc="lower left"); d2.legend(fontsize=9, loc="lower center")
    d.set_title("(d) VO 累積航向：轉彎時誤差逐步累積"); d.set_xlabel("相片序號 (shot)"); d.set_ylabel("航向 (°，相對第一張)")
    fig.suptitle("2026-11-29  VO 方法比較", fontsize=15, fontweight="bold"); fig.tight_layout()
    fn = os.path.join(OUT, "VO_compare_20261129.png"); fig.savefig(fn, dpi=140); plt.close(fig); print(fn)


if __name__ == "__main__":
    path_figure("cam0", "cam0_baro_calib"); path_figure("cam1", "cam1_baro_calib"); path_figure("fused", "fused_baro_calib")
    fig3d(); compare()
