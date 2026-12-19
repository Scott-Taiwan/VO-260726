"""2026-12-19 飛行回放動畫（繁體中文）：cam1 照片 + 真實 GPS1 / 實飛 VO（送給 Pixhawk）/ 新版 vo_fc 重播 VO 航跡 + 誤差 + 事件說明
usage: python animate_zh.py [fps]     需先跑 prep.py；寫出 ../VO_anim_20261219_zh.mp4 和 _last_frame.png
"""
import os, sys, pickle
import numpy as np, cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import imageio_ffmpeg
plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]; plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
fps = float(sys.argv[1]) if len(sys.argv) > 1 else 4
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
shot, gps, vo, new, h = T["shot"], T["gps"], T["vo"], T["new"], T["h"]
eo, en, nav, mode, spd = T["err_old"], T["err_new"], T["nav"], T["mode"], T["spd"]
n = len(shot)
C_GPS, C_OLD, C_NEW, INK, INK2 = "#257de0", "#f47230", "#00b894", "#191919", "#666666"

# (shot, 標題, 說明, 新版)  — 事件出現後停 HOLD 張，說明框保留到下一個事件
EV = [
    (94, "起飛前：nav 已在地面啟動（shot 5）", "第一張照片就被當成「已起飛」，累積 5 個好步就把 Pixhawk 切到 VO。\nEKF／Home 在地面就偏離真實 GPS1 約 9.8 m（北 9.1、東 3.8）。",
     "新版：要真的起飛（take-off reset）且高度 ≥ nav_min_alt 才會切 nav → 已修正"),
    (105, "2.3 m 起飛原點重設，用的是 EKF 位置", "EKF 當時就是 VO 自己 → 原點錯 10.7 m；同時 VO 失敗，程式切回 GPS1，EKF 跳 10.9 m。",
     "新版：原點改用真實 GPS1（GPS_RAW_INT）→ 重播誤差 0.05 m，已修正"),
    (108, "切 AUTO：Mission 1 起飛到 50 m", "", ""),
    (112, "5 個好步 → nav ON，EKF 跳 11.3 m", "EKF 位置一下從 GPS1 跳到錯 10 m 的 VO 座標。",
     "新版：nav 要等航向 anchor 鎖定（≥10 m、≥1 m/s、20 張）→ 起飛爬升時不會切"),
    (114, "GPS Glitch：EKF 拒收 VO 約 10 s", "飛控為了追 11 m 的跳變真的移動了 1–3.4 m/s，姿態晃 ±5–14°（shot 120–127 爬升中的橫移）。\n舊 log 把 EKF 當參考，所以 113→114「誤差」從 11.18 m 掉到 0.49 m，其實真誤差仍是 11 m。",
     "新版：誤差參考改為真實 GPS1；原點正確後重播誤差 113/114 = 0.6/1.0 m"),
    (127, "Mission 2：飛往 WP1", "", ""),
    (146, "EKF3 emergency yaw reset（−47°）", "WP_YAW_BEHAVIOR=0，機頭其實沒轉；剛好 shot 147 VO 失敗，\nyaw bridge 用 EKF yaw 差值，把 −50.4° 當成真的旋轉寫進 VO 航向 → 航向回授開始。",
     "新版：yaw bridge 改用陀螺儀積分 → 重播 shot 147 只補 +4.9°，已修正（EKF 自己的 reset 仍可能發生）"),
    (158, "EKF lane switch（yaw −31°）", "shot 159 的 yaw bridge 又吃進 −30.9°。VO 方向誤差約 −66°～−90°。",
     "新版：陀螺 bridge 只補 −1.6°"),
    (159, "第 1 次自動降落：EKF Failsafe → LAND（49 m）", "EKF yaw 錯約 70°，位置控制繞圈（toilet-bowl），真實速度 9.8 m/s，\nEKF 以為 2 m/s；速度檢定比 SV 2.28 > 1.6 → LAND。降落中被 VO 帶著橫移約 70 m。",
     "新版：陀螺 yaw bridge 斷開航向回授；單步速度上限把這裡的速度 innovation 8–10 → 3.4–3.7 m/s"),
    (192, "手動切 ALT_HOLD（9.3 m）", "使用者接手；這時 Pixhawk 仍以 VO 定位。", ""),
    (227, "切 LOITER，爬升到 58–60 m", "實飛 VO 誤差已約 170 m，Pixhawk 以為自己在另一個地方。", ""),
    (242, "第 2 次自動降落：EKF Failsafe → LAND", "shot 241/242/244 VO 單步跳點（5.2/4.1/7.0 m，真值 3.5/0.55/2.5 m），\nVO 速度 7.3 m/s 往 272°，真實 2.1 m/s 往北；SV 0.65 → 2.08 → LAND。",
     "新版：單步速度上限（Pixhawk 速度 ± 3.0+0.3×速度）→ SITL 同樣跳點不再降落；跳點的位置誤差仍在 → 部分改善"),
    (256, "VO 中斷 → 切回 GPS1，EKF 跳 124 m", "手動高速返航 8–11 m/s、pitch −23～−31°、樹林、動態模糊，連續失敗 16 張。", "新版：未改善（高速大傾角、樹林仍會失敗）"),
    (267, "EKF3 yaw aligned using GPS", "回到真實 GPS 後 EKF yaw 立刻回正。", ""),
    (276, "程式自動再切回 VO，EKF 跳 63 m", "高度 16 m、正在下降救機時，程式累積 5 個好步就自己重新接管。",
     "新版：VO 掉了就一直留在 GPS1（要 --fc-renav 才會重新接管）→ 已修正"),
    (287, "VO 中斷 → 切回 GPS1", "", ""),
    (289, "切 LOITER 降落", "", ""),
    (296, "觸地翻倒 → Crash 上鎖（AngErr 91°）", "落地點在真實起飛點西方約 39 m；pitch 0.6 s 內到 −61°。", "新版：與程式無關（機架／腳架／地面），未改善"),
]
EVS = {e[0]: e for e in EV}
HOLD = int(round(fps * 2))


def photo(k):
    fn = T["files"].get(int(shot[k]))
    im = cv2.imread(os.path.join(T["run"], fn)) if fn else None
    if im is None:
        return np.full((360, 640, 3), 230, np.uint8), "—"
    return cv2.cvtColor(cv2.resize(im, (640, 360), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB), fn


W, H, DPI = 1600, 900, 100
fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor="white")
gs = fig.add_gridspec(2, 2, width_ratios=[1.0, 1.08], height_ratios=[1.12, 1], left=0.045, right=0.975, top=0.915,
                      bottom=0.245, wspace=0.13, hspace=0.3)
ax = fig.add_subplot(gs[:, 0]); axi = fig.add_subplot(gs[0, 1]); axe = fig.add_subplot(gs[1, 1])
fig.suptitle("2026-12-19  --vo-to-fc nav 實飛回放：cam1 照片、真實 GPS1 vs VO 航跡（實飛版／新版重播）", fontsize=15, fontweight="bold", color=INK)

ax.plot(*gps.T, "-", color=C_GPS, lw=1, alpha=0.15, zorder=1)
g_ln, = ax.plot([], [], "-", color=C_GPS, lw=2.6, zorder=3, label="真實 GPS 1（u-blox，真值）")
o_ln, = ax.plot([], [], "-", color=C_OLD, lw=2, zorder=4, label="實飛 VO（送給 Pixhawk 的 GPS 2）")
n_ln, = ax.plot([], [], "-", color=C_NEW, lw=2, zorder=4, label="新版 vo_fc 重播 VO（同一批照片）")
g_d, = ax.plot([], [], "o", ms=10, color=C_GPS, mec="white", mew=2, zorder=6)
o_d, = ax.plot([], [], "o", ms=9, color=C_OLD, mec="white", mew=2, zorder=6)
n_d, = ax.plot([], [], "o", ms=9, color=C_NEW, mec="white", mew=2, zorder=6)
link, = ax.plot([], [], ":", color=INK2, lw=1, zorder=2)
ax.plot(0, 0, "^", ms=11, mfc="white", mec=INK, mew=1.6, zorder=5, label="起飛點（真值）")
allp = np.vstack([gps, vo, new[~np.isnan(new).any(1)]]); pad = 8
ax.set_xlim(allp[:, 0].min() - pad, allp[:, 0].max() + pad); ax.set_ylim(allp[:, 1].min() - pad, allp[:, 1].max() + pad)
ax.set_aspect("equal", adjustable="datalim"); ax.grid(alpha=0.25); ax.set_xlabel("東 (m)", color=INK2); ax.set_ylabel("北 (m)", color=INK2)
for s in ax.spines.values():
    s.set_color("#cccccc")
ax.legend(loc="upper left", fontsize=9, framealpha=0.95)

axi.set_axis_off(); img = axi.imshow(photo(0)[0]); ttl = axi.set_title("", fontsize=11.5, color=INK, loc="left")
badge = axi.text(0.012, 0.965, "", transform=axi.transAxes, va="top", fontsize=11, fontweight="bold", color="white",
                 bbox=dict(boxstyle="round,pad=0.35", fc=C_OLD, ec="none"))
stat = axi.text(0.988, 0.965, "", transform=axi.transAxes, va="top", ha="right", fontsize=9.5, color=INK,
                family=["Consolas", "Microsoft JhengHei"], bbox=dict(boxstyle="round,pad=0.35", fc="white", ec="none", alpha=0.85))

# nav 時段底色
on = None
for k in range(n):
    if nav[k] and on is None:
        on = shot[k]
    if (not nav[k] or k == n - 1) and on is not None:
        axe.axvspan(on, shot[k], color=C_OLD, alpha=0.08, lw=0); on = None
for s0, lbl in ((159, "LAND 1"), (242, "LAND 2")):
    axe.axvline(s0, color=INK2, lw=1, ls="--"); axe.text(s0 + 1, 196, lbl, fontsize=8.5, color=INK2, va="top")
axe.plot(shot, eo, "-", color=C_OLD, lw=1, alpha=0.18); axe.plot(shot, en, "-", color=C_NEW, lw=1, alpha=0.18)
eo_ln, = axe.plot([], [], "-", color=C_OLD, lw=2, label="實飛 VO 與 GPS1 的距離")
en_ln, = axe.plot([], [], "-", color=C_NEW, lw=2, label="新版重播 VO 與 GPS1 的距離")
axe.set_xlim(shot[0], shot[-1]); axe.set_ylim(0, 200); axe.grid(alpha=0.25)
axe.set_xlabel("相片序號 shot（淺橘底 = Pixhawk 以 VO 導航）", color=INK2); axe.set_ylabel("位置誤差 (m)", color=INK2)
for s in axe.spines.values():
    s.set_color("#cccccc")
axe.legend(loc="upper left", fontsize=8.8, framealpha=0.95)
vline = axe.axvline(shot[0], color=INK, lw=1.2)

cap_t = fig.text(0.045, 0.165, "", fontsize=13.5, fontweight="bold", color=INK, va="top")
cap_b = fig.text(0.045, 0.125, "", fontsize=10.8, color=INK, va="top", linespacing=1.45)
cap_n = fig.text(0.045, 0.035, "", fontsize=10.8, color="#007a5e", fontweight="bold", va="top")
fig.add_artist(plt.Line2D([0.045, 0.975], [0.183, 0.183], color="#dddddd", lw=1))
cur = [None]


def render(k):
    g_ln.set_data(gps[:k + 1, 0], gps[:k + 1, 1]); g_d.set_data([gps[k, 0]], [gps[k, 1]])
    o_ln.set_data(vo[:k + 1, 0], vo[:k + 1, 1]); o_d.set_data([vo[k, 0]], [vo[k, 1]])
    n_ln.set_data(new[:k + 1, 0], new[:k + 1, 1]); n_d.set_data([new[k, 0]], [new[k, 1]])
    link.set_data([gps[k, 0], vo[k, 0]], [gps[k, 1], vo[k, 1]])
    eo_ln.set_data(shot[:k + 1], eo[:k + 1]); en_ln.set_data(shot[:k + 1], en[:k + 1]); vline.set_xdata([shot[k]] * 2)
    im, fn = photo(k); img.set_data(im)
    tm = fn.split("_")[1] if fn != "—" else ""
    ttl.set_text(f"cam1  shot {shot[k]}   {tm[8:10]}:{tm[10:12]}:{tm[12:14]}   高度 {h[k]:.1f} m   地速 {spd[k]:.1f} m/s" if tm else f"shot {shot[k]}")
    badge.set_text(f"{mode[k]}  ·  {'VO 導航（GPS 2）' if nav[k] else 'GPS 1 導航'}")
    badge.get_bbox_patch().set_facecolor(C_OLD if nav[k] else C_GPS)
    stat.set_text(f"實飛 VO 誤差 {eo[k]:6.1f} m\n新版重播誤差 {('   —' if np.isnan(en[k]) else f'{en[k]:6.1f}')} m"
                  + ("" if T["new_ok"][k] or shot[k] <= 105 else "\n（此張 VO 失敗）"))
    if int(shot[k]) in EVS:
        cur[0] = EVS[int(shot[k])]
    if cur[0]:
        s0, t1, t2, t3 = cur[0]
        cap_t.set_text(f"▶ shot {s0}：{t1}"); cap_b.set_text(t2); cap_n.set_text(t3)
    fig.canvas.draw()
    return np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()


base = os.path.join(OUT, "VO_anim_20261219_zh")
wr = imageio_ffmpeg.write_frames(base + ".mp4", (W, H), fps=fps, codec="libx264", pix_fmt_out="yuv420p", quality=7, macro_block_size=4)
wr.send(None)
nf = 0
for k in range(n):
    rgb = render(k); reps = 1 + (HOLD if int(shot[k]) in EVS and EVS[int(shot[k])][2] else 0)
    for _ in range(reps):
        wr.send(np.ascontiguousarray(rgb)); nf += 1
    if int(shot[k]) in (114, 159, 242, 276):
        cv2.imwrite(os.path.join(OUT, f"anim_frame_shot{shot[k]}.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
for _ in range(int(fps * 4)):
    wr.send(np.ascontiguousarray(rgb)); nf += 1
wr.close()
cv2.imwrite(base + "_last_frame.png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
print("done", n, "shots,", nf, "frames,", round(nf / fps, 1), "s")
