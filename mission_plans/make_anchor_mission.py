"""錨定用 AUTO 任務（--vo-to-fc nav 試飛）-> Mission Planner .waypoints（QGC WPL 110）＋航線圖。
航點 = 2026-12-19 實際上傳的任務 WP1-WP4（Pixhawk log 18 的 CMD；與 12/13A 航線相同，VO 在這條航線驗證過）。
  第 1 圈（GPS 1）：起飛 50 m 後飛 WP1 的平飛段收集航向錨定樣本（>= 10 m、>= 1 m/s、20 張），鎖定後程式自動切到 VO。
  第 2 圈（VO）  ：同一條航線，Pixhawk 以 VO 導航。
  最後回起飛點上空懸停 30 s（可在這時切回 GPS 1），原地 LAND。
usage: python make_anchor_mission.py   -> vo_anchor_1loop.waypoints, vo_anchor_2loop.waypoints, vo_anchor_mission_zh.png
"""
import os, csv, math
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["font.family"] = ["Microsoft JhengHei", "DejaVu Sans"]; plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
HOME = (25.0430585, 121.4738956)          # 20261219 take-off point, real GPS 1 at arming
WP = [(25.0425797, 121.4734805), (25.0430171, 121.4729172), (25.0430026, 121.4734805), (25.0432941, 121.4736199)]
ALT, SPEED, LOITER_S = 50.0, 2.0, 30
R = 6378137.0
ne = lambda la, lo: ((la - HOME[0]) * math.pi / 180 * R, (lo - HOME[1]) * math.pi / 180 * R * math.cos(math.radians(HOME[0])))


def mission(loops):
    """rows: (command, p1, p2, p3, p4, lat, lon, alt, frame)"""
    rows = [(16, 0, 0, 0, 0, HOME[0], HOME[1], 0.0, 0),              # 0 home (replaced by the real home on upload)
            (22, 0, 0, 0, 0, 0, 0, ALT, 3),                           # TAKEOFF 50 m
            (178, 1, SPEED, -1, 0, 0, 0, 0, 0)]                       # DO_CHANGE_SPEED ground 2 m/s
    for _ in range(loops + 1):                                        # loop 1 = GPS 1 / anchor, then VO loops
        rows += [(16, 0, 0, 0, 0, la, lo, ALT, 3) for la, lo in WP]
    rows += [(19, LOITER_S, 0, 0, 0, HOME[0], HOME[1], ALT, 3),       # LOITER_TIME over the take-off point
             (21, 0, 0, 0, 0, 0, 0, 0, 3)]                            # LAND here
    return rows


def write(rows, path):
    with open(path, "w", newline="\r\n") as f:
        f.write("QGC WPL 110\n")
        for i, (c, p1, p2, p3, p4, la, lo, alt, fr) in enumerate(rows):
            f.write(f"{i}\t{1 if i == 0 else 0}\t{fr}\t{c}\t{p1:.8f}\t{p2:.8f}\t{p3:.8f}\t{p4:.8f}\t{la:.8f}\t{lo:.8f}\t{alt:.6f}\t1\n")


def legs():
    pts = [(0.0, 0.0)] + [ne(*p) for p in WP]
    return [math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1)], math.dist(pts[-1], ne(*WP[0])), math.dist(pts[-1], (0, 0))


L, close, back = legs()
loop_first = sum(L)                       # home -> WP1 ... WP4
loop_next = close + sum(L[1:])            # WP4 -> WP1 ... WP4
info = {}
for vo_loops, name in ((1, "vo_anchor_1loop"), (2, "vo_anchor_2loop")):
    rows = mission(vo_loops)
    write(rows, os.path.join(HERE, name + ".waypoints"))
    horiz = loop_first + vo_loops * loop_next + back
    t = ALT / 2.5 + horiz / SPEED + LOITER_S + (ALT - 10) / 1.5 + 10 / 0.5 + 4 * (vo_loops + 1) * 2   # + ~2 s per turn
    info[name] = (len(rows), horiz, t)
    print(f"{name}.waypoints: {len(rows)} items, horizontal {horiz:.0f} m, ~{t / 60:.1f} min in the air")
print("legs home->WP1..WP4:", [f"{x:.0f}" for x in L], f"WP4->WP1 {close:.0f}, WP4->home {back:.0f}")

# ---- figure
INK, INK2, C_GPS, C_VO, C_OLD = "#191919", "#666666", "#257de0", "#00b894", "#f47230"
fig, ax = plt.subplots(figsize=(10, 8.2))
A = list(csv.DictReader(open(os.path.join(ROOT, "flight_analysis_20261219", "VO_vs_GPS1_20261219.csv"))))
ax.plot([float(r["g0_e"]) for r in A], [float(r["g0_n"]) for r in A], "-", color="#cccccc", lw=1.5, label="12/19 實際飛行（真實 GPS 1）")
ax.add_patch(plt.Rectangle((-185, -85), 55, 45, fc="#f47230", alpha=0.10, ec="none"))
ax.text(-157, -88, "樹林／灌木\n（12/19 VO 連續失敗處）", ha="center", va="top", fontsize=9, color=INK2)
pts = [(0.0, 0.0)] + [ne(*p) for p in WP]
xs = [p[1] for p in pts]; ys = [p[0] for p in pts]
ax.plot(xs[:2], ys[:2], "-", color=C_GPS, lw=4, alpha=0.9, label="第 1 段：GPS 1 平飛，收集航向錨定樣本")
ax.plot(xs[1:], ys[1:], "--", color=C_GPS, lw=2.2, label="第 1 圈其餘（錨定完成後程式自動切到 VO）")
loop = [pts[-1]] + pts[1:]
ax.plot([p[1] for p in loop], [p[0] for p in loop], ":", color=C_VO, lw=2.5, label="第 2 圈：VO 導航（2loop 版再飛一圈）")
ax.plot([pts[-1][1], 0], [pts[-1][0], 0], "-", color=C_VO, lw=1.5)
for i, (n, e) in enumerate(pts[1:], 1):
    ax.plot(e, n, "s", ms=11, color="white", mec=INK, mew=1.6, zorder=5)
    ax.text(e + 3, n + 3, f"WP{i}", fontsize=10, fontweight="bold", color=INK)
ax.plot(0, 0, "^", ms=13, mfc="white", mec=INK, mew=1.8, zorder=6, label="起飛點／懸停 30 s／LAND")
# expected anchor lock: AUTO climbs vertically (no samples), so ~2 s acceleration + 20 samples x 1 s = ~22 s,
# ~44 m into leg 1 (12/19: 8 samples already in the manual climb, locked 13 s into level flight)
f = min(1.0, 44.0 / L[0])
ax.plot(f * xs[1], f * ys[1], "*", ms=16, color="#ffc400", mec=INK, zorder=7, label="預計錨定鎖定、切到 VO（進入第 1 段約 20–25 s、約 44 m）")
ax.annotate("AUTO 垂直爬升不收樣本：\n加速約 2 s + 20 張 × 1 s ≈ 22 s\n（12/19 爬升時已先收 8 張，平飛 13 s 就鎖定）", (f * xs[1], f * ys[1]), (-2, -74),
            fontsize=8.5, color=INK2, ha="right", bbox=dict(fc="white", ec="none", pad=1),
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.7))
segs = [(pts[i], pts[i + 1], L[i]) for i in range(len(pts) - 1)] + [(pts[-1], pts[1], close), (pts[-1], (0.0, 0.0), back)]
for (n0, e0), (n1, e1), d in segs:                   # distance label 6 m off the leg, on its left side
    dn, de = n1 - n0, e1 - e0; k = 6.0 / math.hypot(dn, de)
    ax.text((e0 + e1) / 2 - dn * k, (n0 + n1) / 2 + de * k, f"{d:.0f} m", fontsize=8.5, color=INK2, ha="center", va="center",
            bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.85))
ax.set_aspect("equal", adjustable="datalim"); ax.grid(alpha=0.25)
ax.set_xlabel("東 (m)", color=INK2); ax.set_ylabel("北 (m)", color=INK2)
for s in ax.spines.values():
    s.set_color("#cccccc")
ax.legend(loc="lower right", fontsize=8.8, framealpha=0.95)
n1, h1, t1 = info["vo_anchor_1loop"]; n2, h2, t2 = info["vo_anchor_2loop"]
ax.set_title(f"錨定用 AUTO 任務：高度 {ALT:.0f} m、{SPEED:.0f} m/s、機頭不轉（WP_YAW_BEHAVIOR 0）\n"
             f"1loop 版 {h1:.0f} m／約 {t1 / 60:.1f} 分鐘　・　2loop 版 {h2:.0f} m／約 {t2 / 60:.1f} 分鐘", fontsize=11.5, color=INK)
fig.tight_layout(); fig.savefig(os.path.join(HERE, "vo_anchor_mission_zh.png"), dpi=130)
print("figure done")
