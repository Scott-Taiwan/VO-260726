"""20261213A 飛行 VO 分析報告（繁體中文）：traj.pkl + onboard.pkl + truncation.pkl + groundmove.pkl + fig*_zh.png
-> report_20261213A_zh.html -> PDF（Edge 列印）。格式同 20261213B；新增第 1 節「起飛前地面搬動造成機上 VO 約 17 m 固定偏差」。"""
import os, re, csv, math, pickle, subprocess, base64
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE); ROOT = os.path.dirname(OUT)
from lens import F0, F1  # noqa: E402
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
S = {s["variant"]: s for s in T["summ"]}; M = T["meta"]; res = T["res"]; gps = T["gps"]
g = lambda k: np.array([m[k] for m in M]); cr = T["alt"] > 45; shv = g("shot"); k0, kcl = T["k_c0"], T["k_cl"]
roll_b = float(np.sqrt(np.mean(g("roll")[cr] ** 2))); pitch_b = float(np.sqrt(np.mean(g("pitch")[cr] ** 2)))
LEGS = T["LEGS"]
J = pickle.load(open(os.path.join(HERE, "onboard.pkl"), "rb")); js = {k: v["summ"] for k, v in J.items()}
TR = pickle.load(open(os.path.join(HERE, "truncation.pkl"), "rb"))
GM = pickle.load(open(os.path.join(HERE, "groundmove.pkl"), "rb"))
PB = {r["variant"]: r for r in csv.DictReader(open(os.path.join(ROOT, "flight_analysis_20261213B", "VO_summary_20261213B.csv"), encoding="utf-8-sig"))}
JB = {k: v["summ"] for k, v in pickle.load(open(os.path.join(ROOT, "flight_analysis_20261213B", "scripts", "onboard.pkl"), "rb")).items()}
PREV = {f: {r["variant"]: r for r in csv.DictReader(open(os.path.join(ROOT, f"flight_analysis_20261209{f}", f"VO_summary_20261209{f}.csv"), encoding="utf-8-sig"))}
        for f in ("A", "B")}
J9A = pickle.load(open(os.path.join(ROOT, "flight_analysis_20261209A", "scripts", "onboard.pkl"), "rb"))["summ"]
R = pickle.load(open(os.path.join(HERE, "pairs.pkl"), "rb"))
failed = {c: [R[c]["frames"][i + 1].split("_")[2] for i, p in enumerate(R[c]["pairs"]) if not p["ok"]] for c in ("cam0", "cam1")}


def legs(v):
    out = []
    for i, j in LEGS:
        gg, d = gps[j] - gps[i], v[j] - v[i]
        if np.isnan(d).any():
            out.append((np.nan, np.nan)); continue
        out.append((float(np.linalg.norm(d) / np.linalg.norm(gg)), float(np.degrees(np.arctan2(gg[0] * d[1] - gg[1] * d[0], gg @ d)))))
    return out


hd = lambda i, j: float(np.degrees(np.arctan2(*(gps[j] - gps[i]))) % 360)
COLS = [("B2_cam0", res["B2_cam0"]["vo"]), ("H_cam0", res["H_cam0"]["vo"]), ("B_cam1", res["B_cam1"]["vo"]), ("H_cam1", res["H_cam1"]["vo"]),
        ("Jimg_cam1", J["Jimg_cam1"]["raw"])]
LR = {k: legs(v) for k, v in COLS}
# the last leg is cut by the stop: evaluate Jetson up to its last logged shot
legrows = ""
for n, (i, j) in enumerate(LEGS):
    rel = (hd(i, j) - M[i]["yaw"] + 180) % 360 - 180
    cells = "".join(f"<td>×{LR[k][n][0]:.2f} / {LR[k][n][1]:+.1f}°</td>" if not np.isnan(LR[k][n][0]) else "<td>—</td>" for k, _ in COLS)
    legrows += (f"<tr><td>第 {n + 1} 段（shot {shv[i]}–{shv[j]}）{'＊' if n == len(LEGS) - 1 else ''}</td><td>{np.linalg.norm(gps[j] - gps[i]):.0f} m</td>"
                f"<td>{hd(i, j):.0f}°</td><td>{rel:+.0f}°</td>{cells}</tr>\n")
dir_ = lambda k: [d for _, d in LR[k]][1:]
comp = g("yaw")
cdiff = {}
for nm in ("A_cam0", "A_cam1"):
    c = [float(np.mean((comp - res[nm]["head"])[i:j + 1])) for i, j in LEGS]; cdiff[nm] = [x - c[0] for x in c]

DESC = {"A": "A 純影像", "B": "B ＋機身姿態", "B2": "B2 ＋機身姿態＋爬升校正", "H": "H 同 B2，改用影像航向"}
rows = ""
for name in ("A_cam0", "B_cam0", "B2_cam0", "H_cam0", "A_cam1", "B_cam1", "B2_cam1", "H_cam1"):
    s = S[name]; mdl, cam = name.split("_")
    rows += (f"<tr{' class=best' if name == 'H_cam1' else ''}><td>{cam} {'166° 魚眼' if cam == 'cam0' else '77°'}</td><td>{DESC[mdl]}</td>"
             f"<td>{s['mount_yaw_deg']}</td><td>{s['step_err_rms_m']}</td><td>{s['scale_vo_over_gps']}</td><td>{res[name]['err'][k0]:.1f}</td><td>{s['rmse_m']}</td><td>{s['max_m']}</td>"
             f"<td>{s['end_m']}（{float(s['end_pct']):.1f}%）</td><td>{s['best_rmse_m']}</td></tr>\n")

jrows = ""
for key, lbl in (("Jimg_cam1", "cam1 影像航向（送給 MP 的值）"), ("Jcmp_cam1", "cam1 同位移改羅盤航向"),
                 ("Jimg_cam0", "cam0 影像航向（安裝 yaw 0°）"), ("Jcmp_cam0", "cam0 同位移改羅盤航向")):
    j = js[key]
    jrows += (f"<tr{' class=best' if key == 'Jimg_cam1' else ''}><td>{lbl}</td><td>{j['n_ok']} / {j['n_rows']}（空中失敗 {j['n_fail_air']}）</td><td>{j['step_err_rms_m']}</td>"
              f"<td><b>{j['rmse_raw_m']}</b></td><td>{j['max_raw_m']}</td><td>{j['end_raw_m']}（shot {j['last_shot']}）</td><td>{j['align_rot_deg']:+.1f}°</td><td>{j['rmse_m']}</td></tr>\n")

cmp_rows = ""
for lbl, key, fld in (("cam1 B（羅盤）RMSE (m)", "B_cam1", "rmse_m"), ("cam1 H（影像航向）RMSE (m)", "H_cam1", "rmse_m"),
                      ("cam1 安裝 yaw 擬合 (°)", "B_cam1", "mount_yaw_deg"), ("cam1 B 尺度（VO / GPS）", "B_cam1", "scale_vo_over_gps"),
                      ("cam0 B RMSE (m)", "B_cam0", "rmse_m"), ("cam0 B2 RMSE (m)", "B2_cam0", "rmse_m"), ("cam0 H RMSE (m)", "H_cam0", "rmse_m"),
                      ("cam0 B2 爬升傾角 (°)", "B2_cam0", "tilt_deg"), ("cam0 安裝 yaw 擬合 (°)", "B_cam0", "mount_yaw_deg"),
                      ("GPS 航程 (m)", "B_cam1", "gps_path_m")):
    cells = "".join(f"<td>{PREV[f][key][fld]}</td>" for f in ("B", "A")) + f"<td>{PB[key][fld]}</td>"
    cmp_rows += f"<tr><td>{lbl}</td>{cells}<td><b>{S[key][fld]}</b></td></tr>\n"
cmp_rows += (f"<tr><td>Jetson cam1 即時 VO RMSE (m)（起飛前歸零）</td><td>—</td><td>{J9A['rmse_raw_m']}（羅盤、安裝 0°）</td>"
             f"<td>{JB['Jimg_cam1']['rmse_raw_m']}（影像航向、−7°）</td><td><b>{js['Jimg_cam1']['rmse_raw_m']}</b>（影像航向、−7°）</td></tr>\n"
             f"<tr><td>Jetson cam1 起飛時已有的誤差 (m)（MP 看到的）</td><td>—</td><td>—</td><td>{GM['B1']['err_takeoff']:.1f}</td><td><b>{GM['A1']['err_takeoff']:.1f}</b>（地面搬動）</td></tr>\n")

b0, b20, h0, a0, b1, b21, h1, a1 = (S[k] for k in ("B_cam0", "B2_cam0", "H_cam0", "A_cam0", "B_cam1", "B2_cam1", "H_cam1", "A_cam1"))
t0 = [float(x) for x in b20["tilt_deg"].split("/")]; t1 = [float(x) for x in b21["tilt_deg"].split("/")]
leg1 = f"shot {shv[k0]}–{shv[T['k_al']]}"
ji1, jc1, ji0 = js["Jimg_cam1"], js["Jcmp_cam1"], js["Jimg_cam0"]
path_j = float(np.nansum(np.linalg.norm(np.diff(gps[: list(shv).index(ji1["last_shot"]) + 1], axis=0), axis=1)))


def img(name):
    return "data:image/png;base64," + base64.b64encode(open(os.path.join(OUT, name), "rb").read()).decode()


html = f"""<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><title>VO 飛行分析報告 2026-12-13 A</title>
<style>
@page {{ size: A4; margin: 14mm; }}
body {{ font-family: 'Microsoft JhengHei', 'Segoe UI', sans-serif; font-size: 10pt; color: #222; line-height: 1.5; }}
h1 {{ font-size: 18pt; color: #1F3A5F; margin: 0 0 2px 0; }}
h2 {{ page-break-after: avoid; font-size: 12.5pt; color: #1F3A5F; border-bottom: 2px solid #1F3A5F; padding-bottom: 2px; margin: 14px 0 6px 0; }}
.sub {{ color: #555; margin-bottom: 8px; }}
table {{ page-break-inside: avoid; border-collapse: collapse; width: 100%; font-size: 9pt; margin: 4px 0 6px 0; }}
th {{ background: #1F3A5F; color: white; padding: 4px 5px; text-align: left; font-weight: 600; }}
td {{ border-bottom: 1px solid #ddd; padding: 3px 5px; }}
tr.best td {{ background: #E2F0D9; font-weight: 600; }}
.box {{ background: #F3F6FA; border-left: 4px solid #1F3A5F; padding: 6px 10px; margin: 6px 0; }}
.warn {{ background: #FDECEA; border-left: 4px solid #C0392B; padding: 6px 10px; margin: 6px 0; }}
.note {{ background: #FFF8E1; border-left: 4px solid #E0A800; padding: 5px 10px; margin: 6px 0; font-size: 9.5pt; }}
code {{ font-family: Consolas, monospace; font-size: 8.8pt; background: #f2f2f2; padding: 0 3px; }}
img {{ page-break-inside: avoid; width: 100%; margin: 4px 0 0 0; }}
.cap {{ font-size: 8.5pt; color: #555; margin: 0 0 8px 0; }}
ul, ol {{ margin: 3px 0; padding-left: 18px; }} li {{ margin: 3px 0; }}
.facts td {{ border: none; padding: 1px 8px 1px 0; }} .facts td:first-child {{ color: #555; width: 22%; }}
.pb {{ page-break-before: always; }}
</style></head><body>
<h1>視覺里程計（VO）飛行分析報告 – 2026-12-13 第 A 趟</h1>
<div class=sub>雙鏡頭固定安裝（cam0 166° 魚眼，魚眼校正；cam1 77°，ChArUco 校正）・逐張配對 VO・與 Pixhawk GPS 比對・
Jetson 機上即時 VO（heading=image，兩顆鏡頭）＋ Mission Planner 顯示・設定與 12/13 B 趟完全相同（B 趟在本趟之後約 20 分鐘飛）</div>

<div class=warn><b>為什麼 Jetson VO 一開始就差約 {GM['A1']['err_takeoff']:.1f} m（B 趟只差 {GM['B1']['err_takeoff']:.1f} m）？</b>
不是空中算錯，而是<b>程式啟動後、起飛前，飛機在地面被移動了 {GM['gps_mv']:.1f} m</b>（shot {GM['mv_from']}–{GM['mv_to']}，{GM['t_mv']} 秒內往南移動，機身傾斜最大 roll {GM['roll_max']:.0f}°／pitch {GM['pitch_max']:.0f}°）。
鏡頭離地不到 0.7 m，地面在畫面中一下就掃過去，前後兩張幾乎沒有重疊，{GM['n_mv']} 組配對中 cam1 失敗 {GM['fail_mv']['1']} 組、cam0 失敗 {GM['fail_mv']['0']} 組，
VO 只累積了 {GM['vo_mv']['1']:.2f} m（cam1）。Jetson 的 VO 原點是程式啟動時（shot 1）的 GPS 位置，所以起飛時就帶著約 17 m 的固定偏差，之後一直加在 Mission Planner 顯示的 VO 位置上。
<b>如果改在起飛時歸零，Jetson cam1 的 RMSE 只有 {GM['A1']['to_rmse']:.2f} m（B 趟 {GM['B1']['to_rmse']:.2f} m）</b>。詳見第 1 節。</div>

<div class=warn><b>紀錄同樣沒有到落地：</b>和 B 趟一樣，SSH 終端機在 {TR['last_log_time']}（shot {TR['last_log_shot']}，已在 50 m 巡航）停止讀取，tee 卡住，
python 的輸出填滿 64 KiB 管線後（推算 {TR['missing_bytes'] / 1024:.1f} KiB），拍照迴圈在 shot {TR['last_shot']}（{TR['last_time']}，{TR['last_alt']:.0f} m 空中）停住。
這個問題已在 commit 141931a（啟動腳本只寫 log 檔、不經過 tee）修正，下次飛行應不會再發生。詳見第 2 節。</div>

<div class=box><b>結論摘要（分析 shot {shv[0]}–{shv[-1]}，GPS 航程 {h1['gps_path_m']} m，5 段直線）：</b><br>
<b>① 機上 VO 的 17 m 是「原點錯了」，不是 VO 漂移：</b>從 shot {shv[0]}（搬動之後、仍在地面）歸零後，Jetson cam1（影像航向）完全不用 GPS 對齊，
RMSE <b>{ji1['rmse_raw_m']} m</b>、最大 {ji1['max_raw_m']} m、最後一筆（shot {ji1['last_shot']}）<b>{ji1['end_raw_m']} m</b>，是到目前為止最好的機上結果（12/13 B 趟 {JB['Jimg_cam1']['rmse_raw_m']} m）。<br>
<b>② 離線最佳：</b>cam1 H（影像航向）RMSE <b>{h1['rmse_m']} m</b>、終點 {h1['end_m']} m（{float(h1['end_pct']):.1f}%）；cam1 安裝 yaw 擬合 {b1['mount_yaw_deg']}°，接近設定的 −7°（B 趟 {PB['B_cam1']['mount_yaw_deg']}°）。<br>
<b>③ 羅盤再次偏移：</b>同一組位移改用羅盤航向，cam1 RMSE 由 {ji1['rmse_raw_m']} m 變成 {jc1['rmse_raw_m']} m、終點 {jc1['end_raw_m']} m；第 1 段轉彎（shot 119）後羅盤比影像航向少約 5°，與 12/09、12/13 B 趟相同。<br>
<b>④ cam0 機上仍受安裝 yaw 設定影響：</b>Jetson cam0 RMSE {ji0['rmse_raw_m']} m，第 1 段對齊需轉 {ji0['align_rot_deg']:+.1f}°，與離線擬合的安裝 yaw（{b0['mount_yaw_deg']}°；B 趟 {PB['B_cam0']['mount_yaw_deg']}°）吻合；
爬升傾角 {t0[0]:+.1f}° / {t0[1]:+.1f}°（B 趟 {PB['B2_cam0']['tilt_deg']}），兩趟一致，可以直接寫進設定。</div>

<h2>1. 機上 VO 為什麼一開始就差約 {GM['A1']['err_takeoff']:.1f} m</h2>
<table class=facts>
<tr><td>程式啟動</td><td>shot 1（08:43:55），GPS 25 顆衛星、fix 4，VO 原點 = 這一點</td></tr>
<tr><td>地面搬動</td><td>shot {GM['mv_from']}–{GM['mv_to']}：GPS 每秒移動 1–1.5 m，往 {GM['gps_dir']:.0f}°（南）共 {GM['gps_mv']:.1f} m；roll 10–22°、pitch 最大 {GM['pitch_max']:.0f}°；相對高度 −0.7～0 m（相機離地約 0.3–0.6 m）
→ 看起來是有人拿著或推著飛機走到起飛點</td></tr>
<tr><td>VO 結果</td><td>{GM['n_mv']} 組中 cam1 失敗 {GM['fail_mv']['1']}、cam0 失敗 {GM['fail_mv']['0']}（「only 1–19 matches」），累積位移 cam1 {GM['vo_mv']['1']:.2f} m、cam0 {GM['vo_mv']['0']:.2f} m</td></tr>
<tr><td>起飛（shot {GM['takeoff_A']}）</td><td>Jetson VO 與 GPS 已差 cam1 <b>{GM['A1']['err_takeoff']:.1f} m</b>、cam0 {GM['A0']['err_takeoff']:.1f} m（12/13 B 趟起飛時 {GM['B1']['err_takeoff']:.1f} m：B 趟起飛前飛機沒有移動，只有 GPS 飄移）</td></tr>
<tr><td>照片資料夾</td><td>photo_obtained/20261213A 只放了 shot {shv[0]}–{shv[-1]}，第一張檔名就是 <code>…_E17.21m.png</code>（E = Jetson 當時的位置誤差）</td></tr>
</table>
<b>為什麼地面搬動時 VO 量不到：</b>
<ul>
<li><b>沒有重疊：</b>鏡頭離地約 0.5 m 時，cam1（77°）畫面只涵蓋地面約 0.8 m × 0.5 m，cam0 也只有約 2 m。每秒移動 1–1.5 m，前後兩張的地面幾乎完全不同，再加上機身晃動 10–20°，配對自然失敗。</li>
<li><b>就算配對成功，尺度也是錯的：</b>VO 用相對高度＋0.3 m 換算公尺，在地面時這個高度只有約 0.3 m，且搬動時飛機被抬高（高度計讀數會變），換算出的位移本來就不可信。</li>
<li>失敗的那一步 VO 位置保持不動（設計如此），所以 {GM['gps_mv']:.0f} m 的移動直接變成固定偏差，起飛後一直加在輸出上（圖 7 上：綠線起飛後幾乎是一條水平線，表示空中 VO 本身並沒有變差）。</li>
</ul>
<b>改在起飛時歸零的結果（同一份 vo_log.csv）：</b>
<table>
<tr><th>Jetson 輸出</th><th>起飛時誤差 (m)</th><th>原始最大 (m)</th><th>原始終點 (m)</th><th>起飛歸零後 RMSE (m)</th><th>起飛歸零後最大 (m)</th><th>起飛歸零後終點 (m)</th></tr>
<tr class=best><td>A 趟 cam1（本趟）</td><td>{GM['A1']['err_takeoff']:.1f}</td><td>{GM['A1']['raw_max']:.1f}</td><td>{GM['A1']['raw_end']:.1f}</td><td>{GM['A1']['to_rmse']:.2f}</td><td>{GM['A1']['to_max']:.2f}</td><td>{GM['A1']['to_end']:.2f}（shot {GM['A1']['last']}）</td></tr>
<tr><td>A 趟 cam0（本趟）</td><td>{GM['A0']['err_takeoff']:.1f}</td><td>{GM['A0']['raw_max']:.1f}</td><td>{GM['A0']['raw_end']:.1f}</td><td>{GM['A0']['to_rmse']:.2f}</td><td>{GM['A0']['to_max']:.2f}</td><td>{GM['A0']['to_end']:.2f}（shot {GM['A0']['last']}）</td></tr>
<tr><td>B 趟 cam1</td><td>{GM['B1']['err_takeoff']:.1f}</td><td>{GM['B1']['raw_max']:.1f}</td><td>{GM['B1']['raw_end']:.1f}</td><td>{GM['B1']['to_rmse']:.2f}</td><td>{GM['B1']['to_max']:.2f}</td><td>{GM['B1']['to_end']:.2f}（shot {GM['B1']['last']}）</td></tr>
<tr><td>B 趟 cam0</td><td>{GM['B0']['err_takeoff']:.1f}</td><td>{GM['B0']['raw_max']:.1f}</td><td>{GM['B0']['raw_end']:.1f}</td><td>{GM['B0']['to_rmse']:.2f}</td><td>{GM['B0']['to_max']:.2f}</td><td>{GM['B0']['to_end']:.2f}（shot {GM['B0']['last']}）</td></tr>
</table>
<div class=cap>「原始」= vo_log.csv 的 cum_err_m，也就是 Mission Planner 上 VO 與 GPS 的距離（原點 = shot 1）。「起飛歸零」= 兩條軌跡都從第一張離地 &gt;1 m 的照片（A 趟 shot {GM['takeoff_A']}、B 趟 shot {GM['takeoff_B']}）重新起算。</div>
<div class=note><b>對程式的意義：</b>現在的 anchor 只鎖「航向」（20 步、≥10 m、≥1 m/s），「位置原點」仍是程式啟動那一刻。只要啟動後飛機在地面被移動，這段移動就永遠量不到。
<b>已修正（commit 7f53d00）：</b>程式改為在起飛（第一張相對高度 ≥ 2 m）時以當下 GPS 重設 VO 原點；用本趟完整 230 張重播，cam1 RMSE 由 16.98 m 降為 1.02 m（見第 9 節）。</div>
<img src="{img('fig7_groundmove_zh.png')}"><div class=cap>圖 7　左：起飛前的 GPS 與 Jetson VO 軌跡（黃 = 程式啟動 = VO 原點，綠 = 實際起飛點）。右上：Jetson cam1 誤差，A 趟（實線）與 B 趟（點線），綠 = 原始、紫 = 起飛歸零。
右下：shot 1–80 的姿態、GPS 每秒位移與 VO 失敗（×）。</div>

<div class=pb></div><h2>2. 紀錄為何停在 {TR['last_alt']:.0f} m 空中（不是落地）</h2>
<table class=facts>
<tr><td>預定</td><td>--shots {TR['shots_planned']} --interval 1 → 300 張（約 5 分鐘）</td></tr>
<tr><td>實際</td><td>photo_log.csv 和照片到 shot {TR['last_shot']}（{TR['last_time']}，{TR['last_alt']:.1f} m，第 5 段末端、離起飛點水平約 {float(np.linalg.norm(gps[-1])):.0f} m）就沒了</td></tr>
<tr><td>log 檔</td><td>{TR['log_file']}（{TR['log_bytes'] / 1024:.1f} KiB）最後一行是 shot {TR['last_log_shot']}（{TR['last_log_time']}），而且這一行只寫了一半；
沒有「Stopped early by user」「Finishing the VO queue」「Done:」</td></tr>
<tr><td>VO 執行緒</td><td>vo_log.csv 最後一筆 cam0 shot {TR['vo_last']['0']}、cam1 shot {TR['vo_last']['1']}；
{len(TR['unnamed'])} 張照片沒有被加上 _VO 檔名（cam1 229、cam0 230、cam1 230）→ 程式結束時的 <code>finally:</code> 沒有執行</td></tr>
</table>
<ul>
<li>原因與 12/13 B 趟相同（B 趟報告第 1 節有完整推論）：啟動腳本用 <code>tee</code> 同時寫 log 檔和 SSH 終端機；終端機停止讀取但沒斷線時，tee 卡住，log 檔停止更新；
python 的輸出繼續存進 64 KiB 管線，滿了之後主迴圈和 VO 執行緒的 <code>print()</code> 都卡住，拍照和 VO 一起停止。</li>
<li>本趟依 photo_log.csv / vo_log.csv 重建 shot {TR['last_log_shot'] + 1}–{TR['last_shot']} 應印出的內容，約 <b>{TR['missing_bytes'] / 1024:.1f} KiB</b>，
加上 shot {TR['last_log_shot']} 那一行沒寫完的部分，與 64 KiB 吻合（圖 6）。</li>
<li>差別只在發生時間：B 趟是起飛前 3 秒，本趟是巡航中（shot {TR['last_log_shot']}，第 1 段）。兩趟都在 Mission Planner 上的 VO 位置停住後才被發現。</li>
<li><b>已修正：</b>commit 141931a（12/13 16:22）把啟動腳本改成輸出只寫 log 檔、不經過 tee，終端機要看就另開 <code>tail -f</code>。</li>
</ul>
<img src="{img('fig6_truncation_zh.png')}"><div class=cap>圖 6　灰色 = 高度；紅線 = shot {TR['last_log_shot']} 之後累積、但沒寫進 log 的輸出量。到 64 KiB 時程式停住。</div>

<div class=pb></div><h2>3. 飛行與資料</h2>
<table class=facts>
<tr><td>照片</td><td>資料夾內 shot {shv[0]}–{shv[-1]}（{len(M)} 張，兩顆鏡頭都有；shot 1–54 在地面〔含地面搬動〕，未放入資料夾，但 photo_log.csv / vo_log.csv 有完整紀錄），每秒 1 張，1280×720；曝光兩顆都 1 ms</td></tr>
<tr><td>飛行剖面</td><td>shot {GM['takeoff_A']} 離地 → 垂直爬升到 50 m（shot {shv[kcl]}–{shv[k0]}，GPS 水平移動 {T['climb_gps']:.2f} m）→ 5 段直線：
{' → '.join(f"第 {n + 1} 段 {['北','東北','東','東南','南','西南','西','西北'][int(((hd(i, j) + 22.5) % 360) // 45)]} {np.linalg.norm(gps[j] - gps[i]):.0f} m" for n, (i, j) in enumerate(LEGS))}，
在 50 m、離起飛點約 {float(np.linalg.norm(gps[-1])):.0f} m 處紀錄中斷（約 2 m/s）</td></tr>
<tr><td>航向</td><td>全程約 242–254°（不轉機頭，側飛／倒飛完成航線）</td></tr>
<tr><td>姿態（巡航段）</td><td>機身 roll RMS {roll_b:.1f}°、pitch RMS {pitch_b:.1f}°</td></tr>
<tr><td>鏡頭</td><td>cam0：OpenCV 魚眼校正（calib_cam0_used.json，f {F0:.0f} px，主點 (667, 416)，0.30 px）；cam1：ChArUco 校正（f {F1:.0f} px）</td></tr>
<tr><td>機上設定</td><td>heading=image、anchor 20 步（≥1 m/s、≥10 m）、mount_yaw0 0°、mount_yaw1 −7°、tilt=body、Mission Planner 顯示 cam1（與 B 趟相同）</td></tr>
</table>

<h2>4. 分析方法（與 12/13 B 趟相同）</h2>
<ul>
<li><b>特徵配對：</b>CLAHE ＋ RootSIFT、雙向比率測試、RANSAC 相似轉換、導引式再配對；兩顆都先依校正去畸變，cam0 遮蔽起落架（同 B 趟遮罩，masks.jpg）。
兩顆鏡頭都是 {len(M) - 1} 組中 {len(M) - 1 - len(failed['cam0'])} 組成功，失敗都在剛離地（cam0 shot {', '.join(failed['cam0'])}；cam1 shot {', '.join(failed['cam1'])}）。</li>
<li><b>A</b> 純影像；<b>B</b> ＋機身 roll/pitch/yaw（羅盤），安裝 yaw 在第 1 段擬合；<b>B2</b> ＝ B ＋爬升段傾角校正（不用 GPS）；<b>H</b> ＝ B2，但航向用影像累加旋轉。</li>
<li><b>對齊：</b>離線結果都只用一個固定旋轉角，以第 1 段（{leg1}）擬合。<b>Jetson 即時 VO 則完全不對齊</b>（原始輸出，只在 shot {shv[0]} 歸零，也就是地面搬動之後）。</li>
</ul>

<h2>5. 結果（離線）</h2>
<table>
<tr><th>鏡頭</th><th>方法</th><th>安裝 yaw (°)</th><th>每步誤差 (m)</th><th>尺度 VO/GPS</th><th>巡航開始誤差 (m)</th><th>RMSE (m)</th><th>最大 (m)</th><th>終點誤差 (m)</th><th>最佳對齊 RMSE</th></tr>
{rows}</table>
<div class=cap>每步誤差 = 巡航段每步位移與 GPS 位移差的 RMS。巡航開始誤差 = 爬升結束（shot {shv[k0]}）時的位置誤差。最佳對齊 = 整趟擬合旋轉（樂觀上限）。</div>
<ul>
<li><b>cam1：</b>H {h1['rmse_m']} m 最好（B 趟 {PB['H_cam1']['rmse_m']} m）；B2 的爬升校正（傾角 {t1[0]:+.1f}° / {t1[1]:+.1f}°）把 B 由 {b1['rmse_m']} 降到 {b21['rmse_m']} m。
B → H 的改善（{b1['rmse_m']} → {h1['rmse_m']} m）幾乎全部來自不用羅盤。尺度 ×{b1['scale_vo_over_gps']}，不需要用 GPS 調焦距。</li>
<li><b>cam0：</b>B2 {b20['rmse_m']} m、H {h0['rmse_m']} m，每步誤差 {b20['step_err_rms_m']} m；爬升傾角 {t0[0]:+.1f}° / {t0[1]:+.1f}°，與 B 趟（{PB['B2_cam0']['tilt_deg']}）一致，確認是固定的安裝傾斜。</li>
<li>純影像 A：cam1 {a1['rmse_m']} m，但每步雜訊 {a1['step_err_rms_m']} m（B/H 的 3–4 倍）；cam0 A {a0['rmse_m']} m。</li>
</ul>
<img src="{img('fig1_tracks_zh.png')}"><div class=cap>圖 1　各方法航跡與 GPS。左：cam0；右：cam1。方塊 = 終點。</div>
<img src="{img('fig2_error_zh.png')}"><div class=cap>圖 2　位置誤差隨飛行變化（虛線 = cam0，實線 = cam1；綠底 = 爬升段；灰色 = 高度）。</div>

<div class=pb></div><h2>6. 各航段與航向</h2>
<table>
<tr><th>航段</th><th>GPS 長度</th><th>航跡方向</th><th>相對機頭</th><th>cam0 B2</th><th>cam0 H</th><th>cam1 B（羅盤）</th><th>cam1 H（影像）</th><th>Jetson cam1（原始）</th></tr>
{legrows}</table>
<div class=cap>每格 = VO 長度比例 / 方向誤差。第 1 段用於離線對齊（Jetson 不對齊）。＊第 5 段因紀錄中斷，只到 shot {shv[-1]}（Jetson cam1 到 shot {ji1['last_shot']}，該格以 — 表示）。</div>
<ul>
<li><b>羅盤航向的方法在第 2 段以後偏：</b>cam1 B {', '.join(f'{d:+.1f}°' for d in dir_('B_cam1'))}；影像航向的 cam1 H {', '.join(f'{d:+.1f}°' for d in dir_('H_cam1'))}。</li>
<li>影像航向與羅盤的差（相對第 1 段）：cam1 {', '.join(f'{c:+.1f}°' for c in cdiff['A_cam1'][1:])}，cam0 {', '.join(f'{c:+.1f}°' for c in cdiff['A_cam0'][1:])}。cam1 在轉彎後跳到約 −5° 就維持不變，是<b>羅盤</b>的跳動；cam0 則逐段變大，表示 cam0 的影像旋轉累加本身也有約 1°／段的漂移（魚眼邊緣特徵多、旋轉估計較不準），所以機上航向應以 cam1 為準。</li>
</ul>
<img src="{img('fig4_heading_zh.png')}"><div class=cap>圖 4　羅盤航向與影像累加航向（方法 A；以第 1 段平均值對齊羅盤）。</div>
<img src="{img('fig3_step_attitude_zh.png')}"><div class=cap>圖 3　每步誤差與 Pixhawk 機身姿態。</div>

<div class=pb></div><h2>7. Jetson 機上即時 VO（heading=image）</h2>
<table>
<tr><th>輸出</th><th>成功／總數</th><th>每步誤差 (m)</th><th>RMSE (m)</th><th>最大 (m)</th><th>終點 (m)</th><th>第 1 段對齊旋轉</th><th>對齊後 RMSE (m)</th></tr>
{jrows}</table>
<div class=cap>本表的 Jetson N/E 在 shot {shv[0]}（地面搬動之後、仍在地面）歸零，不用 GPS 對齊，也就是去掉第 1 節的 17 m 原點偏差後的 VO 本身品質；
Mission Planner 上看到的值要再加上約 17 m（第 1 節）。成功／總數含 shot 1–54 的地面配對。「同位移改羅盤航向」= vo_log.csv 的 vo_cmp_cum_*。
處理時間中位數 cam0 {ji0['ms_median']:.0f} ms、cam1 {ji1['ms_median']:.0f} ms。</div>
<ul>
<li><b>cam1 影像航向：RMSE {ji1['rmse_raw_m']} m、最大 {ji1['max_raw_m']} m，</b>第 1 段對齊只需轉 {ji1['align_rot_deg']:+.1f}°：
航向錨定（shot {ji1['anchor_shot']}，前 20 步羅盤平均）＋ 安裝 −7° 已經對準。與離線 H（{h1['rmse_m']} m，需 GPS 對齊）同一水準。</li>
<li>同一組位移改用羅盤：第 2 段後誤差升到 {jc1['max_raw_m']} m、終點 {jc1['end_raw_m']} m（羅盤偏約 5°），再次證明 heading=image 有效。</li>
<li><b>cam0 機上 {ji0['rmse_raw_m']} m 主要是設定問題：</b>第 1 段對齊需轉 {ji0['align_rot_deg']:+.1f}°，與離線擬合的 cam0 安裝 yaw（{b0['mount_yaw_deg']}°）相符；
誤差在離起飛點最遠時最大、飛回來時變小，正是整條航跡被轉了一個固定角度的特徵（圖 5）。</li>
<li>空中失敗：cam0 shot 62（5.2 m）、cam1 shot 62、63（5–8 m），都在爬升初期；處理時間最大 cam1 {ji1['ms_max']:.0f} ms，cam0 {ji0['ms_max']:.0f} ms 發生在地面搬動時（shot 36），空中都在 1 秒內。</li>
</ul>
<img src="{img('fig5_onboard_zh.png')}"><div class=cap>圖 5　Jetson 即時 VO（shot {shv[0]} 歸零、未對齊）與離線 H 比較；右下為 Jetson 使用的影像航向與羅盤。</div>

<div class=pb></div><h2>8. 與前幾趟比較</h2>
<table>
<tr><th>項目</th><th>12/09 B 趟</th><th>12/09 A 趟</th><th>12/13 B 趟</th><th>12/13 A 趟（本趟）</th></tr>
{cmp_rows}</table>
<div class=cap>12/09 兩趟 cam0 用估計焦距 f 610 px（未校正）；12/13 兩趟 cam0 用魚眼校正。12/13 兩趟紀錄都在空中中斷，航程不同（B 趟 {PB['B_cam1']['gps_path_m']} m、本趟 {h1['gps_path_m']} m），RMSE 不完全可比。</div>

<h2>9. 建議與已完成的程式修改</h2>
<b>9.1　已完成（2026-12-13，已 push 到 GitHub main；Jetson 上 <code>git pull</code> 後預設全部開啟）</b>
<table>
<tr><th>commit</th><th>修改</th><th>針對的問題</th><th>重播驗證（A 趟 cam1）</th><th>關閉方式</th></tr>
<tr class=best><td>7f53d00</td><td><b>起飛時重設 VO 原點：</b>第一張相對高度 ≥ 2 m 的照片，以它的 GPS 位置為 VO 原點。影像航向與錨定不重設；起飛前 VO 照常計算、到重設時丟掉。
vo_log.csv 新增 <code>origin_reset</code> 欄；Mission Planner 在起飛那一張一定更新位置（即使該步 VO 失敗）</td>
<td>第 1 節：地面搬動 16.7 m 造成 17.6 m 固定偏差</td><td>完整 230 張重播：RMSE 16.98 → <b>1.02 m</b>，終點 18.97 → 1.44 m；Jetson VO 執行緒在 shot 61（3.0 m）重設，重設前誤差 17.5 m</td>
<td><code>--origin-reset-alt 0</code></td></tr>
<tr><td>8bbfb8c</td><td><b>VO 失敗時用羅盤變化量補航向：</b>錨定窗口開始後，配對失敗的那一步把兩張照片間的羅盤 yaw<b>變化量</b>加進影像航向（不用絕對值，羅盤固定偏差不會帶進來）。
vo_log.csv 新增 <code>yaw_bridge_deg</code> 欄</td>
<td>錨定後不再用羅盤，失敗那一秒的轉角會永遠漏掉</td><td>在機頭轉動最大的 6 處強制失敗：航向最大誤差 7.7° → <b>1.8°</b>；實際飛行未觸發</td>
<td><code>--no-yaw-bridge</code></td></tr>
<tr><td>a7058e3</td><td><b>空中 VO 失敗時用平均速度補位移：</b>上一張 ≥ 10 m 時，失敗那一步以最近 3 步成功的平均速度 × 時間移動，最多連續 3 秒，之後停住等 VO 恢復。
下一步成功時只量下一秒，不會重複計算。vo_log.csv 新增 <code>fill_north_m</code> / <code>fill_east_m</code> 欄；照片仍標 <code>_VOfail</code></td>
<td>失敗一秒（2 m/s）位置就少 2 m</td><td>強制失敗處合計額外誤差（停住 → 補）：直線中段單次 15.7 → <b>1.5 m</b>、直線中段連續 5 秒 39.8 → 16.4 m、轉角附近單次 21.1 → 6.8 m、轉角附近連續 5 秒 55.3 → 36.9 m；實際飛行未觸發</td>
<td><code>--no-fail-fill</code>、<code>--fill-max-s</code></td></tr>
<tr><td>141931a</td><td>啟動腳本輸出只寫 log 檔、不經過 tee</td><td>第 2 節：終端機卡住導致程式在空中停住</td><td>—</td><td>—</td></tr>
</table>
<div class=note><b>平均速度補位移的已知限制：</b>正在煞車進轉角時失敗，會以巡航速度往前推而衝過頭（重播 shot 159：單次多約 2.3 m、連續 5 秒多約 4 m）；其他位置都比停住好。
曾試過「只在速度穩定時補」與「最後兩步等加速度外推」，都比較差：VO 單步方向有約 ±1 m 的左右抖動（累積時互相抵消），只看最後兩步會把抖動放大。
另外，繞回起點的航線上整趟 RMSE 會讓「停住」看起來較好（往返兩邊漏掉的位移互相抵消），所以上表用每個失敗處各自的額外誤差比較。</div>
<b>9.2　待辦</b>
<ul>
<li><b>下次飛行確認三項修改實際觸發的情況：</b>vo_log.csv 的 <code>origin_reset</code>（應只有起飛那一張為 1）、<code>yaw_bridge_deg</code>、<code>fill_north_m</code>／<code>fill_east_m</code>；log 結尾的摘要會列出補了幾步。</li>
<li><b>操作：</b>雖然原點已改在起飛重設，仍建議程式啟動後不要再搬動飛機（地面那段 VO 本來就不可信）。</li>
<li>Jetson：<b>mount_yaw0 設約 {float(b0['mount_yaw_deg']):.0f}°</b>（本趟 {b0['mount_yaw_deg']}°、B 趟 {PB['B_cam0']['mount_yaw_deg']}°），並加入 cam0 固定傾角約 {t0[0]:+.0f}°；mount_yaw1 −7° 保持。（尚未修改）</li>
<li>heading=image 維持；羅盤只用來起飛時錨定、偵測大跳動，以及 VO 失敗時補航向變化量。</li>
<li>log 卡住的問題已由 commit 141931a 修正；下次飛行確認 log 能完整到落地與「Done:」。</li>
</ul>
<div class=cap style="margin-top:10px">檔案：flight_analysis_20261213A/ – VO_result_20261213A.csv、VO_summary_20261213A.csv、VO_anim_20261213A_zh.mp4、fig1–7_zh.png、masks.jpg、
scripts/（lens.py、make_mask.py、vo_pairs.py、vo_methods.py、onboard.py、groundmove_zh.py、truncation_zh.py、plots_zh.py、onboard_plot_zh.py、animate_zh.py、make_report_zh.py）。</div>
</body></html>"""

html = re.sub(r"(?<=[^\x00-\x7f])\n(?=\S)", "", html)
hp = os.path.join(OUT, "report_20261213A_zh.html"); pdf = os.path.join(OUT, "VO_飛行分析報告_20261213A.pdf")
open(hp, "w", encoding="utf-8").write(html)
edge = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
tmp = os.path.join(OUT, "_tmp_report_zh.pdf")
subprocess.run([edge, "--headless", "--disable-gpu", "--user-data-dir=" + os.path.join(os.environ.get("TEMP", OUT), "edge_pdf_profile"), "--no-pdf-header-footer", f"--print-to-pdf={tmp}", "file:///" + hp.replace("\\", "/")],
               check=True, timeout=120)
try:
    os.replace(tmp, pdf)
except OSError:
    pdf = pdf[:-4] + "_new.pdf"; os.replace(tmp, pdf)
print("wrote", pdf, os.path.getsize(pdf))
