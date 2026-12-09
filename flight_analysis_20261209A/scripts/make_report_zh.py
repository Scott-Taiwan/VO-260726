"""20261209A 飛行 VO 分析報告（繁體中文）：traj.pkl + fig*_zh.png -> report_20261209A_zh.html -> PDF（Edge 列印）。
兩顆鏡頭都直接固定在機身（無雲台，檔名中的雲台數值完全不用），不使用關鍵幀。cam1 使用 ChArUco 校正結果。"""
import os, re, csv, json, math, pickle, subprocess, base64
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE); ROOT = os.path.dirname(OUT)
from lens import PH, F1  # noqa: E402
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
S = {s["variant"]: s for s in T["summ"]}; M = T["meta"]; res = T["res"]; gps = T["gps"]
g = lambda k: np.array([m[k] for m in M]); cr = T["alt"] > 45; shv = g("shot"); k0, kcl = T["k_c0"], T["k_cl"]
roll_b = float(np.sqrt(np.mean(g("roll")[cr] ** 2))); pitch_b = float(np.sqrt(np.mean(g("pitch")[cr] ** 2)))
CAL = json.load(open(f"{PH}/calib_cam1_used.json"))
LEGS = T["LEGS"]
PREV = {}
for f in ("A", "B"):
    PREV[f] = {r["variant"]: r for r in csv.DictReader(open(os.path.join(ROOT, f"flight_analysis_20261205{f}", f"VO_summary_20261205{f}.csv"), encoding="utf-8-sig"))}
R = pickle.load(open(os.path.join(HERE, "pairs.pkl"), "rb"))
failed = {c: [R[c]["frames"][i + 1].split("_")[2] for i, p in enumerate(R[c]["pairs"]) if not p["ok"]] for c in ("cam0", "cam1")}


def legs(v):
    out = []
    for i, j in LEGS:
        gg, d = gps[j] - gps[i], v[j] - v[i]
        out.append((float(np.linalg.norm(d) / np.linalg.norm(gg)), float(np.degrees(np.arctan2(gg[0] * d[1] - gg[1] * d[0], gg @ d)))))
    return out


hd = lambda i, j: float(np.degrees(np.arctan2(*(gps[j] - gps[i]))) % 360)
LCOLS = ("B2_cam0", "H_cam0", "B_cam1", "H_cam1", "A_cam1")
LR = {k: legs(res[k]["vo"]) for k in LCOLS}
legrows = ""
for n, (i, j) in enumerate(LEGS):
    rel = (hd(i, j) - M[i]["yaw"] + 180) % 360 - 180
    cells = "".join(f"<td>×{LR[k][n][0]:.2f} / {LR[k][n][1]:+.1f}°</td>" for k in LCOLS)
    legrows += f"<tr><td>第 {n + 1} 段（shot {shv[i]}–{shv[j]}）</td><td>{np.linalg.norm(gps[j] - gps[i]):.0f} m</td><td>{rel:+.0f}°</td>{cells}</tr>\n"
dir_ = lambda k: [d for _, d in LR[k]][1:]
comp = g("yaw")
cdiff = {}
for nm in ("A_cam0", "A_cam1"):
    c = [float(np.mean((comp - res[nm]["head"])[i:j + 1])) for i, j in LEGS]; cdiff[nm] = [x - c[0] for x in c]

DESC = {"A": "A 純影像", "B": "B ＋機身姿態", "B2": "B2 ＋機身姿態＋爬升校正", "H": "H 同 B2，改用影像航向"}
rows = ""
for name in ("A_cam0", "B_cam0", "B2_cam0", "H_cam0", "A_cam1", "B_cam1", "B2_cam1", "H_cam1"):
    s = S[name]; mdl, cam = name.split("_")
    rows += (f"<tr{' class=best' if name == 'B_cam1' else ''}><td>{cam} {'166° 魚眼' if cam == 'cam0' else '77°'}</td><td>{DESC[mdl]}</td>"
             f"<td>{s['step_err_rms_m']}</td><td>{s['scale_vo_over_gps']}</td><td>{res[name]['err'][k0]:.1f}</td><td>{s['rmse_m']}</td><td>{s['max_m']}</td>"
             f"<td>{s['end_m']}（{float(s['end_pct']):.1f}%）</td><td>{s['best_rmse_m']}</td></tr>\n")

PREV["9B"] = {r["variant"]: r for r in csv.DictReader(open(os.path.join(ROOT, "flight_analysis_20261209B", "VO_summary_20261209B.csv"), encoding="utf-8-sig"))}
J = pickle.load(open(os.path.join(HERE, "onboard.pkl"), "rb")); js = J["summ"]
LJ = legs(J["raw"]); LJa = legs(J["vo"])
cmp_rows = ""
for lbl, key, fld in (("cam1 B（羅盤航向）RMSE (m)", "B_cam1", "rmse_m"), ("cam1 H（影像航向）RMSE (m)", "H_cam1", "rmse_m"),
                      ("cam1 B 每步誤差 (m)", "B_cam1", "step_err_rms_m"), ("cam1 B 尺度（VO / GPS）", "B_cam1", "scale_vo_over_gps"),
                      ("cam0 B RMSE (m)", "B_cam0", "rmse_m"), ("cam0 H RMSE (m)", "H_cam0", "rmse_m"), ("cam0 B2 爬升傾角 (°)", "B2_cam0", "tilt_deg")):
    cells = "".join(f"<td>{PREV[f][key][fld] if key in PREV[f] else '—'}</td>" for f in ("A", "B", "9B"))
    cmp_rows += f"<tr><td>{lbl}</td>{cells}<td><b>{S[key][fld]}</b></td></tr>\n"
b0, b20, b1, b21, a1, h1, h0, a0 = (S[k] for k in ("B_cam0", "B2_cam0", "B_cam1", "B2_cam1", "A_cam1", "H_cam1", "H_cam0", "A_cam0"))
t0 = [float(x) for x in b20["tilt_deg"].split("/")]; t1 = [float(x) for x in b21["tilt_deg"].split("/")]
leg1 = f"shot {shv[k0]}–{shv[T['k_al']]}"
rng = lambda L: f"{min(L):+.1f}° ~ {max(L):+.1f}°"
MISSING = {"cam0": [66, 68, 75, 76, 89, 105], "cam1": [88, 90, 96, 109, 120, 141]}


def img(name):
    return "data:image/png;base64," + base64.b64encode(open(os.path.join(OUT, name), "rb").read()).decode()


html = f"""<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><title>VO 飛行分析報告 2026-12-09 A</title>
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
.note {{ background: #FFF8E1; border-left: 4px solid #E0A800; padding: 5px 10px; margin: 6px 0; font-size: 9.5pt; }}
img {{ page-break-inside: avoid; width: 100%; margin: 4px 0 0 0; }}
.cap {{ font-size: 8.5pt; color: #555; margin: 0 0 8px 0; }}
ul {{ margin: 3px 0; padding-left: 18px; }} li {{ margin: 3px 0; }}
.facts td {{ border: none; padding: 1px 8px 1px 0; }} .facts td:first-child {{ color: #555; width: 22%; }}
.pb {{ page-break-before: always; }}
</style></head><body>
<h1>視覺里程計（VO）飛行分析報告 – 2026-12-09 第 A 趟</h1>
<div class=sub>雙鏡頭皆固定安裝在機身（cam0 166° 魚眼；cam1 77°，ChArUco 校正）・逐張配對 VO（不使用關鍵幀）・與 Pixhawk GPS 比對・含 Jetson 機上即時 VO</div>

<div class=box><b>結論摘要：</b>
本趟最佳是 <b>cam1 ＋機身姿態＋影像航向（方法 H）</b>：RMSE <b>{h1['rmse_m']} m</b>、最大 {h1['max_m']} m、終點 <b>{h1['end_m']} m</b>（巡航航程 {h1['gps_path_m']} m 的 {float(h1['end_pct']):.1f}%），
五段航段方向都在 {rng([d for _, d in LR['H_cam1']])} 之內。用羅盤航向的 cam1 B 為 {b1['rmse_m']} m，第 2–5 段方向偏 {rng(dir_('B_cam1'))}。<br>
<b>羅盤再次偏移：</b>第 1 段之後羅盤與 cam1 影像航向一直差約 {abs(np.mean(cdiff['A_cam1'][1:])):.0f}°（與 12/09 B 趟同方向、大小相近）；影像航向與羅盤的每秒變化高度相關，偏的是羅盤的「定值」。<br>
<b>Jetson 機上即時 VO（cam1）運作正常：</b>每張處理 {js['ms_median']:.0f} ms（最多 {js['ms_max']:.0f} ms），空中沒有失敗，每步誤差 {js['step_err_rms_m']} m；
原始輸出 RMSE {js['rmse_raw_m']} m、終點 {js['end_raw_m']} m。主要誤差是<b>安裝 yaw 設為 0</b>（實際約 {math.degrees(T['res']['B_cam1']['mount']):.0f}°），以第 1 段對齊後 {js['rmse_m']} m，與離線方法 B 相同。<br>
cam0 魚眼仍較差（B {b0['rmse_m']} m、H {h0['rmse_m']} m）：爬升傾角與 B 趟幾乎相同（{t0[0]:+.1f}° / {t0[1]:+.1f}°），影像航向也比 cam1 漂得多，需要正式的魚眼校正。</div>

<div class=note><b>資料備註：</b>photo_log.csv 有 246 張的完整紀錄，但資料夾中 cam0 少了 shot {', '.join(map(str, MISSING['cam0']))}，cam1 少了 shot {', '.join(map(str, MISSING['cam1']))}
（推測是從 Jetson 複製時遺失）。為了讓兩顆鏡頭共用同一組時間／GPS，本分析只用<b>兩顆都有的 {len(M)} 張</b>；缺照片處相鄰兩張間隔 2–4 秒（最多約 8 m），仍有足夠重疊。
Jetson 即時 VO 是在機上用完整照片跑的，不受影響。雲台數值一律不使用；不使用關鍵幀。cam0 遮罩沿用 B 趟（同一架機，起落架位置相同）。</div>

<h2>1. 飛行與資料</h2>
<table class=facts>
<tr><td>照片</td><td>分析 {len(M)} 張（shot {shv[0]}–{shv[-1]}；shot 1–60 在地面，未放入資料夾），每秒 1 張，1280×720；曝光 cam0 1 ms、cam1 5 ms（B 趟兩顆都是 1 ms）</td></tr>
<tr><td>飛行剖面</td><td>垂直爬升到 50 m（shot {shv[kcl]}–{shv[k0]}，GPS 水平移動 {T['climb_gps']:.2f} m）→ {len(LEGS)} 段直線組成的封閉航線（約 2 m/s）→ 回到起飛點上空 → 垂直下降；
紀錄在 shot {shv[-1]}（高度 {M[-1]['alt']:.1f} m，下降中）結束</td></tr>
<tr><td>GPS 航程</td><td>{b1['gps_path_m']} m（B 趟 {PREV['9B']['B_cam1']['gps_path_m']} m）</td></tr>
<tr><td>航向</td><td>全程維持約 241°（沒有轉向，以側飛、倒飛方式飛完航線）</td></tr>
<tr><td>姿態（巡航段）</td><td>機身 roll RMS {roll_b:.1f}°、pitch RMS {pitch_b:.1f}°</td></tr>
<tr><td>鏡頭</td><td>cam1：ChArUco 校正（與 B 趟同一份 calib_cam1_used.json，f {F1:.0f} px）；cam0：等距離魚眼 f 610 px（估計值，未校正）</td></tr>
</table>

<h2>2. 分析方法（與 12/09 B 趟相同）</h2>
<ul>
<li><b>特徵配對：</b>CLAHE ＋ RootSIFT、雙向比率測試、RANSAC 相似轉換、導引式再配對；cam1 先去畸變，cam0 遮蔽起落架。
兩顆鏡頭都是 {len(M) - 1} 組中 {len(M) - 1 - len(failed['cam0'])} 組成功，失敗的都在地面（shot {', '.join(failed['cam0'])}）。</li>
<li><b>A</b> 純影像；<b>B</b> ＋機身 roll/pitch/yaw（羅盤）；<b>B2</b> ＝ B ＋爬升段傾角校正（不用 GPS）；<b>H</b> ＝ B2，但航向用影像累加旋轉，起飛後不看羅盤。</li>
<li><b>Jetson 即時 VO（J）：</b>photo_capture_dualcam_GPS_ATT_VO.py 在機上對 cam1 逐張計算（校正鏡頭、機身姿態、羅盤航向、安裝 yaw 0），結果在 vo_log.csv；本報告在起飛點歸零後評估。</li>
<li><b>對齊：</b>每組結果只用一個固定旋轉角，以第 1 段直線航段（{leg1}）擬合；J 另外也評估「完全不對齊」的原始輸出。</li>
</ul>

<div class=pb></div><h2>3. 結果</h2>
<table>
<tr><th>鏡頭</th><th>方法</th><th>每步誤差 RMS (m)</th><th>尺度 VO/GPS</th><th>巡航開始誤差 (m)</th><th>RMSE (m)</th><th>最大 (m)</th><th>終點誤差 (m)</th><th>最佳對齊 RMSE</th></tr>
{rows.replace("<tr class=best>", "<tr>").replace("<tr><td>cam1 77°</td><td>H 同 B2", "<tr class=best><td>cam1 77°</td><td>H 同 B2")}</table>
<div class=cap>每步誤差 = 巡航段每步位移與 GPS 位移的差。巡航開始誤差 = 爬升結束（shot {shv[k0]}）時的位置誤差。最佳對齊 = 用整趟擬合旋轉（樂觀上限）。</div>
<ul>
<li><b>cam1：</b>H（影像航向）RMSE {h1['rmse_m']} m 最好；B2 的爬升校正（傾角 {t1[0]:+.1f}° / {t1[1]:+.1f}°）把 B 由 {b1['rmse_m']} 降到 {b21['rmse_m']} m；
方法 A 的 RMSE（{a1['rmse_m']} m）也不差，但每步雜訊 {a1['step_err_rms_m']} m，約為 B/H 的 2.5–5 倍。</li>
<li><b>cam0：</b>B2 把爬升漂移（{b0['climb_drift_m']} m）歸零，巡航開始誤差 {res['B_cam0']['err'][k0]:.1f} → {res['B2_cam0']['err'][k0]:.1f} m，但巡航中方向偏得更多，整趟 RMSE 反而 {b0['rmse_m']} → {b20['rmse_m']} m；
H 為 {h0['rmse_m']} m。方法 A 在 cam0 上失敗（{a0['rmse_m']} m）。</li>
<li>尺度：cam1 B/B2 ×{b1['scale_vo_over_gps']}–×{b21['scale_vo_over_gps']}，與 B 趟（×0.98）一致，校正焦距不需要用 GPS 調整。</li>
</ul>
<img src="{img('fig1_tracks_zh.png')}"><div class=cap>圖 1　各方法航跡與 GPS。左：cam0；右：cam1。方塊 = 終點。</div>
<img src="{img('fig2_error_zh.png')}"><div class=cap>圖 2　位置誤差隨飛行變化（虛線 = cam0，實線 = cam1；綠底 = 爬升段；灰色 = 高度）。</div>

<div class=pb></div><h2>4. 各航段與航向</h2>
<table>
<tr><th>航段</th><th>GPS 長度</th><th>相對機頭</th><th>cam0 B2（羅盤）</th><th>cam0 H（影像航向）</th><th>cam1 B（羅盤）</th><th>cam1 H（影像航向）</th><th>cam1 A（純影像）</th></tr>
{legrows}</table>
<div class=cap>每格 = VO 長度比例 / 方向誤差。第 1 段用於對齊。</div>
<ul>
<li><b>羅盤航向的方法逐段偏正：</b>cam1 B {', '.join(f'{d:+.1f}°' for d in dir_('B_cam1'))}；cam0 B2 {', '.join(f'{d:+.1f}°' for d in dir_('B2_cam0'))}。</li>
<li><b>cam1 影像航向（H）每段都在 ±2° 內：</b>{', '.join(f'{d:+.1f}°' for d in dir_('H_cam1'))}。
影像航向與羅盤的差（相對第 1 段）：cam1 {', '.join(f'{c:+.0f}°' for c in cdiff['A_cam1'][1:])}，幾乎是定值；兩者每秒變化的相關係數約 0.96。</li>
<li><b>cam0 的影像航向本身也在漂：</b>與羅盤的差 {', '.join(f'{c:+.0f}°' for c in cdiff['A_cam0'][1:])}，逐段變大（圖 4 中約 shot 145 與 222 各跳一次），所以 cam0 H 的方向在 {rng(dir_('H_cam0'))} 間。</li>
<li>圖 4：羅盤與影像航向主要是在<b>第 1 段巡航</b>期間分開（約 6–12°），之後大致平行；12/09 B 趟也是同樣的情形。可能是飛行狀態（電流、姿態）改變時羅盤受到干擾。</li>
</ul>
<img src="{img('fig4_heading_zh.png')}"><div class=cap>圖 4　羅盤航向與影像累加航向（方法 A；以第 1 段平均值對齊羅盤）。</div>
<img src="{img('fig3_step_attitude_zh.png')}"><div class=cap>圖 3　每步誤差與 Pixhawk 機身姿態。</div>

<div class=pb></div><h2>5. Jetson 機上即時 VO（cam1）</h2>
<table>
<tr><th>項目</th><th>數值</th></tr>
<tr><td>處理時間（Jetson Orin Nano）</td><td>中位數 {js['ms_median']:.0f} ms、最大 {js['ms_max']:.0f} ms（拍照間隔 1 秒）</td></tr>
<tr><td>成功／總數</td><td>{js['n_ok']} / {js['n_rows']}；空中失敗 {js['n_fail_air']} 次（失敗全在起飛前的地面）</td></tr>
<tr><td>每步誤差（巡航）</td><td>{js['step_err_rms_m']} m（離線 B {b1['step_err_rms_m']} m）</td></tr>
<tr><td>原始輸出（不對齊）</td><td>RMSE {js['rmse_raw_m']} m、最大 {js['max_raw_m']} m、終點 {js['end_raw_m']} m；各段方向 {', '.join(f'{d:+.1f}°' for _, d in LJ)}</td></tr>
<tr><td>第 1 段對齊後</td><td>RMSE {js['rmse_m']} m、終點 {js['end_m']} m（對齊旋轉 {js['align_rot_deg']:+.1f}°）；各段方向 {', '.join(f'{d:+.1f}°' for _, d in LJa)}</td></tr>
</table>
<ul>
<li><b>機上程式與離線方法 B 結果一致</b>（對齊後 {js['rmse_m']} 對 {b1['rmse_m']} m），每步誤差相近（{js['step_err_rms_m']} 對 {b1['step_err_rms_m']} m），可以即時執行。</li>
<li>原始輸出第 1 段就偏 {LJ[0][1]:+.1f}°：機上設定 mount_yaw1 = 0，而離線擬合的 cam1 安裝 yaw 約 {math.degrees(T['res']['B_cam1']['mount']):+.1f}°。
後段方向看起來較小，是安裝 yaw 誤差與羅盤偏移剛好互相抵消，不是更準。</li>
<li>要再改善：(1) 設定正確的 mount_yaw1（可用 GPS 正常時的一段直線自動估計）；(2) 航向改用影像旋轉（方法 H），本趟可由 {b1['rmse_m']} m 降到 {h1['rmse_m']} m。</li>
</ul>
<img src="{img('fig5_onboard_zh.png')}"><div class=cap>圖 5　Jetson 即時 VO 原始輸出與對齊後，和離線方法 B、H 比較。</div>

<div class=pb></div><h2>6. 與前幾趟比較</h2>
<table>
<tr><th>項目</th><th>12/05 A 趟（cam1 雲台）</th><th>12/05 B 趟（cam1 雲台）</th><th>12/09 B 趟</th><th>12/09 A 趟（本趟）</th></tr>
{cmp_rows}</table>
<div class=cap>12/05 沒有方法 H / B2（「—」）。12/05 的 cam1 用估計焦距 1211 px，12/09 兩趟用 ChArUco 校正。</div>

<h2>7. 發現</h2>
<ul>
<li><b>cam1 固定安裝＋校正＋影像航向是目前最好的逐張組合：</b>12/09 A 趟 {h1['rmse_m']} m、B 趟 {PREV['9B']['H_cam1']['rmse_m']} m，不用 GPS 調任何參數。</li>
<li><b>羅盤在 12/09 兩趟都偏了約 5–7°，</b>而且都是在第 1 段巡航期間出現，之後維持定值；依賴羅盤的 B/B2 和 Jetson 即時 VO 都受影響。</li>
<li><b>cam0 的爬升傾角兩趟一致</b>（A 趟 {t0[0]:+.1f}° / {t0[1]:+.1f}°，B 趟 {float(PREV['9B']['B2_cam0']['tilt_deg'].split('/')[0]):+.1f}° / {float(PREV['9B']['B2_cam0']['tilt_deg'].split('/')[1]):+.1f}°），表示是固定的鏡頭主點／安裝偏差，可用校正一次解決。</li>
<li><b>Jetson 即時 VO 速度足夠</b>（{js['ms_median']:.0f} ms），結果與離線一致；目前最大的誤差來源是沒有設定安裝 yaw。</li>
</ul>

<h2>8. 建議</h2>
<ul>
<li>Jetson 即時 VO：設定 mount_yaw1（約 {math.degrees(T['res']['B_cam1']['mount']):+.0f}°，或起飛後自動估計），並把航向改為影像旋轉累加（起飛時用羅盤定初值），羅盤只用來偵測大跳動。</li>
<li>重新做羅盤校正，並檢查電源線／電調與 GPS-羅盤模組的距離；兩趟都在第 1 段出現定值偏移，值得在地面以不同油門測試。</li>
<li>用 ChArUco 板做 cam0 魚眼正式校正；校正後重跑 12/09 A、B 兩趟。</li>
<li>從 Jetson 補回遺失的 12 張照片（cam0 6 張、cam1 6 張）可讓本趟分析完整，不過對結論影響不大。</li>
</ul>
<div class=cap style="margin-top:10px">檔案：flight_analysis_20261209A/ – VO_result_20261209A.csv、VO_summary_20261209A.csv、VO_anim_20261209A_zh.mp4（中文回放影片）、fig1–5_zh.png、masks.jpg、
scripts/（lens.py、make_mask.py、vo_pairs.py、vo_methods.py、onboard.py、plots_zh.py、onboard_plot_zh.py、animate_zh.py、make_report_zh.py）。</div>
</body></html>"""

html = re.sub(r"(?<=[^\x00-\x7f])\n(?=\S)", "", html)
hp = os.path.join(OUT, "report_20261209A_zh.html"); pdf = os.path.join(OUT, "VO_飛行分析報告_20261209A.pdf")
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
