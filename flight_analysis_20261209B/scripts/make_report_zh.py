"""20261209B 飛行 VO 分析報告（繁體中文）：traj.pkl + fig*_zh.png -> report_20261209B_zh.html -> PDF（Edge 列印）。
兩顆鏡頭都直接固定在機身（無雲台，檔名中的雲台數值完全不用），不使用關鍵幀。cam1 使用 ChArUco 校正結果。"""
import os, re, csv, json, pickle, subprocess, base64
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

cmp_rows = ""
for lbl, key, fld in (("cam1 方法 B 每步誤差 RMS (m)", "B_cam1", "step_err_rms_m"), ("cam1 方法 B 尺度（VO / GPS）", "B_cam1", "scale_vo_over_gps"),
                      ("cam1 方法 B RMSE (m)", "B_cam1", "rmse_m"), ("cam1 方法 A RMSE (m)", "A_cam1", "rmse_m"),
                      ("cam0 方法 B 每步誤差 RMS (m)", "B_cam0", "step_err_rms_m"), ("cam0 方法 B RMSE (m)", "B_cam0", "rmse_m"),
                      ("cam0 方法 A RMSE (m)", "A_cam0", "rmse_m")):
    cmp_rows += f"<tr><td>{lbl}</td><td>{PREV['A'][key][fld]}</td><td>{PREV['B'][key][fld]}</td><td><b>{S[key][fld]}</b></td></tr>\n"
b0, b20, b1, b21, a1, h1, h0 = (S[k] for k in ("B_cam0", "B2_cam0", "B_cam1", "B2_cam1", "A_cam1", "H_cam1", "H_cam0"))
t0 = [float(x) for x in b20["tilt_deg"].split("/")]; t1 = [float(x) for x in b21["tilt_deg"].split("/")]
leg1 = f"shot {shv[k0]}–{shv[T['k_al']]}"


def img(name):
    return "data:image/png;base64," + base64.b64encode(open(os.path.join(OUT, name), "rb").read()).decode()


html = f"""<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><title>VO 飛行分析報告 2026-12-09 B</title>
<style>
@page {{ size: A4; margin: 14mm; }}
body {{ font-family: 'Microsoft JhengHei', 'Segoe UI', sans-serif; font-size: 10pt; color: #222; line-height: 1.5; }}
h1 {{ font-size: 18pt; color: #1F3A5F; margin: 0 0 2px 0; }}
h3 {{ page-break-after: avoid; font-size: 11pt; color: #1F3A5F; margin: 10px 0 4px 0; }}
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
<h1>視覺里程計（VO）飛行分析報告 – 2026-12-09 第 B 趟</h1>
<div class=sub>雙鏡頭皆固定安裝在機身（cam0 166° 魚眼；cam1 77°，ChArUco 校正）・逐張配對 VO（不使用關鍵幀）・與 Pixhawk GPS 比對</div>

<div class=box><b>結論摘要：</b>
cam1 改成固定安裝並使用 ChArUco 校正後，<b>方法 B（＋機身姿態）的每步誤差降到 {b1['step_err_rms_m']} m</b>（12/05 裝在雲台上時約 3.4–3.6 m），
尺度 ×{b1['scale_vo_over_gps']}（12/05 為 ×1.52–1.54），校正焦距 {F1:.0f} px 不需要再用 GPS 調整。
cam1 方法 B 全程 RMSE <b>{b1['rmse_m']} m</b>、終點 {b1['end_m']} m（總航程 {b1['gps_path_m']} m 的 {float(b1['end_pct']):.1f}%）；
方法 A 的 RMSE 略低（{a1['rmse_m']} m），但每步雜訊是 B 的 5 倍（{a1['step_err_rms_m']} m）。<br>
剩下的位置誤差主要來自<b>羅盤航向</b>：用羅盤的 cam1 B、cam0 B2 第 2–5 段方向偏 +2° ~ +9°；第 1 段之後羅盤與兩顆鏡頭的影像航向一直差約 4–6°。
改用影像累加航向（方法 H，起飛後不看羅盤）航段方向就回到 ±4° 內：cam1 RMSE {b1['rmse_m']} → <b>{h1['rmse_m']} m</b>、終點 {b1['end_m']} → {h1['end_m']} m；
cam0 改善最多，{b20['rmse_m']} → <b>{h0['rmse_m']} m</b>。<br>
cam0 魚眼：爬升段校正（B2，不用 GPS）把巡航開始時的誤差從 {res['B_cam0']['err'][k0]:.1f} m 降到 {res['B2_cam0']['err'][k0]:.1f} m；
即使改用影像航向，各航段長度／方向仍比 cam1 分散，仍建議做正式的魚眼校正。</div>

<div class=note><b>修正說明（本版）：</b>沿用自 12/05 的程式在輸出「影像累加航向」時正負號相反（與羅盤每秒變化的相關係數為 −0.95，修正後 +0.93）。
方法 A/B/B2 的航跡與誤差不受影響；受影響的是方法 H、圖 4 與「影像航向 vs 羅盤」的數字。本版已全部修正，上一版「影像航向較差、羅盤較好」的結論是錯的。
12/05 A/B 兩份報告的圖 4 與航向差值也有同樣的正負號問題（其航段方向比較不受影響）。</div>

<div class=note><b>本趟設定：</b>兩顆鏡頭都沒有裝在雲台上，檔名尾端的雲台數值（GR/GP/GY）<b>一律不使用</b>，所以沒有上次的方法 C。
依要求<b>不使用關鍵幀 VO</b>，全部是逐張（相鄰兩張）配對。cam0 的起落架位置與 11/29 遮罩不同，本趟重畫了遮罩（masks.jpg）。</div>

<h2>1. 飛行與資料</h2>
<table class=facts>
<tr><td>照片</td><td>每顆鏡頭 {len(M)} 張（shot {shv[0]}–{shv[-1]}；shot 1–51 在地面，未放入資料夾），每秒 1 張，1280×720，曝光 1 ms，共 {T['t'][-1]:.0f} 秒</td></tr>
<tr><td>飛行剖面</td><td>垂直爬升到 50 m（shot {shv[kcl]}–{shv[k0]}，GPS 水平移動僅 {T['climb_gps']:.2f} m）→ {len(LEGS)} 段直線組成的封閉航線（約 2 m/s）→ 回到起飛點上空 → 垂直下降</td></tr>
<tr><td>GPS 航程</td><td>總長 {b1['gps_path_m']} m</td></tr>
<tr><td>航向</td><td>全程維持約 253°（沒有轉向，以側飛、倒飛方式飛完航線）</td></tr>
<tr><td>姿態（巡航段）</td><td>機身 roll RMS {roll_b:.1f}°、pitch RMS {pitch_b:.1f}°（兩顆鏡頭都跟著機身動）</td></tr>
<tr><td>cam1 校正</td><td>calib_cam1_used.json：針孔＋5 項畸變，fx {CAL['K'][0][0]:.1f}、fy {CAL['K'][1][1]:.1f} px，主點偏移 ({CAL['pp_offset_px'][0]}, {CAL['pp_offset_px'][1]}) px，{CAL['n_views']} 張，重投影誤差 {CAL['rms_px']} px</td></tr>
<tr><td>cam0 鏡頭模型</td><td>等距離魚眼，f 610 px（12/05 A 趟由航段長度擬合），主點 = 影像中心（未校正）</td></tr>
</table>

<h2>2. 分析方法</h2>
<ul>
<li><b>特徵配對（與上次相同）：</b>CLAHE ＋ RootSIFT、雙向比率測試、RANSAC 相似轉換、導引式再配對；cam1 先用校正參數去畸變。
兩顆鏡頭都是 232 組中 227 組成功，失敗的都在地面（cam0 shot {', '.join(failed['cam0'])}；cam1 shot {', '.join(failed['cam1'])}）。</li>
<li><b>方法 A</b> 純影像：假設垂直向下，航向由影像旋轉累加。</li>
<li><b>方法 B</b> ＋機身姿態：每個配對點依 Pixhawk 的 roll/pitch/yaw（羅盤）投影到地面，再求位移。</li>
<li><b>方法 B2</b>（新）＝ B ＋爬升校正：假設垂直爬升時沒有水平移動，求一個固定的鏡頭安裝傾角讓爬升段 VO 水平漂移為零。<b>不用 GPS</b>，
是上次關鍵幀「主點修正」在逐張方法上的對應做法。</li>
<li><b>方法 H</b>（測試）＝ B2，但航向改用「起飛時的羅盤值＋影像累加旋轉」，飛行中完全不看羅盤，用來檢查上次「影像航向比羅盤準」的結論。</li>
<li><b>對齊：</b>每組結果只用一個固定旋轉角，以第 1 段直線航段（{leg1}）擬合；其餘航段不參與。</li>
</ul>

<div class=pb></div><h2>3. 結果</h2>
<table>
<tr><th>鏡頭</th><th>方法</th><th>每步誤差 RMS (m)</th><th>尺度 VO/GPS</th><th>巡航開始誤差 (m)</th><th>RMSE (m)</th><th>最大 (m)</th><th>終點誤差 (m)</th><th>最佳對齊 RMSE</th></tr>
{rows}</table>
<div class=cap>每步誤差 = 巡航段每 1 秒位移與 GPS 位移的差。尺度 = 巡航段每步 VO 長度 / GPS 長度的中位數。巡航開始誤差 = 爬升結束（shot {shv[k0]}）時的位置誤差。最佳對齊 = 用整趟飛行擬合旋轉（樂觀上限）。</div>
<ul>
<li><b>cam1 固定安裝＋校正是本趟最大的改善：</b>方法 B 每步誤差 {b1['step_err_rms_m']} m、尺度 ×{b1['scale_vo_over_gps']}，各航段長度比例 ×0.92–×0.99。
上次 cam1 在雲台上時，雲台實際指向的晃動無法量測，每步誤差約 3 m；固定在機身上後，Pixhawk 姿態就是鏡頭姿態，問題消失。</li>
<li>cam1 的 B2 幾乎沒變（傾角 {t1[0]:+.1f}° / {t1[1]:+.1f}°，爬升漂移 {b1['climb_drift_m']} m → 0）：cam1 安裝本身就很正，校正主點也準。</li>
<li><b>cam0：</b>方法 B 爬升時就漂了 {b0['climb_drift_m']} m，B2 用傾角 {t0[0]:+.1f}° / {t0[1]:+.1f}° 把它歸零（與 12/05 關鍵幀需要的主點修正同一個現象），
巡航開始誤差 {res['B_cam0']['err'][k0]:.1f} → {res['B2_cam0']['err'][k0]:.1f} m；但巡航段航段誤差較大，整趟 RMSE 沒有改善（{b0['rmse_m']} → {b20['rmse_m']} m）。</li>
<li>方法 A（純影像）在兩顆鏡頭上每步雜訊都約 1.5 m，轉角處有尖峰（圖 3）；cam1 A 的 RMSE 雖然最低，但各航段方向在 {min(dir_('A_cam1')):+.1f}° ~ {max(dir_('A_cam1')):+.1f}° 之間跳動（第 4 節），不代表較可靠。</li>
</ul>
<img src="{img('fig1_tracks_zh.png')}"><div class=cap>圖 1　各方法航跡與 GPS。左：cam0；右：cam1。方塊 = 終點。</div>
<img src="{img('fig2_error_zh.png')}"><div class=cap>圖 2　位置誤差隨飛行變化（虛線 = cam0，實線 = cam1；綠底 = B2 使用的爬升段；灰色 = 高度）。</div>

<div class=pb></div><h2>4. 各航段比較與航向來源</h2>
<table>
<tr><th>航段</th><th>GPS 長度</th><th>相對機頭</th><th>cam0 B2（羅盤）</th><th>cam0 H（影像航向）</th><th>cam1 B（羅盤）</th><th>cam1 H（影像航向）</th><th>cam1 A（純影像）</th></tr>
{legrows}</table>
<div class=cap>每格 = VO 長度比例 / 方向誤差。第 1 段用於對齊，所以方向接近 0°。B、B2 用羅盤航向；H、A 用影像累加航向。</div>
<ul>
<li><b>羅盤航向的方法在後段一致偏正：</b>cam1 B {', '.join(f'{d:+.1f}°' for d in dir_('B_cam1'))}；cam0 B2 {', '.join(f'{d:+.1f}°' for d in dir_('B2_cam0'))}。</li>
<li><b>影像航向的方法 H 則維持在小範圍內：</b>cam1 H {', '.join(f'{d:+.1f}°' for d in dir_('H_cam1'))}；cam0 H {', '.join(f'{d:+.1f}°' for d in dir_('H_cam0'))}。
兩顆鏡頭獨立算出的影像航向彼此一致，每秒變化也與羅盤高度相關（相關係數約 0.93），但在第 1 段之後與羅盤保持一個約 4–6° 的差
（相對第 1 段：cam0 {', '.join(f'{c:+.0f}°' for c in cdiff['A_cam0'][1:])}，cam1 {', '.join(f'{c:+.0f}°' for c in cdiff['A_cam1'][1:])}），與 B/B2 的方向誤差大小相當。</li>
<li>結論：<b>本趟偏掉的是羅盤，影像航向較準</b>，與 12/05 B 趟的結論一致。</li>
<li>cam0 即使用影像航向（H），第 3 段方向仍偏 {dir_('H_cam0')[1]:+.1f}°、長度 ×0.94–×1.00，比 cam1 分散，魚眼模型（f、主點、畸變都是估計值）仍需正式校正。</li>
<li>方法 A 雖然也用影像航向，但沒有用機身 roll/pitch 修正，每步雜訊大（約 1.5 m），航段方向在 {min(dir_('A_cam1')):+.1f}° ~ {max(dir_('A_cam1')):+.1f}° 間跳動。</li>
</ul>
<img src="{img('fig4_heading_zh.png')}"><div class=cap>圖 4　羅盤航向與影像累加航向（方法 A，正負號已修正）。</div>
<img src="{img('fig3_step_attitude_zh.png')}"><div class=cap>圖 3　每步誤差與 Pixhawk 機身姿態。cam1 B/B2 每步雜訊約 0.3 m，cam0 約 0.5 m；A 在轉角處有大尖峰。</div>

<div class=pb></div><h2>5. 與 12/05 兩趟比較（逐張方法）</h2>
<table>
<tr><th>項目</th><th>12/05 A 趟（cam1 在雲台）</th><th>12/05 B 趟（cam1 在雲台）</th><th>12/09 B 趟（兩顆都固定）</th></tr>
{cmp_rows}</table>
<div class=cap>12/05 的 cam1 用估計焦距 1211 px；本趟用 ChArUco 校正（{F1:.0f} px）。12/05 的關鍵幀結果不在此表（本趟未使用關鍵幀）。</div>

<h2>6. 發現</h2>
<ul>
<li><b>鏡頭固定在機身＋正式校正，是逐張 VO 最有效的改善：</b>cam1 方法 B 每步誤差 3.4–3.6 m → {b1['step_err_rms_m']} m，尺度誤差 +50% → {100 * (float(b1['scale_vo_over_gps']) - 1):+.0f}%。
cam1 方法 B 的 RMSE（{b1['rmse_m']} m）也比 12/05 兩趟的 cam1 方法 B（{PREV['A']['B_cam1']['rmse_m']} / {PREV['B']['B_cam1']['rmse_m']} m）好；
12/05 A 趟關鍵幀最佳約 2.0 m，本趟未使用關鍵幀。</li>
<li><b>剩下的誤差大多來自羅盤航向：</b>cam1 B 的航段長度都在 ×0.92–×0.99，但方向偏 +3° ~ +9°；例如第 5 段 {np.linalg.norm(gps[LEGS[-1][1]] - gps[LEGS[-1][0]]):.0f} m 偏 {dir_('B_cam1')[-1]:+.1f}°，
就會造成約 {np.linalg.norm(gps[LEGS[-1][1]] - gps[LEGS[-1][0]]) * np.sin(np.radians(dir_('B_cam1')[-1])):.0f} m 的橫向偏移，與圖 2 中誤差在後段上升的幅度相當；改用影像航向（H）後 cam1 RMSE {h1['rmse_m']} m、cam0 {h0['rmse_m']} m。</li>
<li><b>爬升段傾角校正（B2）不需要 GPS，能移除 cam0 的爬升漂移</b>（{b0['climb_drift_m']} → 0 m）；cam1 只需要約 1°，效果可以忽略。</li>
<li><b>cam0 魚眼仍缺少正式校正：</b>需要 {t0[0]:+.0f}° / {t0[1]:+.0f}° 的傾角修正；改用影像航向後 RMSE {h0['rmse_m']} m，但航段長度與方向仍比 cam1 分散，原因很可能是鏡頭模型本身。</li>
</ul>

<h2>7. 建議</h2>
<ul>
<li>即時系統（<code>live_vo_gps.py</code>）改用 <b>cam1 固定安裝</b>（校正 K/D、Pixhawk roll/pitch）<b>＋影像航向</b>（起飛時用羅盤定初始航向，之後由影像旋轉累加；
關鍵幀 VO 的結果見另一份報告），起飛爬升段順便做 B2 傾角檢查，傾角超過約 3° 時發出警告。</li>
<li>用 ChArUco 板（<code>camera_calib.py</code>，fisheye 模式）校正 cam0，再重跑本分析，看 cam0 能否達到 cam1 的水準（cam0 視野大，在低紋理地面較有利）。</li>
<li>航向：以影像航向為主，羅盤只用來偵測大跳動；同時重新做羅盤校正（遠離金屬與電源線），12/05 B 與本趟羅盤都偏了約 5–10°。</li>
<li>下次飛行若可以，加一段原地 yaw 轉 90° 的動作，可直接比較羅盤與兩顆鏡頭的影像旋轉。</li>
</ul>
<div class=cap style="margin-top:10px">檔案：flight_analysis_20261209B/ – VO_result_20261209B.csv（逐張結果）、VO_summary_20261209B.csv、
VO_anim_20261209B_zh.mp4（中文回放影片）、fig1–4_zh.png、masks.jpg（cam0 新遮罩）、scripts/（lens.py、make_mask.py、vo_pairs.py、vo_methods.py、plots_zh.py、animate_zh.py、make_report_zh.py）。</div>
</body></html>"""

html = re.sub(r"(?<=[^\x00-\x7f])\n(?=\S)", "", html)
hp = os.path.join(OUT, "report_20261209B_zh.html"); pdf = os.path.join(OUT, "VO_飛行分析報告_20261209B.pdf")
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
