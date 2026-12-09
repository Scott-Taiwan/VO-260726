"""20261209B cam1 關鍵幀 VO 分析報告（繁體中文）：只使用剛經過的關鍵幀（max_ref_age 30，無迴路閉合）。
traj.pkl + kf_cam1_*.pkl + fig5/fig6 -> report_KF_cam1_20261209B_zh.html -> PDF（Edge 列印）。"""
import os, re, pickle, subprocess, base64
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE); ROOT = os.path.dirname(OUT)
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
S = {s["variant"]: s for s in T["summ"]}; M = T["meta"]; res = T["res"]; gps = T["gps"]
shv = np.array([m["shot"] for m in M]); k0, kcl, LEGS = T["k_c0"], T["k_cl"], T["LEGS"]
K = {t: pickle.load(open(os.path.join(HERE, f"kf_{t}.pkl"), "rb")) for t in ("cam1_att_s1", "cam1_att_s2", "cam1_nadir_s8")}
KM = K["cam1_att_s1"]; km = KM["summ"]
PREV = {f: {t: pickle.load(open(os.path.join(ROOT, f"flight_analysis_20261205{f}", "scripts", f"kf_{t}.pkl"), "rb"))["summ"]
            for t in ("cam1_f1137", "cam1_f1137_noloop")} for f in "AB"}


def legs(v):
    out = []
    for i, j in LEGS:
        gg, d = gps[j] - gps[i], v[j] - v[i]
        out.append((float(np.linalg.norm(d) / np.linalg.norm(gg)), float(np.degrees(np.arctan2(gg[0] * d[1] - gg[1] * d[0], gg @ d)))))
    return out


climb = lambda v: float(np.linalg.norm(v[k0] - v[kcl]))
RUNS = [("關鍵幀，Pixhawk 姿態先驗 σ 1°（主要設定）", KM["vo"], KM["err"], km, True),
        ("關鍵幀，Pixhawk 姿態先驗 σ 2°", K["cam1_att_s2"]["vo"], K["cam1_att_s2"]["err"], K["cam1_att_s2"]["summ"], False),
        ("關鍵幀，朝天底先驗 σ 8°（12/05 雲台設定）", K["cam1_nadir_s8"]["vo"], K["cam1_nadir_s8"]["err"], K["cam1_nadir_s8"]["summ"], False),
        ("逐張 B ＋機身姿態（羅盤航向）", res["B_cam1"]["vo"], res["B_cam1"]["err"], S["B_cam1"], False),
        ("逐張 H ＋機身姿態（影像航向）", res["H_cam1"]["vo"], res["H_cam1"]["err"], S["H_cam1"], False),
        ("逐張 A 純影像", res["A_cam1"]["vo"], res["A_cam1"]["err"], S["A_cam1"], False)]
rows = ""
for lbl, v, e, s, best in RUNS:
    rows += (f"<tr{' class=best' if best else ''}><td>{lbl}</td><td>{s['step_err_rms_m']}</td><td>×{s['scale_vo_over_gps']}</td>"
             f"<td>{climb(v):.1f}</td><td>{e[k0]:.1f}</td><td>{s['rmse_m']}</td><td>{s['cruise_rmse_m']}</td><td>{s['max_m']}</td>"
             f"<td>{s['end_m']}（{float(s['end_pct']):.1f}%）</td></tr>\n")
LC = [("關鍵幀 σ 1°", KM["vo"]), ("逐張 B（羅盤）", res["B_cam1"]["vo"]), ("逐張 H（影像航向）", res["H_cam1"]["vo"])]
LR = [legs(v) for _, v in LC]
legrows = ""
for n, (i, j) in enumerate(LEGS):
    legrows += (f"<tr><td>第 {n + 1} 段（shot {shv[i]}–{shv[j]}）</td><td>{np.linalg.norm(gps[j] - gps[i]):.0f} m</td>"
                + "".join(f"<td>×{L[n][0]:.2f} / {L[n][1]:+.1f}°</td>" for L in LR) + "</tr>\n")
dK = [d for _, d in LR[0]][1:]; dB = [d for _, d in LR[1]][1:]
fr = KM["frames"]; okm = np.array([r["ok"] for r in fr]); age = np.array([r["oldest_ref_age"] or 0 for r in fr])
nref = np.array([len(r["refs"]) for r in fr]); fly = okm & (T["alt"] > 1.0)
comp = np.array([m["yaw"] for m in M]); cd = [float(np.mean((comp - KM["head"])[i:j + 1])) for i, j in LEGS]; cd = [c - cd[0] for c in cd]
corr = float(np.corrcoef(np.diff(comp[shv >= 80]), np.diff(KM["head"][shv >= 80]))[0, 1])
n_kf = len({rf for r in fr for rf in r["refs"]})
nd = K["cam1_nadir_s8"]


def img(name):
    return "data:image/png;base64," + base64.b64encode(open(os.path.join(OUT, name), "rb").read()).decode()


html = f"""<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><title>關鍵幀 VO 分析 cam1 2026-12-09 B</title>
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
<h1>關鍵幀 VO 分析報告 – cam1（77°）– 2026-12-09 第 B 趟</h1>
<div class=sub>cam1 固定安裝、ChArUco 校正・只使用剛經過的關鍵幀（無迴路閉合）・與 Pixhawk GPS 比對</div>

<div class=box><b>結論摘要：</b>cam1 關鍵幀 VO（Pixhawk 姿態先驗 σ 1°）全程 RMSE <b>{km['rmse_m']} m</b>、最大 {km['max_m']} m、
終點 <b>{km['end_m']} m</b>（總航程 {S['B_cam1']['gps_path_m']} m 的 {float(km['end_pct']):.2f}%），每步誤差 {km['step_err_rms_m']} m，尺度 ×{km['scale_vo_over_gps']}。
RMSE 低於本趟所有逐張方法（逐張 B {S['B_cam1']['rmse_m']} m／終點 {S['B_cam1']['end_m']} m；逐張 H {S['H_cam1']['rmse_m']} m／{S['H_cam1']['end_m']} m）。<br>
航向完全由影像解出（起飛後不用羅盤），五段航段方向誤差都在 {min(d for _, d in LR[0]):+.1f}° ~ {max(d for _, d in LR[0]):+.1f}° 之間；
用羅盤的逐張 B 則偏到 {max(dB):+.1f}°。<br>
所有照片只參考最近 30 張內的關鍵幀（實際最舊 {int(age[fly].max())} 張），飛回起飛點上空時<b>沒有</b>用起飛時的關鍵幀做迴路閉合。<br>
12/05 用的「朝天底先驗 σ 8°」在固定安裝的鏡頭上會失敗（爬升時漂 {climb(nd['vo']):.0f} m，RMSE {nd['summ']['rmse_m']} m）。固定安裝的鏡頭必須用 Pixhawk 姿態先驗。</div>

<h2>1. 設定</h2>
<table class=facts>
<tr><td>資料</td><td>cam1，{len(M)} 張（shot {shv[0]}–{shv[-1]}），每秒 1 張，50 m 高，航程 {S['B_cam1']['gps_path_m']} m（同第一份報告）</td></tr>
<tr><td>關鍵幀規則</td><td>每 10 張成功定位的照片存 1 張關鍵幀；每張照片最多參考 3 張（關鍵幀＋上一張）；<b>只接受 30 張以內的關鍵幀</b>（max_ref_age = 30）。
飛回已飛過的地面時，舊關鍵幀不使用，所以沒有迴路閉合，誤差只會累積、不會被拉回。</td></tr>
<tr><td>鏡頭</td><td>每張先用 ChArUco 校正（K、D）去畸變，再以針孔模型 f {km['f_px']} px、校正主點計算；去畸變後的黑邊遮蔽。</td></tr>
<tr><td>姿態先驗</td><td>鏡頭的「重力方向」由 Pixhawk roll/pitch 換算（安裝角用第一份報告方法 B2 的值），σ 1°。只用 roll/pitch，不用羅盤 yaw。</td></tr>
<tr><td>輸入</td><td>照片＋Pixhawk 相對高度＋roll/pitch；<b>不用 GPS、不用羅盤</b>（起始航向只用於畫圖，並以第 1 段直線航段對齊，與第一份報告相同）。逐張依序處理（因果，可即時執行）。</td></tr>
<tr><td>處理速度</td><td>筆電上每張中位數 {km['ms_median']:.0f} ms（Jetson 上會較慢，需另行量測）</td></tr>
</table>

<h2>2. 結果</h2>
<table>
<tr><th>方法（cam1）</th><th>每步誤差 (m)</th><th>尺度</th><th>爬升漂移 (m)</th><th>巡航開始誤差 (m)</th><th>RMSE (m)</th><th>巡航段 RMSE</th><th>最大 (m)</th><th>終點 (m)</th></tr>
{rows}</table>
<div class=cap>爬升漂移 = 垂直爬升（shot {shv[kcl]}–{shv[k0]}，GPS 實際水平移動 {T['climb_gps']:.2f} m）期間 VO 的水平位移。地面上（起飛前、降落後）共 {int((~okm).sum())} 張不定位，屬正常。</div>
<ul>
<li><b>姿態先驗 σ 1° 與 σ 2° 結果幾乎相同</b>（{km['rmse_m']} 對 {K['cam1_att_s2']['summ']['rmse_m']} m），對 σ 不敏感；主要設定 σ 1° 是在跑之前就決定的（沿用 12/05 cam0 的設定）。</li>
<li><b>朝天底先驗 σ 8°（12/05 cam1 在雲台上的設定）失敗：</b>固定安裝的鏡頭跟著機身傾斜約 2–3°，「鏡頭朝正下方」的假設不成立；
77° 窄視角下傾斜與平移又幾乎無法區分，爬升時就漂了 {climb(nd['vo']):.0f} m，之後尺度也錯（×{nd['summ']['scale_vo_over_gps']}）。</li>
<li>每步誤差 {km['step_err_rms_m']} m，比逐張 B（{S['B_cam1']['step_err_rms_m']} m）略低；長距離的改善主要來自航向（第 3 節）。</li>
</ul>
<img src="{img('fig5_kf_tracks_zh.png')}"><div class=cap>圖 5　cam1 關鍵幀 VO 航跡與誤差，和逐張方法比較。方塊 = 終點。</div>

<div class=pb></div><h2>3. 各航段與航向</h2>
<table>
<tr><th>航段</th><th>GPS 長度</th><th>{'</th><th>'.join(l for l, _ in LC)}</th></tr>
{legrows}</table>
<div class=cap>每格 = VO 長度比例 / 方向誤差。第 1 段用於對齊。</div>
<ul>
<li><b>關鍵幀 VO 的航向不會偏：</b>第 2–5 段 {', '.join(f'{d:+.1f}°' for d in dK)}；同一段用羅盤的逐張 B 為 {', '.join(f'{d:+.1f}°' for d in dB)}。</li>
<li>關鍵幀航向與羅盤的每秒變化相關係數 {corr:.2f}（兩者看到同樣的機身晃動），但第 1 段之後羅盤與關鍵幀航向差了
{', '.join(f'{c:+.0f}°' for c in cd[1:])}（相對第 1 段）。這與逐張方法得到的結論一致：<b>偏掉的是羅盤</b>。</li>
<li>航段長度 ×{min(r for r, _ in LR[0]):.2f}–×{max(r for r, _ in LR[0]):.2f}，與逐張 B 相同；剩下的位置誤差主要來自第 1 段對齊的精度與約 2–3% 的尺度偏短。</li>
</ul>

<h2>4. 關鍵幀使用情形</h2>
<ul>
<li>整趟共用到 {n_kf} 張不同的參考影像（大多數是「上一張照片」，其餘是關鍵幀）；每張照片平均參考 {nref[fly].mean():.1f} 張，最舊的參考平均在 {age[fly].mean():.0f} 張前、最多 {int(age[fly].max())} 張前（上限 30）。</li>
<li>在每段直線上，參考關鍵幀的「年齡」呈鋸齒狀：新關鍵幀建立後重新從 0 開始累加（圖 6 中）。沒有任何一張參考超過 30 張前（約 30 秒，約 60 m 航程）的關鍵幀；轉角處最多參考到上一段末端，不會回頭參考起飛時的關鍵幀。</li>
<li>動畫中右上的兩張影像：左邊是目前照片，右邊是它配對到的最舊關鍵幀。</li>
</ul>
<img src="{img('fig6_kf_detail_zh.png')}"><div class=cap>圖 6　上：每步誤差；中：每張照片參考的最舊關鍵幀距今張數（虛線 = 30 張上限）；下：關鍵幀 VO 航向、逐張影像航向與羅盤。</div>

<div class=pb></div><h2>5. 與 12/05 cam1 關鍵幀比較</h2>
<table>
<tr><th>項目</th><th>12/05 A 趟（雲台，f 1137 px）</th><th>12/05 B 趟（雲台，f 1137 px）</th><th>12/09 B 趟（固定＋校正）</th></tr>
<tr><td>無迴路閉合 RMSE (m)</td><td>{PREV['A']['cam1_f1137_noloop']['rmse_m']}</td><td>{PREV['B']['cam1_f1137_noloop']['rmse_m']}</td><td><b>{km['rmse_m']}</b></td></tr>
<tr><td>無迴路閉合 每步誤差 (m)</td><td>{PREV['A']['cam1_f1137_noloop']['step_err_rms_m']}</td><td>{PREV['B']['cam1_f1137_noloop']['step_err_rms_m']}</td><td><b>{km['step_err_rms_m']}</b></td></tr>
<tr><td>無迴路閉合 終點 (m)</td><td>{PREV['A']['cam1_f1137_noloop']['end_m']}</td><td>{PREV['B']['cam1_f1137_noloop']['end_m']}</td><td><b>{km['end_m']}</b></td></tr>
<tr><td>（參考）有迴路閉合 RMSE (m)</td><td>{PREV['A']['cam1_f1137']['rmse_m']}</td><td>{PREV['B']['cam1_f1137']['rmse_m']}</td><td>未使用</td></tr>
</table>
<ul>
<li>每步誤差由 1.0–1.5 m 降到 {km['step_err_rms_m']} m：固定安裝讓 Pixhawk 姿態等於鏡頭姿態，傾斜先驗終於「對」了；12/05 雲台的實際指向無法量測，只能用寬鬆的天底先驗。</li>
<li>12/05 B 趟的 cam1 關鍵幀在爬升時漂移，本趟爬升漂移只有 {climb(KM['vo']):.1f} m。</li>
<li>12/05 A 趟 RMSE（{PREV['A']['cam1_f1137_noloop']['rmse_m']} m）較低，但當時焦距是用該趟 GPS 擬合的（1137 px）；本趟完全沒有用 GPS 調任何參數，只用 ChArUco 校正值。</li>
</ul>

<h2>6. 建議</h2>
<ul>
<li>即時系統以 <b>cam1 固定安裝＋關鍵幀 VO（Pixhawk 姿態先驗 σ 1°，只用最近 30 張關鍵幀）</b>為主，航向用 VO 自己解出的值，羅盤只做大跳動檢查。</li>
<li>在 Jetson 上量測每張的處理時間（筆電中位數 {km['ms_median']:.0f} ms），確認可在 1 秒拍照間隔內完成。</li>
<li>尺度偏短約 {100 * (1 - km['scale_vo_over_gps']):.0f}%：可檢查 Pixhawk 相對高度（起飛點氣壓高度 vs 實際離地高度）與鏡頭安裝高度，這是剩下的主要系統誤差之一。</li>
<li>之後若要加回迴路閉合，可在本設定上比較「有／無」的差異（12/05 cam1 迴路閉合有幫助，cam0 則略差）。</li>
</ul>
<div class=cap style="margin-top:10px">檔案：flight_analysis_20261209B/ – VO_anim_KF_cam1_20261209B_zh.mp4（關鍵幀回放影片）、fig5_kf_tracks_zh.png、fig6_kf_detail_zh.png、
scripts/（kf_run.py、kf_plot_zh.py、animate_kf_zh.py、make_report_kf_zh.py；kf_cam1_*.log）。逐張方法的完整分析見 VO_飛行分析報告_20261209B.pdf。</div>
</body></html>"""

html = re.sub(r"(?<=[^\x00-\x7f])\n(?=\S)", "", html)
hp = os.path.join(OUT, "report_KF_cam1_20261209B_zh.html"); pdf = os.path.join(OUT, "關鍵幀VO_cam1_分析報告_20261209B.pdf")
open(hp, "w", encoding="utf-8").write(html)
edge = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
tmp = os.path.join(OUT, "_tmp_report_kf_zh.pdf")
subprocess.run([edge, "--headless", "--disable-gpu", "--user-data-dir=" + os.path.join(os.environ.get("TEMP", OUT), "edge_pdf_profile"), "--no-pdf-header-footer", f"--print-to-pdf={tmp}", "file:///" + hp.replace("\\", "/")],
               check=True, timeout=120)
try:
    os.replace(tmp, pdf)
except OSError:
    pdf = pdf[:-4] + "_new.pdf"; os.replace(tmp, pdf)
print("wrote", pdf, os.path.getsize(pdf))
