"""20261213B 飛行 VO 分析報告（繁體中文）：traj.pkl + onboard.pkl + truncation.pkl + fig*_zh.png
-> report_20261213B_zh.html -> PDF（Edge 列印）。兩顆鏡頭都固定在機身（不用雲台數值），cam0 首次使用魚眼校正。"""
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
    cells = "".join(f"<td>{PREV[f][key][fld]}</td>" for f in ("B", "A"))
    cmp_rows += f"<tr><td>{lbl}</td>{cells}<td><b>{S[key][fld]}</b></td></tr>\n"
cmp_rows += (f"<tr><td>Jetson cam1 即時 VO 原始 RMSE (m)</td><td>—</td><td>{J9A['rmse_raw_m']}（羅盤航向、安裝 0°）</td>"
             f"<td><b>{js['Jimg_cam1']['rmse_raw_m']}</b>（影像航向、安裝 −7°）</td></tr>\n")

b0, b20, h0, a0, b1, b21, h1, a1 = (S[k] for k in ("B_cam0", "B2_cam0", "H_cam0", "A_cam0", "B_cam1", "B2_cam1", "H_cam1", "A_cam1"))
t0 = [float(x) for x in b20["tilt_deg"].split("/")]; t1 = [float(x) for x in b21["tilt_deg"].split("/")]
leg1 = f"shot {shv[k0]}–{shv[T['k_al']]}"
ji1, jc1, ji0 = js["Jimg_cam1"], js["Jcmp_cam1"], js["Jimg_cam0"]
path_j = float(np.nansum(np.linalg.norm(np.diff(gps[: list(shv).index(ji1["last_shot"]) + 1], axis=0), axis=1)))


def img(name):
    return "data:image/png;base64," + base64.b64encode(open(os.path.join(OUT, name), "rb").read()).decode()


html = f"""<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><title>VO 飛行分析報告 2026-12-13 B</title>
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
<h1>視覺里程計（VO）飛行分析報告 – 2026-12-13 第 B 趟</h1>
<div class=sub>雙鏡頭固定安裝（cam0 166° 魚眼，<b>首次使用魚眼校正</b>；cam1 77°，ChArUco 校正）・逐張配對 VO・與 Pixhawk GPS 比對・
Jetson 機上即時 VO（<b>heading=image</b>，兩顆鏡頭）＋ Mission Planner 顯示</div>

<div class=warn><b>紀錄為什麼沒有到落地？</b>拍照程式在 <b>shot {TR['last_shot']}（{TR['last_time']}，{TR['last_alt']:.0f} m 空中）被卡住</b>，不是當機、沒電，也不是 300 張拍完。
原因是 log 的寫法：程式的輸出經過 <code>tee</code>，同時寫到 log 檔和 SSH 終端機。<b>{TR['last_log_time']}（shot {TR['last_log_shot']}，起飛前 3 秒）SSH 終端機停止讀取</b>，
tee 卡在寫終端機，連 log 檔也不再寫入；python 的 <code>print()</code> 先把輸出存進 64 KiB 的管線緩衝區，繼續拍了 {TR['last_shot'] - TR['last_log_shot']} 張，
直到緩衝區滿了（推算的未寫入輸出量 {TR['missing_bytes'] / 1024:.1f} KiB ≈ 64 KiB），<code>print()</code> 就停住，整個拍照迴圈和 VO 執行緒也跟著停住。詳見第 1 節。</div>

<div class=box><b>結論摘要（分析到 shot {shv[-1]}，GPS 航程 {h1['gps_path_m']} m）：</b><br>
<b>① Jetson 即時 VO（cam1，影像航向）是到目前為止最好的機上結果：</b>完全不用 GPS 對齊，RMSE <b>{ji1['rmse_raw_m']} m</b>、最大 {ji1['max_raw_m']} m、最後一筆（shot {ji1['last_shot']}）誤差 <b>{ji1['end_raw_m']} m</b>（{path_j:.0f} m 航程）。
同樣的位移若用羅盤航向是 {jc1['rmse_raw_m']} m（終點 {jc1['end_raw_m']} m）；12/09 A 趟的機上 VO（羅盤、安裝 0°）是 {J9A['rmse_raw_m']} m。<br>
<b>② cam0 魚眼校正生效：</b>離線 B2 {b20['rmse_m']} m、H {h0['rmse_m']} m（12/09 A 趟 {PREV['A']['B2_cam0']['rmse_m']} / {PREV['A']['H_cam0']['rmse_m']} m、B 趟 {PREV['B']['B2_cam0']['rmse_m']} / {PREV['B']['H_cam0']['rmse_m']} m）。
但機上 cam0 仍 {ji0['rmse_raw_m']} m，因為 <b>mount_yaw0 設 0°，實際約 {b0['mount_yaw_deg']}°</b>，且仍有約 {t0[0]:+.0f}° 的爬升傾角。<br>
<b>③ 離線最佳：</b>cam1 H（影像航向）RMSE {h1['rmse_m']} m、終點 {h1['end_m']} m；cam1 安裝 yaw 擬合 {b1['mount_yaw_deg']}°，與設定的 −7° 一致。<br>
<b>④ 羅盤再次偏移：</b>第 1 段轉彎（shot 134）後羅盤比影像航向少約 {abs(np.mean(cdiff['A_cam1'][1:])):.0f}°，之後維持定值（12/09 兩趟也一樣）。</div>

<h2>1. 紀錄為何停在 {TR['last_alt']:.0f} m 空中（不是落地）</h2>
<table class=facts>
<tr><td>預定</td><td>--shots {TR['shots_planned']} --interval 1 → 300 張（約 5 分鐘）</td></tr>
<tr><td>實際</td><td>photo_log.csv 和照片到 shot {TR['last_shot']}（{TR['last_time']}，{TR['last_alt']:.1f} m，往東飛、離起飛點約 64 m）就沒了</td></tr>
<tr><td>log 檔</td><td>{TR['log_file']}（{TR['log_bytes'] / 1024:.1f} KiB）最後一行是 shot {TR['last_log_shot']}（{TR['last_log_time']}），
沒有「Stopped early by user」「Finishing the VO queue」「Done:」</td></tr>
<tr><td>VO 執行緒</td><td>vo_log.csv 最後一筆 cam0 shot {TR['vo_last']['0']}、cam1 shot {TR['vo_last']['1']}；
{len(TR['unnamed'])} 張照片沒有被加上 _VO 檔名（cam1 193、cam0 194、cam1 194）→ 程式結束時的 <code>finally:</code>（釋放相機、處理完 VO 佇列）沒有執行</td></tr>
</table>
<b>排除的可能：</b>
<ul>
<li><b>不是拍完 300 張、不是使用者按 stop：</b>正常結束或 <code>stop</code>（SIGINT）都會跑 <code>finally:</code>，把最後幾張照片改名並印出「Done:」。</li>
<li><b>不是相機故障：</b>相機連續 3 次取像失敗會印 ERROR 後正常結束，同樣會跑 <code>finally:</code>。最後一張照片完整（約 2 MB PNG），photo_log.csv 每張都有 flush。</li>
<li><b>不是 SSH 斷線把程式殺掉：</b>run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh 用 <code>nohup</code> 啟動，tee 也忽略 SIGHUP。
<b>而且如果 Jetson 斷電，</b>log 不會正好停在起飛前、而照片卻還多拍了 2 分鐘。</li>
</ul>
<b>實際原因（輸出被終端機卡住）：</b>
<ol>
<li>腳本用 <code>python3 -u ... &gt; &gt;(tee -a --output-error=warn "$LOG_FILE")</code>。tee 每讀到一段輸出，<b>先寫終端機、再寫 log 檔</b>。</li>
<li>{TR['last_log_time']}（shot {TR['last_log_shot']}，還在地面，shot {TR['takeoff_shot']} 開始離地）SSH 終端機<b>停止讀取但沒有斷線</b>
（例如筆電 Wi-Fi 訊號斷了但 TCP 還沒逾時、筆電休眠，或 Windows 終端機被滑鼠選取文字而暫停輸出）。
tee 寫終端機時被卡住；<code>--output-error=warn</code> 只處理「寫入錯誤」，處理不了「寫入卡住」，所以 log 檔從此不再更新。</li>
<li>python 的輸出繼續進到 python→tee 的管線（Linux 預設 64 KiB）。依 photo_log.csv / vo_log.csv 逐行重建 shot {TR['last_log_shot'] + 1}–{TR['last_shot']} 應印出的內容，
合計約 <b>{TR['missing_bytes'] / 1024:.1f} KiB</b>，正好等於管線容量（圖 6）。</li>
<li>管線滿了之後，主迴圈的 <code>print()</code> 和 VO 執行緒的 <code>print()</code> 都被卡住 → 不再拍照、不再算 VO、Mission Planner 上的 VO 位置也停在最後一點。</li>
<li>之後程式應該被 kill -9 或 Jetson 被關機，所以卡在管線裡的 64 KiB 從沒寫進 log 檔。</li>
</ol>
<div class=note><b>影響：</b>這次只是少了後段紀錄，但若之後 VO 要送 GPS_INPUT 給 Pixhawk，<b>地面終端機一卡住，飛控就會收不到 VO</b>。修正建議見第 8 節（輸出只寫檔案、不經過終端機）。</div>
<img src="{img('fig6_truncation_zh.png')}"><div class=cap>圖 6　灰色 = 高度；紅線 = shot {TR['last_log_shot']} 之後累積、但沒寫進 log 的輸出量。到 64 KiB 時程式停住。</div>

<div class=pb></div><h2>2. 飛行與資料</h2>
<table class=facts>
<tr><td>照片</td><td>資料夾內 shot {shv[0]}–{shv[-1]}（{len(M)} 張，兩顆鏡頭都有；shot 1–72 在地面，未放入資料夾），每秒 1 張，1280×720；曝光兩顆都 1 ms</td></tr>
<tr><td>飛行剖面</td><td>垂直爬升到 50 m（shot {shv[kcl]}–{shv[k0]}，GPS 水平移動 {T['climb_gps']:.2f} m）→ 第 1 段往西南 {np.linalg.norm(gps[LEGS[0][1]] - gps[LEGS[0][0]]):.0f} m →
第 2 段往西北 {np.linalg.norm(gps[LEGS[1][1]] - gps[LEGS[1][0]]):.0f} m → 第 3 段往東，飛了 {np.linalg.norm(gps[LEGS[2][1]] - gps[LEGS[2][0]]):.0f} m 時紀錄中斷（約 2 m/s）</td></tr>
<tr><td>航向</td><td>全程約 243°（不轉機頭，側飛／倒飛完成航線）</td></tr>
<tr><td>姿態（巡航段）</td><td>機身 roll RMS {roll_b:.1f}°、pitch RMS {pitch_b:.1f}°</td></tr>
<tr><td>鏡頭</td><td>cam0：OpenCV 魚眼校正（calib_cam0_used.json，f {F0:.0f} px，主點 (667, 416)，0.30 px）；cam1：ChArUco 校正（f {F1:.0f} px）</td></tr>
<tr><td>機上設定</td><td>heading=image、anchor 20 步（≥1 m/s、≥10 m）、mount_yaw0 0°、mount_yaw1 −7°、tilt=body、Mission Planner 顯示 cam1</td></tr>
</table>

<h2>3. 分析方法（與 12/09 A/B 趟相同）</h2>
<ul>
<li><b>特徵配對：</b>CLAHE ＋ RootSIFT、雙向比率測試、RANSAC 相似轉換、導引式再配對；兩顆都先依校正去畸變，cam0 遮蔽起落架（沿用 12/09 遮罩，位置吻合）。
兩顆鏡頭都是 {len(M) - 1} 組中 {len(M) - 1 - len(failed['cam0'])} 組成功，失敗都在地面／剛離地（cam0 shot {', '.join(failed['cam0'])}；cam1 shot {', '.join(failed['cam1'])}）。</li>
<li><b>A</b> 純影像；<b>B</b> ＋機身 roll/pitch/yaw（羅盤），安裝 yaw 在第 1 段擬合；<b>B2</b> ＝ B ＋爬升段傾角校正（不用 GPS）；<b>H</b> ＝ B2，但航向用影像累加旋轉。</li>
<li><b>對齊：</b>離線結果都只用一個固定旋轉角，以第 1 段（{leg1}）擬合。<b>Jetson 即時 VO 則完全不對齊</b>（原始輸出，只在 shot {shv[0]} 歸零）。</li>
</ul>

<h2>4. 結果（離線）</h2>
<table>
<tr><th>鏡頭</th><th>方法</th><th>安裝 yaw (°)</th><th>每步誤差 (m)</th><th>尺度 VO/GPS</th><th>巡航開始誤差 (m)</th><th>RMSE (m)</th><th>最大 (m)</th><th>終點誤差 (m)</th><th>最佳對齊 RMSE</th></tr>
{rows}</table>
<div class=cap>每步誤差 = 巡航段每步位移與 GPS 位移差的 RMS。巡航開始誤差 = 爬升結束（shot {shv[k0]}）時的位置誤差。最佳對齊 = 整趟擬合旋轉（樂觀上限）。</div>
<ul>
<li><b>cam1：</b>H {h1['rmse_m']} m 最好；B2 的爬升校正（傾角 {t1[0]:+.1f}° / {t1[1]:+.1f}°）把 B 由 {b1['rmse_m']} 降到 {b21['rmse_m']} m。尺度 ×{b1['scale_vo_over_gps']}，不需要用 GPS 調焦距。</li>
<li><b>cam0（已校正）：</b>B2 {b20['rmse_m']} m、H {h0['rmse_m']} m，比 12/09 兩趟（6.5–8 m）好很多，每步誤差 {b20['step_err_rms_m']} m。
但爬升傾角仍有 {t0[0]:+.1f}° / {t0[1]:+.1f}°（12/09 用 f 610 估計值時約 +10°），代表除了主點外，鏡頭在機身上確實有約 6° 的安裝傾斜。</li>
<li>純影像 A：cam1 {a1['rmse_m']} m 不差，但每步雜訊 {a1['step_err_rms_m']} m（B/H 的 4 倍）；cam0 A {a0['rmse_m']} m。</li>
</ul>
<img src="{img('fig1_tracks_zh.png')}"><div class=cap>圖 1　各方法航跡與 GPS。左：cam0；右：cam1。方塊 = 終點。</div>
<img src="{img('fig2_error_zh.png')}"><div class=cap>圖 2　位置誤差隨飛行變化（虛線 = cam0，實線 = cam1；綠底 = 爬升段；灰色 = 高度）。</div>

<div class=pb></div><h2>5. 各航段與航向</h2>
<table>
<tr><th>航段</th><th>GPS 長度</th><th>航跡方向</th><th>相對機頭</th><th>cam0 B2</th><th>cam0 H</th><th>cam1 B（羅盤）</th><th>cam1 H（影像）</th><th>Jetson cam1（原始）</th></tr>
{legrows}</table>
<div class=cap>每格 = VO 長度比例 / 方向誤差。第 1 段用於離線對齊（Jetson 不對齊）。＊第 3 段被中斷，只到 shot {shv[-1]}（Jetson cam1 到 shot {ji1['last_shot']}）。</div>
<ul>
<li><b>羅盤航向的方法在第 2、3 段偏：</b>cam1 B {', '.join(f'{d:+.1f}°' for d in dir_('B_cam1'))}；影像航向的 cam1 H {', '.join(f'{d:+.1f}°' for d in dir_('H_cam1'))}。</li>
<li>影像航向與羅盤的差（相對第 1 段）：cam1 {', '.join(f'{c:+.1f}°' for c in cdiff['A_cam1'][1:])}，cam0 {', '.join(f'{c:+.1f}°' for c in cdiff['A_cam0'][1:])}；
兩顆鏡頭一致，表示是<b>羅盤</b>在 shot 134 轉彎後跳了約 5°，不是影像。</li>
<li>cam0 的影像航向這次與 cam1 幾乎重合（圖 4），魚眼校正後影像旋轉也變準了（12/09 A 趟 cam0 影像航向會逐段漂移）。</li>
</ul>
<img src="{img('fig4_heading_zh.png')}"><div class=cap>圖 4　羅盤航向與影像累加航向（方法 A；以第 1 段平均值對齊羅盤）。</div>
<img src="{img('fig3_step_attitude_zh.png')}"><div class=cap>圖 3　每步誤差與 Pixhawk 機身姿態。</div>

<div class=pb></div><h2>6. Jetson 機上即時 VO（heading=image）</h2>
<table>
<tr><th>輸出</th><th>成功／總數</th><th>每步誤差 (m)</th><th>原始 RMSE (m)</th><th>原始最大 (m)</th><th>原始終點 (m)</th><th>第 1 段對齊旋轉</th><th>對齊後 RMSE (m)</th></tr>
{jrows}</table>
<div class=cap>原始 = Jetson 算出的 N/E，只在 shot {shv[0]} 歸零，不用 GPS 對齊。cam1 最後一筆是 shot {ji1['last_shot']}、cam0 是 shot {ji0['last_shot']}（程式之後被卡住）。
「同位移改羅盤航向」= vo_log.csv 的 vo_cmp_cum_*，同一組位移用 Pixhawk 羅盤轉成北／東。處理時間中位數 cam0 {ji0['ms_median']:.0f} ms、cam1 {ji1['ms_median']:.0f} ms。</div>
<ul>
<li><b>cam1 影像航向在機上直接達到 {ji1['rmse_raw_m']} m，</b>比離線用 GPS 對齊的 H（{h1['rmse_m']} m）還小，因為第 1 段對齊只需轉 {ji1['align_rot_deg']:+.1f}°：
航向錨定（shot {ji1['anchor_shot']}，用前 20 步羅盤平均）＋ 安裝 −7° 已經對準。</li>
<li>同一組位移改用羅盤：第 2 段後誤差升到 {jc1['max_raw_m']} m（羅盤偏 5°），證明 heading=image 這個改動有效。</li>
<li><b>cam0 機上結果差（{ji0['rmse_raw_m']} m）的原因是設定，不是影像：</b>第 1 段對齊需轉 {ji0['align_rot_deg']:+.1f}°，
與離線擬合的 cam0 安裝 yaw（{b0['mount_yaw_deg']}°）吻合；mount_yaw0 改設約 −9° 後，預期接近離線 B/H 的水準。</li>
<li>空中只有 cam1 shot 78（6.5 m，爬升中）失敗一次；處理時間最大 {max(ji1['ms_max'], ji0['ms_max']):.0f} ms 出現在起飛階段，仍在 1 秒內。</li>
</ul>
<img src="{img('fig5_onboard_zh.png')}"><div class=cap>圖 5　Jetson 即時 VO 原始輸出（未對齊）與離線 H 比較；右下為 Jetson 使用的影像航向與羅盤。</div>

<div class=pb></div><h2>7. 與前幾趟比較</h2>
<table>
<tr><th>項目</th><th>12/09 B 趟</th><th>12/09 A 趟</th><th>12/13 B 趟（本趟）</th></tr>
{cmp_rows}</table>
<div class=cap>12/09 兩趟 cam0 用估計焦距 f 610 px（未校正）；本趟 cam0 用魚眼校正。本趟航程較短（紀錄中斷），RMSE 不完全可比。</div>

<h2>8. 建議</h2>
<ul>
<li><b>（最優先）不要讓終端機能卡住飛行程式：</b>啟動腳本改成 python 輸出<b>只寫 log 檔</b>（<code>nohup python3 -u ... &gt; "$LOG_FILE" 2&gt;&amp;1 &amp;</code>），
要看即時輸出再另外 <code>tail -f "$LOG_FILE"</code>；tail 卡住不會影響寫檔的程式。或在 tmux 裡執行。之後 VO 要送 GPS_INPUT 給飛控時，這一點是安全問題。</li>
<li>Jetson：<b>mount_yaw0 設約 {float(b0['mount_yaw_deg']):.0f}°</b>，並考慮加入 cam0 的固定傾角（約 {t0[0]:+.0f}° / {t0[1]:+.0f}°）；mount_yaw1 −7° 保持。</li>
<li>heading=image 證實有效，維持；羅盤只用來起飛時錨定和偵測大跳動。</li>
<li>重飛一次完整航線（含回到起飛點與降落），確認長航程下影像航向的漂移，並取得完整 log。</li>
</ul>
<div class=cap style="margin-top:10px">檔案：flight_analysis_20261213B/ – VO_result_20261213B.csv、VO_summary_20261213B.csv、VO_anim_20261213B_zh.mp4、fig1–6_zh.png、masks.jpg、
scripts/（lens.py、make_mask.py、vo_pairs.py、vo_methods.py、onboard.py、truncation_zh.py、plots_zh.py、onboard_plot_zh.py、animate_zh.py、make_report_zh.py）。</div>
</body></html>"""

html = re.sub(r"(?<=[^\x00-\x7f])\n(?=\S)", "", html)
hp = os.path.join(OUT, "report_20261213B_zh.html"); pdf = os.path.join(OUT, "VO_飛行分析報告_20261213B.pdf")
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
