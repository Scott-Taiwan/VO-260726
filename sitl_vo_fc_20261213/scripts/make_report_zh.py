"""vo_fc.py --vo-to-fc 的 ArduPilot SITL 驗證報告（繁體中文）：讀各次 SITL 的 sitl_log.csv / console.txt
-> report_sitl_vo_fc_zh.html -> PDF（Edge 列印）。先執行 plots_zh.py 產生 fig1..fig4_zh.png。"""
import csv, math, os, re, subprocess

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE); ROOT = os.path.dirname(OUT)
f = lambda x: float(x) if x not in ('', None) else math.nan
PH = ('climb', 'denied', 'home', 'fallback', 'lost')
PHN = {'climb': '爬升（GPS 1 開）', 'denied': 'GPS 1 關閉、純 VO 飛航線', 'home': '回起飛點懸停',
       'fallback': 'GPS 1 開、VO 中斷 6 s', 'lost': 'GPS 1 關、VO 永久中斷'}
RUNS = [('nav1', '第 1 版', '平滑 VO 速度外推位置，並送此速度', '5.3'),
        ('nav2', '第 2 版', '飛控 EKF 位移補延遲，送飛控自己的速度', '5.3'),
        ('vo_5ms', '最終版', 'EKF 位移補延遲，VO 步速度＋EKF 速度變化', '5.3'),
        ('none_5ms', '對照', 'EKF 位移補延遲，不送速度（EK3_SRC1_VELXY 0）', '5.3'),
        ('vo', '<b>最終版</b>', '<b>同上（預設 --fc-vel vo）</b>', '1.5'),
        ('none', '對照', '不送速度（EK3_SRC1_VELXY 0）', '1.5')]


def stats(run):
    rows = [r for r in csv.DictReader(open(os.path.join(OUT, run, 'sitl_log.csv'))) if r['armed'] == '1']
    res = {}
    for ph in PH:
        rr = [r for r in rows if r['phase'] == ph]
        if not rr:
            continue
        ek = [math.hypot(f(r['ekf_n']) - f(r['true_n']), f(r['ekf_e']) - f(r['true_e'])) for r in rr]
        g2 = [x for x in (math.hypot(f(r['gps2_n']) - f(r['true_n']), f(r['gps2_e']) - f(r['true_e'])) for r in rr) if not math.isnan(x)]
        rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v)) if v else math.nan
        gl = sum(1 for r in rr if r['ekf_flags'] and int(f(r['ekf_flags'])) & 32768) / len(rr)
        res[ph] = dict(ek_rms=rms(ek), ek_max=max(ek), g2_rms=rms(g2), g2_max=max(g2) if g2 else math.nan, glitch=gl)
    con = open(os.path.join(OUT, run, 'console.txt'), encoding='utf-8').read()
    wps = [(float(m.group(2)), m.group(1)) for m in re.finditer(r'wp \d/5 \([^)]*\) (NOT reached|reached): true ([\d.]+) m', con)]
    home = re.search(r'TRUE ([\d.]+) m away', con)
    land = re.search(r'mode LAND after ([\d.]+) s', con)
    back = re.search(r'back to GPS 1 \(GPS_PRIMARY 0\): no VO for ([\d.]+) s', con)
    landed = re.search(r'landed \+ disarmed; true ([\d.]+) m', con)
    return dict(ph=res, wps=wps, home=float(home.group(1)) if home else None, land=float(land.group(1)) if land else None,
                back=float(back.group(1)) if back else None, landed=float(landed.group(1)) if landed else None)


S = {r[0]: stats(r[0]) for r in RUNS}
fmt = lambda x, d=2: '—' if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{d}f}"

# record VO error (20261213A cam1, replay with take-off origin reset)
tr = list(csv.DictReader(open(os.path.join(OUT, 'track_20261213A_cam1.csv'))))
i0 = next(i for i, x in enumerate(tr) if float(x['rel_alt_m']) >= 2)
te = [float(x['err_m']) for x in tr[i0:]]
TR = dict(n=len(te), rms=math.sqrt(sum(a * a for a in te) / len(te)), mx=max(te), end=te[-1],
          fail=sum(1 for x in tr[i0:] if x['vo_ok'] == '0'), shot0=tr[i0]['shot'])

sumrows = ""
for run, ver, desc, spd in RUNS:
    d = S[run]['ph'].get('denied', {})
    wmax = max((w for w, _ in S[run]['wps']), default=math.nan)
    ok = all(r == 'reached' for _, r in S[run]['wps']) and len(S[run]['wps']) == 5
    verdict = ('失敗：振盪 → EKF failsafe 降落' if run == 'nav1' else
               'EKF 長時間判 GPS Glitch、自身速度誤差鎖死' if run == 'nav2' else '通過')
    cls = ' class=best' if run == 'vo' else (' class=bad' if run in ('nav1', 'nav2') else '')
    sumrows += (f"<tr{cls}><td>{ver}</td><td>{desc}</td><td>{spd}</td><td>{fmt(d.get('ek_rms'))}</td><td>{fmt(d.get('ek_max'))}</td>"
                f"<td>{fmt(d.get('g2_rms'))}</td><td>{100 * d.get('glitch', 0):.0f}%</td>"
                f"<td>{'5/5，最大 ' + fmt(wmax) + ' m' if ok else str(sum(1 for _, r in S[run]['wps'] if r == 'reached')) + '/5'}</td>"
                f"<td>{fmt(S[run]['home'])}</td><td>{verdict}</td></tr>\n")

phrows = ""
for ph in PH:
    a, b = S['vo']['ph'].get(ph), S['none']['ph'].get(ph)
    phrows += (f"<tr><td>{PHN[ph]}</td><td>{fmt(a['ek_rms'])} / {fmt(a['ek_max'])}</td><td>{fmt(a['g2_rms'])} / {fmt(a['g2_max'])}</td>"
               f"<td>{fmt(b['ek_rms'])} / {fmt(b['ek_max'])}</td><td>{fmt(b['g2_rms'])} / {fmt(b['g2_max'])}</td></tr>\n")
wprows = ""
for i in range(5):
    wprows += "<tr><td>航點 %d</td>" % (i + 1) + "".join(f"<td>{fmt(S[k]['wps'][i][0])}</td>" for k in ('vo', 'none', 'vo_5ms', 'none_5ms')) + "</tr>\n"
wprows += "<tr><td>回起飛點</td>" + "".join(f"<td>{fmt(S[k]['home'])}</td>" for k in ('vo', 'none', 'vo_5ms', 'none_5ms')) + "</tr>\n"

V = S['vo']['ph']['denied']
html = f"""<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><title>VO 送入飛控 SITL 驗證報告</title>
<style>
@page {{ size: A4; margin: 14mm; }}
body {{ font-family: 'Microsoft JhengHei', 'Segoe UI', sans-serif; font-size: 10pt; color: #222; line-height: 1.55; }}
h1 {{ font-size: 18pt; color: #1F3A5F; margin: 0 0 2px 0; }}
h2 {{ page-break-after: avoid; font-size: 12.5pt; color: #1F3A5F; border-bottom: 2px solid #1F3A5F; padding-bottom: 2px; margin: 14px 0 6px 0; }}
h3 {{ page-break-after: avoid; font-size: 11pt; color: #1F3A5F; margin: 10px 0 4px 0; }}
.sub {{ color: #555; margin-bottom: 8px; }}
table {{ page-break-inside: avoid; border-collapse: collapse; width: 100%; font-size: 9pt; margin: 4px 0 6px 0; }}
th {{ background: #1F3A5F; color: white; padding: 4px 5px; text-align: left; font-weight: 600; }}
td {{ border-bottom: 1px solid #ddd; padding: 3px 5px; vertical-align: top; }}
tr.best td {{ background: #E2F0D9; }} tr.bad td {{ background: #FBE9E7; }}
.box {{ background: #F3F6FA; border-left: 4px solid #1F3A5F; padding: 6px 10px; margin: 6px 0; }}
.warn {{ background: #FDECEA; border-left: 4px solid #C0392B; padding: 6px 10px; margin: 6px 0; }}
.note {{ background: #FFF8E1; border-left: 4px solid #E0A800; padding: 5px 10px; margin: 6px 0; font-size: 9.5pt; }}
code {{ font-family: Consolas, monospace; font-size: 8.8pt; background: #f2f2f2; padding: 0 3px; }}
img {{ page-break-inside: avoid; width: 100%; margin: 4px 0 0 0; }}
.cap {{ font-size: 8.5pt; color: #555; margin: 0 0 8px 0; }}
ul, ol {{ margin: 3px 0; padding-left: 18px; }} li {{ margin: 3px 0; }}
.facts td {{ border: none; padding: 1px 8px 1px 0; }} .facts td:first-child {{ color: #555; width: 24%; }}
.pb {{ page-break-before: always; }}
table.sum td:first-child, table.sum th:first-child {{ white-space: nowrap; }}
</style></head><body>
<h1>VO 送入飛控（vo_fc.py --vo-to-fc）ArduPilot SITL 驗證報告</h1>
<div class=sub>2026-12-13・ArduCopter SITL 4.8.0（四軸）・程式版本 commit 77d82ed（vo_fc.py / vo_cap.py / vo_core.py）・
測試程式 sitl_vo_fc.py・VO 誤差來源：20261213A 實飛 cam1 重播</div>

<div class=box><b>結論</b>
<ul>
<li><b>可以用 VO 取代 GPS 導航。</b>在 SITL 中關閉真 GPS、只用 VO 飛 20261213A 的 5 段航線（約 270 m、高度 50 m、1.5 m/s），
飛控 EKF 位置與真實位置的差 <b>RMS {V['ek_rms']:.2f} m、最大 {V['ek_max']:.2f} m</b>，沒有任何 GPS Glitch；5 個航點的真實偏差都在
{max(w for w, _ in S['vo']['wps']):.1f} m 以內，回到起飛點偏 {S['vo']['home']:.2f} m。這和 VO 本身的誤差（13A 重播 RMS {TR['rms']:.2f} m、最大 {TR['mx']:.2f} m）同一個等級，
表示切到 VO 導航之後，<b>導航誤差基本上就是 VO 的誤差</b>，飛控沒有把它放大。</li>
<li><b>失效處理正確：</b>VO 中斷約 {fmt(S['vo']['back'], 1)} s（逾時 2.5 s＋下一次送出）後程式自動把飛控切回 GPS 1；VO 恢復並連續成功 5 步後才切回 VO；
GPS 1 與 VO 都沒有時，飛控 EKF failsafe 在 {fmt(S['vo']['land'], 1)} s 後自動切 LAND 安全降落。</li>
<li><b>SITL 抓到兩個設計錯誤並已修正：</b>第 1 版用落後的 VO 速度外推，造成位置控制振盪、EKF failsafe 降落（離航點 78 m）；
第 2 版送飛控自己的速度，EKF 被自己的速度誤差鎖住，在 VO 正確時仍漂走 7 m。最終版改用「飛控自己的短時位移補延遲＋VO 步速度」後兩個問題都消失。</li>
<li><b>還不能直接實飛 GPS-denied：</b>SITL 的 VO 誤差是重播的，沒有模擬真實 VO 在特殊地面紋理下的連續失敗。建議依第 7 節分階段試飛。</li>
</ul></div>

<h2>1. 測試目的與方法</h2>
<p>目的：在不冒實機風險的情況下確認三件事：(1) 飛控收到 VO 當 GPS 2 之後，能不能穩定導航；(2) VO 斷掉時能不能安全退回真 GPS；
(3) 什麼都沒有時飛控會不會正確 failsafe。</p>
<table class=facts>
<tr><td>模擬器</td><td>Mission Planner 內附 ArduCopter SITL 4.8.0（quad），即時速度（speedup 1），起飛點 = 20261213A 起飛位置</td></tr>
<tr><td>測試程式</td><td><code>sitl_vo_fc.py</code>：啟動 SITL、用 MAVLink 控制飛行，並<b>直接使用 vo_fc.py 的 <code>FcGpsSender</code> 類別</b>送 GPS_INPUT（與 Jetson 上相同的程式碼）</td></tr>
<tr><td>VO 怎麼來</td><td>VO = SITL 真實位置（SIMSTATE）＋ 20261213A 實飛 cam1 的 VO 誤差（逐張照片的 VO−GPS 差，起飛重設原點後，共 {TR['n']} 張，
RMS {TR['rms']:.2f} m、最大 {TR['mx']:.2f} m）。每秒 1 張，結果在拍照後 0.5 s 才交給送出程式（模擬 Jetson 的 VO 計算時間）；
紀錄中失敗的步驟（{TR['fail']} 張）不送，和 Jetson 上一樣</td></tr>
<tr><td>SITL 參數</td><td><code>GPS2_TYPE 14</code>（MAV）、<code>GPS_AUTO_SWITCH 1</code>、<code>GPS_PRIMARY 0</code>、<code>EK3_SRC1_POSXY 3</code>、
<code>EK3_SRC1_VELXY 3</code>、<code>EK3_SRC1_POSZ 1</code>、<code>FS_EKF_ACTION 1</code>（Land）、<code>SIM_GPS2_ENABLE 0</code></td></tr>
<tr><td>模式</td><td><code>--vo-to-fc nav</code>：起飛後連續 5 步 VO 成功，程式設 <code>GPS_AUTO_SWITCH 0</code>、<code>GPS_PRIMARY 1</code></td></tr>
<tr><td>GPS 拒止</td><td>到達 50 m 後設 <code>SIM_GPS1_ENABLE 0</code>，真 GPS 完全沒有訊號</td></tr>
<tr><td>航線</td><td>13A 的 GPS 軌跡簡化成 5 個航點（RDP 3 m），GUIDED 模式以 1.5 m/s（13A 實際速度）沿線移動目標點</td></tr>
</table>
<table><tr><th>階段</th><th>做什麼</th><th>預期</th></tr>
<tr><td>ground</td><td>地面，VO = 真實位置；等 EKF、解鎖、起飛到 50 m</td><td>飛控偵測到 GPS 2（MAV），可以解鎖</td></tr>
<tr><td>climb</td><td>爬升；2 m 時 VO 原點重設；5 步成功後切 VO 導航</td><td>GPS_PRIMARY 變 1</td></tr>
<tr><td>denied</td><td>關閉 GPS 1，只靠 VO 飛 5 個航點</td><td>EKF 跟著 VO，無 GPS Glitch，誤差 ≈ VO 誤差</td></tr>
<tr><td>home</td><td>飛回起飛點懸停 10 s</td><td>真實位置離起飛點 ≈ VO 誤差</td></tr>
<tr><td>fallback</td><td>打開 GPS 1，VO 中斷 6 s，再恢復</td><td>2.5 s 後切回 GPS 1；恢復後 5 步再切 VO</td></tr>
<tr><td>lost</td><td>關閉 GPS 1，VO 永久中斷</td><td>EKF failsafe → LAND</td></tr></table>

<h2>2. 結果總表</h2>
<table class=sum><tr><th>版本</th><th>延遲補償與速度</th><th>速度 m/s</th><th>EKF−真實 RMS (m)</th><th>最大 (m)</th><th>VO−真實 RMS (m)</th>
<th>GPS Glitch 時間</th><th>航點</th><th>回起飛點 (m)</th><th>判定</th></tr>
{sumrows}</table>
<div class=cap>統計範圍：「GPS 1 關閉、純 VO 飛航線」階段。EKF−真實 = 飛控以為的位置與 SITL 真實位置的距離；VO−真實 = 飛控收到的 GPS 2 位置（GPS2_RAW）與真實位置的距離。
5.3 m/s 是因為 GUIDED 模式忽略 WPNAV_SPEED，飛得比 13A 快 3.5 倍，可視為壓力測試；之後改成以 1.5 m/s 移動目標點。</div>

<div class=pb></div>
<h2>3. 為什麼前兩版會失敗</h2>
<p><b>根本問題是延遲。</b>Jetson 每秒拍 1 張，VO 結果在拍照後約 0.5–1.5 s 才算好；但 ArduPilot 認為 MAV GPS 的資料只延遲 0.2 s（GPS2_DELAY_MS 預設）。
所以程式必須把「拍照當時」的 VO 位置推算到「現在」再送出，每秒送 5 次。推算方法錯，飛控就會被誤導。</p>
<h3>3.1 第 1 版：用平滑的 VO 速度外推 → 振盪</h3>
<p>第 1 版用最近幾步 VO 的平均速度乘上經過時間來外推，同時把這個速度送進 GPS_INPUT。但這個速度本身就落後約 1 s：飛機開始加速時，送出的位置和速度都還是舊的，
飛控以為自己還沒動，於是加更多；到真的過頭了，VO 才反映，飛控又往回拉。這是典型的「延遲回授」振盪，振幅從 ±1 m 長到 ±6 m（圖 3），
EKF 判定 GPS Glitch、緊急重設航向，最後 <b>EKF failsafe 切 LAND</b>，降落點離航點 78 m。</p>
<img src="fig3_nav1_osc_zh.png"><div class=cap>圖 3　第 1 版：GPS 1 關閉後（66 s）真實位置（黑）與 EKF（藍）來回擺動，越擺越大。</div>
<h3>3.2 第 2 版：送飛控自己的速度 → EKF 鎖住自己的錯</h3>
<p>第 2 版改用飛控 EKF 自己在這段時間的位移來補延遲（這部分正確，保留到最終版），但速度改送「飛控自己目前的速度」。結果 EKF 每次收到的速度量測都跟它自己的估計一樣，
等於一直被告知「你的速度是對的」，VO 位置想把它拉回來也拉不動。圖 2 第二列：回到起飛點懸停時，送入的 VO 離真實位置只有 0.3–0.7 m，EKF 卻以約 0.5 m/s 慢慢漂走，
從 1.4 m 漂到 7.4 m；航線途中 83% 的時間被判為 GPS Glitch。</p>
<h3>3.3 最終版：VO 步速度＋飛控的速度變化</h3>
<ul><li><b>位置</b> = 拍照當時的 VO 位置 ＋ 飛控 EKF 從拍照到（現在 − 0.2 s）的位移。EKF 在 1–2 秒內的位移很準（主要靠 IMU），所以這個補償幾乎不會加入誤差。</li>
<li><b>速度</b> = 最近一步 VO 的平均速度（兩張照片的位移 ÷ 時間，代表兩張照片中間那個時刻的速度）＋ 飛控從那個時刻到現在的速度變化。
絕對速度來自 VO，只有短時間的「變化量」來自飛控，所以不會自己確認自己。</li></ul>
<p>兩個問題都消失：5.3 m/s 壓力測試 EKF−真實 RMS {S['vo_5ms']['ph']['denied']['ek_rms']:.2f} m，1.5 m/s 時 {V['ek_rms']:.2f} m，全程沒有 GPS Glitch。</p>
<div class=note>對照組「不送速度（--fc-vel none）」也一樣好（1.5 m/s 時 RMS {S['none']['ph']['denied']['ek_rms']:.2f} m），但必須把飛控 <code>EK3_SRC1_VELXY</code> 改成 0，
否則 EKF 會把沒送的速度當成 0 融合；這也會讓平常的真 GPS 速度不被使用。所以預設採用 <code>--fc-vel vo</code>，飛控參數不用改。</div>

<div class=pb></div>
<h2>4. 最終版結果</h2>
<img src="fig1_tracks_zh.png"><div class=cap>圖 1　四次測試的軌跡。黑線 = 真實位置，藍線 = 飛控 EKF，紅點 = 送入的 VO，綠線 = 目標航線。第 1 版（左上）在第一段就失控；最終版（左下）緊貼航線。</div>
<table><tr><th>階段</th><th>最終版 vo：EKF−真實 RMS / 最大 (m)</th><th>VO−真實</th><th>對照 none：EKF−真實</th><th>VO−真實</th></tr>
{phrows}</table>
<div class=cap>1.5 m/s。「GPS 1 關、VO 永久中斷」階段是飛控沒有任何位置來源時 LAND 的漂移，不是 VO 的誤差。</div>
<table><tr><th>真實位置離目標 (m)</th><th>最終版 vo 1.5 m/s</th><th>對照 none 1.5 m/s</th><th>vo 5.3 m/s</th><th>none 5.3 m/s</th></tr>{wprows}</table>

<img class=pb src="fig2_error_zh.png"><div class=cap>圖 2　誤差隨時間。第 1 版振盪後 failsafe；第 2 版大部分時間 GPS Glitch（橘色），回起飛點後 EKF 漂走；
最終版與對照組的 EKF 誤差（藍）緊跟送入的 VO 誤差（紅），代表飛控如實跟著 VO，沒有放大。</div>

<div class=pb></div>
<h2>5. 失效處理</h2>
<img src="fig4_fallback_zh.png"><div class=cap>圖 4　最終版的後段。上：誤差；中：GPS 1 與 GPS 2（VO）的定位狀態；下：GPS_PRIMARY（1 = 用 VO 導航）。</div>
<table><tr><th>情況</th><th>程式／飛控的反應</th><th>SITL 實測</th></tr>
<tr><td>爬升時 VO 連續失敗（13A 紀錄起飛後第 62、63 張失敗）</td><td>超過 2.5 s 沒有新 VO → 送 no fix；還沒切 VO，所以不影響導航</td><td>出現 VO LOST 後 1 s 恢復，之後 5 步成功才切 VO</td></tr>
<tr><td>GPS 1 正常、VO 中斷 6 s</td><td>2.5 s 後送 no fix，並設 GPS_PRIMARY 0</td><td>{fmt(S['vo']['back'], 1)} s 後切回 GPS 1，EKF 誤差降到 0</td></tr>
<tr><td>VO 恢復</td><td>重新累積 5 步成功才再設 GPS_PRIMARY 1</td><td>約 5 s 後切回 VO（第 2 版時發現的計數未歸零問題已修正）</td></tr>
<tr><td>GPS 1 關、VO 永久中斷</td><td>程式設 GPS_PRIMARY 0；飛控沒有位置來源，EKF failsafe</td><td>{fmt(S['vo']['land'], 1)} s 後 LAND，安全著陸（無位置保持，落點偏 {fmt(S['vo']['landed'], 1)} m）</td></tr>
<tr><td>程式結束</td><td>把 GPS_PRIMARY / GPS_AUTO_SWITCH 改回啟動時的值</td><td>log 顯示已送出原值</td></tr></table>

<h2>6. 限制與尚未驗證的部分</h2>
<ul>
<li><b>VO 誤差是重播的：</b>13A 是一次 VO 表現良好的飛行（{TR['n']} 張中只有 {TR['fail']} 張失敗）。草地、水面、陰影等造成的連續失敗、或 VO 算錯但沒判為失敗的情況，SITL 沒有涵蓋。</li>
<li><b>VO 和飛機運動沒有互動：</b>SITL 裡 VO 誤差依時間加上去，不會因為飛機轉彎、傾斜、加速而變大；實機的 VO 在轉彎和急加速時誤差較大。</li>
<li><b>傳輸延遲較理想：</b>SITL 走 TCP；實機是 57600 baud 序列埠，同時有 Mission Planner 顯示封包，延遲和偶發丟包可能較大。GPS_INPUT 每秒 5 次約 0.4 kB/s，頻寬足夠。</li>
<li><b>長時間累積誤差：</b>VO 誤差會隨距離累積（13A 終點 {TR['end']:.2f} m）；飛得越遠越不準。本測試只有約 270 m。程式把 hacc 隨路徑增加（每公尺 +2%），但飛控不會因此自動切回 GPS 1。</li>
<li><b>只測了 nav 模式：</b>gps2（備援）模式的切換由飛控 GPS_AUTO_SWITCH 決定，邏輯較簡單，未單獨在 SITL 測試。</li>
</ul>

<h2>7. 建議的實機試飛順序</h2>
<ol>
<li><b>gps2 模式，真 GPS 正常：</b>VO 只當備援，飛控一直用 GPS 1。飛完比對 <code>vo_fc_log.csv</code> 送出的位置與真 GPS。</li>
<li><b>nav 模式，真 GPS 正常：</b>起飛後飛控改用 VO 導航，GPS 1 留著當退路。在空曠處、低速，遙控器隨時準備切 AltHold。</li>
<li><b>nav 模式，中途停止程式：</b>確認飛控馬上退回 GPS 1。</li>
<li><b>真正無 GPS：</b>以上都多次成功後才做。</li></ol>
<p>詳細步驟、預期結果與 Mission Planner 設定見另一份文件《VO 送入飛控程式流程與使用說明》。</p>

<h2>附錄：檔案與重跑方式</h2>
<table><tr><th>檔案</th><th>內容</th></tr>
<tr><td><code>sitl_vo_fc_20261213/&lt;run&gt;/sitl_log.csv</code></td><td>每 0.2 s：真實、EKF、GPS 1、GPS 2、送入的 VO、目標、模式、GPS_PRIMARY、EKF 旗標</td></tr>
<tr><td><code>&lt;run&gt;/vo_fc_log.csv</code></td><td>每次 GPS_INPUT 的內容（位置、fix、hacc、速度、延遲、補償量、是否 VO 導航）</td></tr>
<tr><td><code>&lt;run&gt;/console.txt</code>、<code>statustext.txt</code></td><td>測試程式輸出、飛控訊息</td></tr>
<tr><td><code>track_20261213A_cam1.csv</code></td><td>VO 誤差來源（replay_vo_imghead.py 重播 13A cam1）</td></tr></table>
<p>重跑：<code>python sitl_vo_fc.py --track sitl_vo_fc_20261213/track_20261213A_cam1.csv --out &lt;資料夾&gt;</code>
（加 <code>--fc-vel none --param EK3_SRC1_VELXY 0</code> 跑對照組；<code>--instance 1</code> 可同時跑第二個 SITL）。
資料夾 nav1、nav2 是用當時的舊版程式跑的，現在的程式無法重現。</p>
</body></html>"""

hp = os.path.join(OUT, "report_sitl_vo_fc_zh.html")
open(hp, "w", encoding="utf-8").write(html)
pdf = os.path.join(OUT, "VO送入飛控_SITL驗證報告_20261213.pdf")
edge = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
tmp = os.path.join(OUT, "_tmp.pdf")
subprocess.run([edge, "--headless", "--disable-gpu", "--user-data-dir=" + os.path.join(os.environ.get("TEMP", OUT), "edge_pdf_profile"),
                "--no-pdf-header-footer", f"--print-to-pdf={tmp}", "file:///" + hp.replace("\\", "/")], check=True, timeout=120)
os.replace(tmp, pdf)
print("wrote", pdf, os.path.getsize(pdf))
