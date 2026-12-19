"""GPS-less VO 專案開發紀錄（2026-07 ~ 2026-12，繁體中文）-> fig + HTML -> PDF（Edge 列印）。
數字取自各次飛行分析的 VO_summary_*.csv、報告與 git commit 說明。"""
import os, subprocess
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
plt.rcParams['font.family'] = ['Microsoft JhengHei', 'sans-serif']
plt.rcParams['axes.unicode_minus'] = False

# ---- figure: accuracy progress (cam1 77 deg lens) ----
flights = ['11/29', '12/05A', '12/05B', '12/09A', '12/09B', '12/13A', '12/13B']
offline = [17.75, 2.04, 3.97, 2.41, 3.49, 0.86, 1.50]
off_lbl = ['逐張\n比例校正', '關鍵幀\n雲台', '逐張\n雲台', '影像航向 H', '關鍵幀', '影像航向 H', '影像航向 H']
onboard = {'12/09A': 7.65, '12/13A': 0.96, '12/13B': 1.75}
fig, ax = plt.subplots(figsize=(11, 4.6))
x = range(len(flights))
ax.bar([i - 0.2 for i in x], offline, 0.38, color='#5B8DB8', label='電腦離線分析（最佳方法，第一段與 GPS 對齊）')
for i, (v, l) in enumerate(zip(offline, off_lbl)):
    ax.text(i - 0.2, v + 0.25, f"{v:.2f}", ha='center', fontsize=8.5)
    ax.text(i - 0.2, -1.9, l, ha='center', fontsize=7.5, color='#555')
for k, v in onboard.items():
    i = flights.index(k)
    ax.bar(i + 0.2, v, 0.38, color='#D9822B', label='Jetson 機上即時 VO（不用 GPS 對齊）' if k == '12/09A' else None)
    ax.text(i + 0.2, v + 0.25, f"{v:.2f}", ha='center', fontsize=8.5)
ax.axhline(1.30, color='#4E8A3A', ls='--', lw=1)
ax.text(1.55, 5.2, 'SITL：VO 取代 GPS 的導航誤差 1.30 m（綠虛線）', fontsize=8.5, color='#4E8A3A')
ax.set_xticks(list(x)); ax.set_xticklabels(flights)
ax.set_ylim(-2.6, 19); ax.set_ylabel('位置誤差 RMSE (m)'); ax.grid(axis='y', alpha=.3)
ax.legend(fontsize=8.5, loc='upper center')
ax.set_title('cam1（77° 鏡頭）VO 位置誤差的進展（每次飛行約 180–290 m 航程）', fontsize=11)
fig.text(0.01, 0.01, '12/13A 機上值為起飛時重設原點後的重算值（原始值因地面搬動偏 17 m，已由 7f53d00 修正）；12/09A 機上值是舊版程式（未設 mount yaw、羅盤航向）。',
         fontsize=7.5, color='#555')
fig.tight_layout(rect=(0, 0.03, 1, 1)); fig.savefig(os.path.join(HERE, 'fig_progress_zh.png'), dpi=120); plt.close(fig)

PERIODS = [
 ("第 1 期　2026-07　專案起步：VO 演算法與飛控介面", "7/26",
  """<ul>
<li>從 VIO-codes 獨立成本專案。建立核心 VO：照片中央裁切 → SIFT／ORB 特徵比對 → Lowe 比值測試 → RANSAC 相似轉換（旋轉＋縮放＋平移）→ 用高度與相機視角換算成公尺。</li>
<li>建立飛控介面：<code>PositionTracker</code> 以一個絕對錨點加上逐段 VO 推算位置，透過 MAVLink <code>GPS_INPUT</code> 當成 Pixhawk 的 GPS 2；並寫了 Jetson 即時拍照迴圈 <code>live_vo_gps.py</code>。</li>
<li>合成資料驗證數學正確（誤差 &lt; 3 cm）；但用 3 張實拍照片測試誤差 58–85%。</li></ul>
<div class=find><b>學到：</b>照片間隔太遠、重疊太少時 VO 不可靠，必須「密集連拍」。</div>""",
  "47c22ac、5d20750"),
 ("第 2 期　2026-08　DJI 密集序列驗證與比例校正", "8/13–8/17",
  """<ul>
<li>用 199 張 2 秒間隔的 DJI 照片批次跑 VO：198/198 組全部成功，證實「密集拍攝 → VO 可靠」。</li>
<li>即時速度重播 DJI 照片、把推算位置送進實體 Pixhawk，Mission Planner 上看得到 VO 移動。</li>
<li>和真實 GPS 比對：發現系統性距離高估約 16.8%（直線與轉彎相同 → 純粹是相機視角／高度假設的比例誤差）。最小平方擬合比例係數後，平均誤差 30.1 m → 4.0 m。</li></ul>
<div class=find><b>學到：</b>VO 的比例尺完全取決於焦距與高度，<b>相機必須校正</b>，不能用規格表的視角。</div>""",
  "0f5ac5c、04d594f、219a210、1658042"),
 ("第 3 期　2026-09 ～ 11 月上旬　換新相機、實飛紀錄工具與穩定性", "9/13、11/1、11/7、11/8",
  """<ul>
<li>9/13 第一次分析飛行照片的特徵點與移動（features 圖、合併 log）。</li>
<li>改用 77° 下視鏡頭，寫 <code>vo_flight_capture.py</code>：起飛後自動開始拍照、檔名同時記錄真 GPS 與 VO，只紀錄不回寫飛控，方便飛完比對。另有地面自我檢查、穩定性測試、背景啟動腳本與 systemd 服務。</li>
<li>11/1、11/7 實飛發現相機不穩：CSI／I2C 連線不良、重複開關相機造成 CMA 記憶體耗盡，以及自我檢查的資源洩漏。</li>
<li>11/8 修正：RANSAC 退化時高度變化算出 NaN、永久污染位置；改用固定曝光（自動曝光造成動態模糊）；降落自動停止加防抖動。</li></ul>""",
  "6efa302、0b317f6"),
 ("第 4 期　2026-11 中下旬　拍照程式整理與雙鏡頭＋GPS", "11/20–11/28；飛行 11/21",
  """<ul>
<li>所有拍照程式預設 CAM1（77°）、關閉 TNR 降噪（會疊合前後影格造成拖影）；啟動腳本加 <code>set -m</code>，讓 stop 能正常結束並釋放相機；新增不需飛控的拍照工具；撰寫《拍照程式使用說明》。</li>
<li><code>photo_capture_dualcam_GPS</code>：兩顆鏡頭同時拍，檔名寫入拍照當下的 GPS 與相對高度，作為之後分析的標準資料格式。</li>
<li>11/21 兩趟飛行（50 m、60 m）：cam1 繞一圈的閉合誤差 1.15%／2.83%，cam0（166° 魚眼）6.9–9.0%。</li></ul>
<div class=find><b>學到：</b>77° 的 cam1 明顯比魚眼 cam0 準；拍照程式的「乾淨停止」與相機獨佔很重要。</div>""",
  "85cf29b、758fb5f、b3255f5、a498ee3"),
 ("第 5 期　2026-11-29 ～ 12-06　姿態記錄、關鍵幀 VO、相機校正與即時 VO", "飛行 11/29、12/05 A/B、12/06",
  """<ul>
<li><code>photo_capture_dualcam_GPS_ATT</code>：檔名再加上機身姿態（roll／pitch／yaw）與雲台角度；12/04 改成以 Pixhawk 時間戳記<b>內插到拍照瞬間</b>（原本平均晚 58 ms、最多 146 ms → 0 ms）。</li>
<li>關鍵幀 VO（<code>kf_vo.py</code>）：與較舊的關鍵幀比對以減少累積誤差。11/29 分析：比例尺與焦距假設錯誤造成誤差 12–48 m。</li>
<li><b>相機校正</b>（ChArUco）：cam1 實際焦距 1179 px，舊程式假設 804.6 px → 舊程式的 VO 步長長了約 46%。12/05 飛行也從資料反推出 1167–1182 px，互相印證。</li>
<li><b>第一支即時 VO 拍照程式</b> <code>photo_capture_dualcam_GPS_ATT_VO</code>：用校正後的鏡頭模型與拍照時姿態把特徵投影到地面，邊飛邊算。</li>
<li>12/05 A/B（cam1 在雲台上）：cam1 關鍵幀 VO RMSE 2.04 m、逐張 2.71 m。</li>
<li>12/06 分析 8 次 GCS 失效保護：都發生在起飛點正上方 — 地面垂直天線正上方是訊號死角，加上機上雜訊高。</li></ul>""",
  "f23b22e、cb8f583、671b515、439228d、2d4fe8e、77aa1e2"),
 ("第 6 期　2026-12-09 ～ 12-11　鏡頭固定安裝、影像航向、Mission Planner 即時顯示", "飛行 12/09 A/B",
  """<ul>
<li>兩顆鏡頭改為<b>固定安裝</b>（不用雲台），比較四種方法：A 純影像、B ＋機身姿態、B2 ＋爬升校正、H ＋<b>影像航向</b>（用影像旋轉累積航向，只在開頭對羅盤錨定一次）。</li>
<li>12/09A：H 方法 cam1 RMSE 2.41 m，各段方向誤差 ±2° 以內；羅盤在第一段巡航後會偏 6–7°，是主要誤差來源。也發現影像航向的正負號錯誤並修正。</li>
<li>新程式 <code>photo_capture_dualcam_GPS_ATT_VO_imghead</code>：機上即時用影像航向、mount yaw −7°。重播 12/09 A/B：1.69／2.01 m（舊機上程式 7.65 m）。</li>
<li>cam0 魚眼用棋盤格重新校正（f 約 603 px）。</li>
<li><b>Mission Planner 即時顯示</b>：自製 DualPosition 外掛，VO 位置以紅線畫在真 GPS 軌跡旁；修正系統 ID 問題（外掛曾丟掉整趟封包）。</li></ul>
<div class=find><b>學到：</b>鏡頭固定＋校正後，比例誤差已很小，<b>航向</b>變成主要誤差；影像航向比羅盤穩定。</div>""",
  "22bdb98、2e8ad35、2bf014e、7465a98、a216f13、8745cf2、3a7bf0d、5819bda、078703d"),
 ("第 7 期　2026-12-13　實飛問題修正與「VO 取代 GPS」", "飛行 12/13 A/B",
  """<ul>
<li>12/13B：SSH 終端機卡住 → <code>tee</code> 卡住 → 程式的輸出管線滿了 → 拍照、VO、顯示在 50 m 空中全部停住。改成只寫 log 檔，終端機另用 tail 觀看。</li>
<li>12/13A：開機後飛機在地面被搬動 16.7 m，VO 在草地上幾乎全失敗，整趟偏 17 m。改成<b>起飛 2 m 時重設 VO 原點</b>：RMSE 16.98 → 1.02 m。</li>
<li>VO 失敗時的補救：錨定後用<b>羅盤變化量</b>補旋轉（強制失敗測試：航向誤差 7.7° → 1.8°）；飛行中用<b>最近平均速度</b>補位移（最多 3 s）。cam0 mount yaw 預設改 −7°。</li>
<li>12/13B 機上即時 VO（cam1）<b>RMSE 1.75 m、終點 0.87 m（176 m 航程），完全不用 GPS 對齊</b> — 目前最好的機上結果。</li>
<li>新程式組 <code>vo_fc.py</code>：<code>--vo-to-fc gps2</code>／<code>nav</code> 把 VO 當成飛控的 GPS 2，nav 模式起飛後自動切到 VO 導航、VO 中斷自動退回 GPS。</li>
<li><b>ArduPilot SITL 驗證</b>：抓到兩個設計錯誤（延遲回授造成振盪；送飛控自己的速度造成漂移）並修正；最終版只靠 VO 飛 13A 航線，導航誤差 RMSE 1.30 m，失效處理正確。產出 SITL 驗證報告與程式說明文件。</li></ul>""",
  "141931a、7f53d00、8bbfb8c、a7058e3、0184548、de7dffa、2ae718c、77d82ed、7a9fec3"),
 ("第 8 期　2026-12-19　第一次「VO 導航」實飛與修正", "飛行 12/19（--vo-to-fc nav）",
  """<ul>
<li>第一次讓 Pixhawk <b>實際用 VO 導航</b>（GPS 1 仍在當退路）。VO 的<b>比例尺很準（每步 VO/GPS 1.00）</b>，但<b>方向一路變錯</b>（−21° → −95°），飛 150 m 後偏約 190 m；兩次 EKF Failsafe 自動降落（shot 159、242），使用者手動救回，落地翻倒。</li>
<li>找到的問題：(1) nav 在<b>地面</b>就啟動（第一張照片被當成起飛）；(2) VO 原點取自 EKF 位置，而 nav 時 EKF 就是 VO 自己 → 錯 10.7 m；
(3) <b>航向回授迴圈</b>：EKF emergency yaw reset（−47°）與 lane switch（−31°）經由補旋轉寫進 VO 航向，EKF 又拿 VO 速度修正 yaw；
(4) 單張照片 VO 跳點變成 7.3 m/s 的速度 → 第 2 次降落；(5) 救機時程式自動切回 VO，EKF 跳 63 m。</li>
<li>修正（vo_fc.py）：地面不切 nav、nav 等航向錨定、VO 原點與 log 參考改用<b>真實 GPS 1</b>、補旋轉改用<b>陀螺儀積分</b>、退回 GPS 1 後整趟不再切回、<b>單步速度上限</b>（VO 速度與飛控速度差 ≤ 3.0 + 0.3 × 速度 m/s）。</li>
<li>驗證：同一批 300 張照片重播新版，shot 250 誤差 178 → 24 m；SITL 正常航線 RMSE 1.20 m；SITL 注入 3 張 6 m 跳點：關閉上限時 EKF failsafe 降落、開啟後航線飛完（但帶著 18 m 跳點誤差）。</li></ul>
<div class=find><b>學到：</b>VO 和 EKF <b>互相參考</b>時沒有獨立的航向基準，誤差會自我放大；VO 需要的參考（原點、轉角）必須來自 EKF 以外（GPS 1、陀螺）。log 的「誤差」欄也必須和獨立真值比，否則會看到假的改善。</div>""",
  "fba93a2、8f8ce0f、ec7452a、3df1775"),
]

sections = ""
for title, when, body, commits in PERIODS:
    sections += f"""<div class=period><h2>{title}</h2><div class=when>日期／飛行：{when}　・　commit：{commits}</div>{body}</div>\n"""

html = f"""<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><title>GPS-less VO 開發紀錄</title>
<style>
@page {{ size: A4; margin: 14mm; }}
body {{ font-family: 'Microsoft JhengHei', 'Segoe UI', sans-serif; font-size: 10pt; color: #222; line-height: 1.55; }}
h1 {{ font-size: 19pt; color: #1F3A5F; margin: 0 0 2px 0; }}
h2 {{ page-break-after: avoid; font-size: 12pt; color: #1F3A5F; border-bottom: 2px solid #1F3A5F; padding-bottom: 2px; margin: 12px 0 3px 0; }}
.sub {{ color: #555; margin-bottom: 8px; }}
.when {{ font-size: 8.5pt; color: #777; margin-bottom: 3px; }}
.period {{ page-break-inside: avoid; }}
table {{ page-break-inside: avoid; border-collapse: collapse; width: 100%; font-size: 9pt; margin: 4px 0 8px 0; }}
th {{ background: #1F3A5F; color: white; padding: 4px 5px; text-align: left; font-weight: 600; }}
td {{ border-bottom: 1px solid #ddd; padding: 3px 5px; vertical-align: top; }}
td.nw {{ white-space: nowrap; }}
.box {{ background: #F3F6FA; border-left: 4px solid #1F3A5F; padding: 6px 10px; margin: 6px 0; }}
.find {{ background: #FFF8E1; border-left: 4px solid #E0A800; padding: 3px 10px; margin: 4px 0; font-size: 9.5pt; }}
code {{ font-family: Consolas, monospace; font-size: 8.8pt; background: #f2f2f2; padding: 0 3px; }}
img {{ width: 100%; page-break-inside: avoid; }}
ul {{ margin: 3px 0; padding-left: 18px; }} li {{ margin: 2px 0; }}
.pb {{ page-break-before: always; }}
</style></head><body>
<h1>GPS-less 視覺里程計（VO）專案開發紀錄</h1>
<div class=sub>2026 年 7 月 ～ 12 月・F450 無人機、Jetson Orin Nano、Pixhawk（ArduCopter）・
GitHub：Scott-Taiwan/VO-260726（77 個 commit）・整理日期 2026-12-13，2026-12-19 更新</div>

<div class=box><b>一句話總結：</b>從「3 張照片誤差 58–85%」開始，經過密集拍攝、相機校正、姿態時間對齊、固定安裝、影像航向與多項實飛問題修正，
到 12 月中 Jetson 機上即時 VO 已能在不用 GPS 的情況下做到約 <b>1–2 m</b> 的位置誤差（約 180–270 m 航程），
並完成「VO 當飛控 GPS」的程式與 SITL 模擬驗證（導航誤差 1.30 m）。12/19 第一次實機以 VO 導航：比例尺準確，但 VO 與 EKF 互相參考的航向迴圈讓方向誤差放大、兩次自動降落；
已修正並以重播與 SITL 驗證（SITL 1.20 m），下一步是再次實機試飛。</div>

<table><tr><th class=nw>時期</th><th>主題</th><th>關鍵成果</th></tr>
<tr><td class=nw>7 月</td><td>專案起步</td><td>SIFT＋RANSAC VO、GPS_INPUT 介面；發現必須密集拍攝</td></tr>
<tr><td class=nw>8 月</td><td>DJI 序列驗證</td><td>198/198 組成功；比例校正後誤差 30 → 4 m</td></tr>
<tr><td class=nw>9 月～11 月上</td><td>新相機與實飛工具</td><td>77° 下視鏡頭、飛行紀錄程式；修相機不穩、NaN、曝光</td></tr>
<tr><td class=nw>11 月中下</td><td>拍照程式整理</td><td>雙鏡頭＋GPS 檔名；cam1 閉合誤差 1–3%</td></tr>
<tr><td class=nw>11/29～12/06</td><td>校正與即時 VO</td><td>姿態內插到拍照瞬間；cam1 焦距 1179 px（舊假設差 46%）；第一支即時 VO 程式</td></tr>
<tr><td class=nw>12/09～12/11</td><td>固定安裝、影像航向</td><td>影像航向取代羅盤，cam1 2.41 m；Mission Planner 紅線即時顯示</td></tr>
<tr><td class=nw>12/13</td><td>實飛修正、VO 取代 GPS</td><td>起飛重設原點、失敗補救；機上 1.75 m；vo_fc.py＋SITL 驗證</td></tr>
<tr><td class=nw>12/19</td><td>第一次 VO 導航實飛</td><td>發現航向回授迴圈、地面切 nav、原點錯 10.7 m、跳點降落；改用 GPS 1／陀螺當參考、單步速度上限</td></tr></table>

<img src="fig_progress_zh.png">
<div style="font-size:8.5pt;color:#555">各次飛行條件（雲台／固定、高度、航線）不同，且離線分析用第一段 GPS 對齊航向，數字只能看趨勢，不宜逐一嚴格比較。
12/19 未列入：那趟飛機本身由 VO 導航，VO 航向被 EKF 回授拉偏，誤差（最大約 190 m）反映的是迴圈問題，不是 VO 本身的精度。</div>

<div class=pb></div>
{sections}

<h2>半年來的重要經驗</h2>
<ul>
<li><b>資料品質先於演算法：</b>密集拍攝（每秒 1 張）、固定曝光、關閉 TNR、姿態與 GPS 內插到拍照瞬間，每一項都直接改善 VO。</li>
<li><b>相機一定要校正：</b>焦距假設錯 46% 就讓所有步長錯 46%；cam1 校正後比例誤差只剩 1–2%。</li>
<li><b>航向是長距離誤差的主因：</b>羅盤會偏 5–7°，改用影像旋轉累積航向、只錨定一次後，航線方向誤差降到 ±2°。</li>
<li><b>實飛會遇到程式以外的問題：</b>地面搬動、SSH 卡住、天線死角、相機連線不良 — 每次飛行後都做完整分析並把修正寫回程式。</li>
<li><b>先模擬再上機：</b>SITL 在不冒風險的情況下抓到兩個會讓飛機失控的設計錯誤。</li>
<li><b>閉迴路和開迴路不一樣：</b>VO 只「紀錄」時很準，一旦飛控拿它導航，VO 和 EKF 互相參考的回授（航向、原點）會讓誤差放大；SITL 沒有影像，抓不到這類問題，要靠實飛 log 重播。</li></ul>

<h2>下一步</h2>
<ul>
<li>Jetson 已更新到 3df1775；依《VO 送入飛控程式流程與使用說明》第 7 節再做一次 nav 試飛（先用 GPS 1 平飛完成航向錨定、速度 ≤ 5 m/s、避開樹林）。</li>
<li>VO 跳點的位置誤差（速度上限只防降落）：在 vo_core 端剔除可疑步；評估 <code>EK3_GSF_RST_MAX 0</code> 防止 EKF 自己的 yaw reset。</li>
<li>更多地面種類（草地、水泥、水面旁）與更長航程的資料，檢驗 VO 連續失敗與累積誤差。</li>
<li>結合絕對定位（衛星圖磚比對，gpsless_mapping／superpoint）定期重設 VO 原點，消除長距離累積誤差。</li></ul>
</body></html>"""

hp = os.path.join(HERE, "VO開發紀錄_2026H2.html")
open(hp, "w", encoding="utf-8").write(html)
pdf = os.path.join(HERE, "VO專案開發紀錄_2026下半年.pdf")
edge = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
tmp = os.path.join(HERE, "_tmp.pdf")
subprocess.run([edge, "--headless", "--disable-gpu", "--user-data-dir=" + os.path.join(os.environ.get("TEMP", HERE), "edge_pdf_profile"),
                "--no-pdf-header-footer", f"--print-to-pdf={tmp}", "file:///" + hp.replace("\\", "/")], check=True, timeout=120)
os.replace(tmp, pdf)
print("wrote", pdf, os.path.getsize(pdf))
