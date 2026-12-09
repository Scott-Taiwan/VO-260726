"""Builds 影像航向VO程式說明.pdf (Chinese introduction to photo_capture_dualcam_GPS_ATT_VO_imghead.py, its VO core,
the replay tools and plot_vo_route.py). Numbers are read from the replay folders' vo_log.csv; figures are embedded.
Run on Windows (Edge headless prints the PDF):  python docs_imghead/make_doc_imghead_zh.py"""
import os, csv, base64, subprocess, shutil, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
PO = os.path.join(ROOT, "photo_obtained")


def img(p):
    return "data:image/png;base64," + base64.b64encode(open(p, "rb").read()).decode()


def stats(folder):
    R = [r for r in csv.DictReader(open(os.path.join(folder, "vo_log.csv"), encoding="utf-8-sig")) if r["cam"] == "1"]
    e = np.array([float(r["cum_err_m"]) for r in R if r["cum_err_m"]])
    first = next(r for r in R if r["anchor_n"] and int(r["anchor_n"]) > 0)
    lock = next(r for r in R if r["anchor_locked"] == "1")
    return dict(n=len(R), rmse=np.sqrt(np.mean(e ** 2)), mx=e.max(), end=e[-1], fail=sum(r["vo_ok"] == "0" for r in R) - 1,
                first=first["shot"], first_h=float(first["h_m"]), lock=lock["shot"],
                ms=np.median([float(r["proc_ms"]) for r in R]))


SA = stats(os.path.join(PO, "20261209A_imghead_replay"))
SB = stats(os.path.join(PO, "20261209B_imghead_replay"))
F_A = img(os.path.join(PO, "20261209A_imghead_replay", "VO_route_cam1.png"))
F_B = img(os.path.join(PO, "20261209B_imghead_replay", "VO_route_cam1.png"))
F_8 = img(os.path.join(ROOT, "flight_analysis_20261209A", "fig8_vo_imghead_zh.png"))

html = f"""<!doctype html><html><head><meta charset="utf-8"><title>影像航向 VO 程式說明</title>
<style>
@page {{ size: A4; margin: 14mm; }}
body {{ font-family: 'Microsoft JhengHei', 'Segoe UI', sans-serif; font-size: 10pt; color: #222; line-height: 1.5; }}
h1 {{ font-size: 18pt; color: #1F3A5F; margin: 0 0 2px 0; }}
h2 {{ page-break-after: avoid; font-size: 12.5pt; color: #1F3A5F; border-bottom: 2px solid #1F3A5F; padding-bottom: 2px; margin: 14px 0 6px 0; }}
h3 {{ page-break-after: avoid; font-size: 10.5pt; color: #1F3A5F; margin: 8px 0 3px 0; }}
.sub {{ color: #555; margin-bottom: 8px; }}
table {{ page-break-inside: avoid; border-collapse: collapse; width: 100%; font-size: 9pt; margin: 4px 0 6px 0; }}
th {{ background: #1F3A5F; color: white; padding: 4px 5px; text-align: left; font-weight: 600; }}
td {{ border-bottom: 1px solid #ddd; padding: 3px 5px; vertical-align: top; }}
tr.best td {{ background: #E2F0D9; font-weight: 600; }}
.box {{ background: #F3F6FA; border-left: 4px solid #1F3A5F; padding: 6px 10px; margin: 6px 0; }}
.note {{ background: #FFF8E1; border-left: 4px solid #E0A800; padding: 5px 10px; margin: 6px 0; font-size: 9.5pt; }}
img {{ page-break-inside: avoid; break-inside: avoid; display: block; width: 100%; margin: 4px 0 0 0; }}
.cap {{ font-size: 8.5pt; color: #555; margin: 0 0 8px 0; }}
ul, ol {{ margin: 3px 0; padding-left: 20px; }} li {{ margin: 2px 0; }}
code, pre {{ font-family: Consolas, 'Courier New', monospace; font-size: 8.6pt; }}
code {{ background: #EEF1F5; padding: 0 3px; border-radius: 2px; }}
pre {{ background: #F5F5F5; border: 1px solid #ddd; padding: 5px 8px; margin: 4px 0 6px 0; white-space: pre-wrap; word-break: break-all; page-break-inside: avoid; }}
.pb {{ page-break-before: always; }}
.flow {{ display: flex; align-items: stretch; gap: 4px; margin: 6px 0 8px 0; page-break-inside: avoid; }}
.flow div.s {{ flex: 1; background: #F3F6FA; border: 1px solid #1F3A5F; border-radius: 4px; padding: 4px 5px; font-size: 8.4pt; }}
.flow div.s b {{ display: block; color: #1F3A5F; font-size: 9pt; }}
.flow div.s.new {{ background: #FDECEA; border-color: #d62728; }} .flow div.s.new b {{ color: #d62728; }}
.flow div.a {{ align-self: center; color: #1F3A5F; font-weight: bold; }}
.fn {{ font-family: Consolas, monospace; font-size: 8.4pt; background: #F5F5F5; border: 1px solid #ddd; padding: 5px 8px; margin: 4px 0; word-break: break-all; }}
.fn .g {{ color: #555; }} .fn .a {{ color: #1f77b4; }} .fn .v {{ color: #d62728; font-weight: bold; }}
</style></head><body>

<h1>影像航向 VO 程式說明</h1>
<div class=sub>photo_capture_dualcam_GPS_ATT_VO_imghead.py・vo_imghead.py・run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh・plot_vo_route.py・重播工具｜2026-12-09</div>

<div class=box><b>摘要：</b>新程式保留原本的拍照、GPS、姿態記錄，只更換即時 VO 的算法：
<b>（1）航向改用影像旋轉</b>（相鄰照片之間量出的旋轉角累加），不再每張都使用羅盤；
<b>（2）cam1 安裝偏角 −7°</b>；
<b>（3）不需要用 GPS 做方向對齊</b>：只在水平飛行開始時取 20 張羅盤的平均值定一次起始方向，之後不再使用羅盤。
VO 估計的位置和它與實際 GPS 的誤差會直接寫進照片檔名，搭配做圖工具即可畫出路線圖。<br>
用 12/09 兩趟的照片，依照即時順序重播（全程不用 GPS 修正）：<b>A 趟 RMSE {SA['rmse']:.2f} m、終點 {SA['end']:.2f} m</b>（舊程式飛行時實際為 7.65 m / 7.6 m）；
<b>B 趟 RMSE {SB['rmse']:.2f} m、終點 {SB['end']:.2f} m</b>。尚未在 Jetson 上實機飛行。</div>

<h2>1. 為什麼要改</h2>
<p>12/09 A 趟 Jetson 機上 VO 的誤差（RMSE 7.65 m）有兩個來源：
<b>安裝偏角設為 0°</b>（實際約 −7°），以及第 1 段之後<b>羅盤比實際航向少約 6–7°</b>。兩者部分互相抵銷，只修正其中一個反而不會變好。
VO 的位移本身很準（每步誤差中位數約 0.2 m）；只要把「方向」換成影像旋轉，再加上安裝偏角，誤差就降到約 2 m。下圖是當時的離線分析：</p>
<img src="{F_8}"><div class=cap>圖 1　12/09 A 趟 cam1：① Jetson 原始輸出、② 加上 −7°、③ Jetson 位移 + 影像航向 + −7°、H 為離線方法。右下圖的紫線是「影像航向 − 羅盤」，第 1 段後約差 6–7°。</div>

<h2>2. 檔案一覽</h2>
<table>
<tr><th style="width:38%">檔案</th><th>用途</th></tr>
<tr><td><code>run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh</code></td><td>啟動／停止／查詢狀態的 shell script；另有 <code>plot</code>、<code>replay</code> 子指令。<b>平常只需要用這個。</b></td></tr>
<tr><td><code>photo_capture_dualcam_GPS_ATT_VO_imghead.py</code></td><td>拍照 + 即時 VO 主程式。拍照、GPS、姿態、photo_log.csv 與舊版相同；檔名去掉 gimbal 角度，加上 VO 位置與誤差。</td></tr>
<tr><td><code>vo_imghead.py</code></td><td>VO 計算核心（不含相機與 MAVLink 程式碼）。Jetson 與電腦重播共用同一份程式碼。</td></tr>
<tr><td><code>plot_vo_route.py</code></td><td>做圖工具：輸入資料夾，從檔名畫出 GPS 與 VO（紅色）路線圖及誤差曲線。</td></tr>
<tr><td><code>replay_capture_imghead.py</code></td><td>把舊的飛行照片複製到新資料夾，用主程式的 VO 執行緒逐張重跑，產生新檔名與 vo_log.csv（原資料夾不會改動）。</td></tr>
<tr><td><code>replay_vo_imghead.py</code></td><td>快速重播評估（不複製、不改名），可比較不同參數，例如 <code>--mount-yaw</code>、<code>--anchor-frames</code>。</td></tr>
<tr><td><code>camera_calib.py</code>、<code>calib_cam1.json</code></td><td>沿用既有的鏡頭校正程式與 cam1 校正檔（fx ≈ 1178.8，RMS 0.31 px）。</td></tr>
</table>
<div class=note>舊程式 <code>photo_capture_dualcam_GPS_ATT_VO.py</code> 與它的 shell script 完全沒有更動，仍可使用。兩者不能同時執行（同一時間只能有一個程式使用相機）。</div>

<h2>3. 快速開始（Jetson）</h2>
<pre>cd ~/claude-project/gpsless_VO_run1/gpsless_VO_image
chmod +x run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh        # 第一次執行前

./run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh                # 開始（背景執行，關閉 SSH 也會繼續）
./run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh status         # 是否在執行，並顯示最新 VO 結果
tail -f logs/photo_capture_dualcam_GPS_ATT_VO_imghead_*.log      # 即時看輸出
./run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh stop           # 停止（會先把最後幾張算完並改名）

./run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh plot photo_obtained/&lt;資料夾&gt;     # 畫路線圖
./run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh replay photo_obtained/&lt;資料夾&gt;   # 重播評估</pre>
<p><b>預設參數</b>（與 12/09 A 趟相同）：<code>--port /dev/ttyTHS1 --baud 57600 --cam both --calib1 calib_cam1.json --exposure-ms 1 5 --shots 300 --interval 1 --self-check</code>。
後面再加的參數會覆蓋預設值，例如：</p>
<pre>./run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh --shots 600              # 拍更久
./run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh --mount-yaw1 -5          # 改用量到的安裝偏角
./run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh --heading compass        # 舊的羅盤做法（比較用）
./run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh --no-self-check          # 跳過開機相機檢查
./run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh help                     # 列出所有參數</pre>
<p>啟動前 script 會先檢查：校正檔是否存在（找不到時會列出可用的校正檔）、必要的 .py 是否齊全，以及是否有其他拍照程式正在使用相機。
執行中，終端機每張照片會顯示一行，例如：</p>
<pre>   VO cam1 shot 120: step 2.04 m (N -1.45, E -1.44)  hdg 246.8 (compass 241.3)  GPS 2.01 m  err 0.158 m  pos err 1.2 m  inliers 72
   VO cam1: heading anchor LOCKED at shot 98: image heading = psi -114.85 deg (mean of 20 compass samples); compass no longer used</pre>
<p>結束時會印出摘要：成功／失敗／跳過的張數、每步誤差中位數、VO 與 GPS 航程、最終位置誤差，以及航向是否已鎖定。</p>

<h2>4. VO 演算法的做法</h2>
<div class=flow>
<div class=s><b>① 特徵比對</b>CLAHE + SIFT（2000 點），比例測試 0.75，校正檔去畸變</div><div class=a>➜</div>
<div class=s><b>② 投影到地面</b>Pixhawk roll/pitch + 相對高度；平地假設</div><div class=a>➜</div>
<div class="s new"><b>③ 量位移與旋轉</b>兩張用同一影像航向投影，RANSAC 相似轉換</div><div class=a>➜</div>
<div class="s new"><b>④ 航向與位置</b>旋轉累加成影像航向；起始方向定一次</div><div class=a>➜</div>
<div class=s><b>⑤ 輸出</b>檔名 VO 經緯度 + 誤差；vo_log.csv</div>
</div>
<div class=cap>紅框為這次新增或改變的步驟；其餘沿用舊程式。</div>

<h3>4.1 特徵點比對（沿用）</h3>
<p>CLAHE 加強對比後，以 SIFT 每張取最多 2000 個特徵點，和同一相機的上一張照片配對，用比例測試（0.75）去掉不可靠的配對。
接著用 cam1 的校正參數（K、D）把像素轉成去除畸變的視線方向。離光軸超過 70° 的點不使用。</p>

<h3>4.2 投影到地面：使用姿態與高度（沿用）</h3>
<p>每條視線依拍照瞬間 Pixhawk 的 <b>roll／pitch</b>（插值到拍照時間）旋轉，與平坦地面相交，得到地面座標（公尺）。
尺度來自<b>相對高度 + 0.3 m</b>（起飛點地面到相機的高度，<code>--ground-offset-m</code>）。所以機身傾斜 2–3° 時，距離仍然正確。</p>

<h3>4.3 航向改用影像旋轉（新）</h3>
<p><b>舊做法：</b>每張照片都用羅盤 yaw 投影，羅盤偏 6–7°，每一步的方向就跟著偏。<br>
<b>新做法：</b>前後兩張都用<b>同一個影像航向 ψ</b> 投影，再以 RANSAC 擬合兩組地面點之間的相似轉換（旋轉 + 縮放 + 平移）：</p>
<ul>
<li><b>旋轉角</b>就是兩張照片之間無人機實際轉的角度，累加成影像航向：ψ<sub>新</sub> = ψ − 旋轉角。</li>
<li><b>平移量</b>經過這個旋轉修正後，就是這一步的移動量（北／東，公尺）。</li>
<li>擬合的縮放值（約 1.0）記錄在 vo_log.csv 的 <code>fit_scale</code>，可用來檢查高度與焦距是否正確。</li>
</ul>
<p>這個旋轉量舊程式其實已經算出來（vo_log.csv 的 <code>fit_rot_deg</code>），只是沒有使用。新程式完全不需要額外的計算時間。</p>

<h3>4.4 安裝偏角 −7°（新預設值）</h3>
<p>cam1 影像上方與機頭差約 −7°。這個角度放在相機旋轉矩陣裡、與 roll/pitch 一起計算（<code>--mount-yaw1</code>，預設 −7）。
在影像航向做法下，A、B 兩趟都是 −7° 最好（見第 8 節），所以 −7° 很可能就是真正的安裝角。</p>

<h3>4.5 起始方向：只用羅盤定一次（新）</h3>
<p>影像航向只知道「轉了多少」，不知道「一開始朝哪裡」，所以需要一次起始方向：</p>
<ul>
<li><b>取樣條件：</b>相對高度 &gt; <b>10 m</b>，而且 VO 速度 ≥ <b>1 m/s</b>，也就是已經在水平飛行。地面、垂直爬升、懸停都不取樣（起飛時馬達電流大，羅盤較不可靠）。</li>
<li><b>計算：</b>每次取樣記錄「羅盤 − ψ」，收集 <b>20</b> 張後取圓周平均（正確處理 359°／1° 這類跨越 0° 的情況），並抵消羅盤每張約 ±3° 的跳動。</li>
<li><b>鎖定後：</b>起始方向固定，<b>之後完全不再使用羅盤</b>。終端機會顯示 <code>heading anchor LOCKED</code>。</li>
<li><b>鎖定前：</b>暫用目前樣本的平均。程式內部以影像航向座標記錄整條軌跡，輸出時才整體旋轉；定向值更新時整條軌跡一致地轉過去，不會出現折角。</li>
<li>實例：A 趟從 #{SA['first']}（{SA['first_h']:.0f} m）開始取樣、#{SA['lock']} 鎖定；B 趟從 #{SB['first']}（{SB['first_h']:.0f} m）開始取樣、#{SB['lock']} 鎖定。</li>
</ul>

<h3>4.6 不影響拍照，失敗時不中斷</h3>
<ul>
<li>VO 在背景執行緒計算，佇列最多 8 張；VO 來不及算時跳過該張（檔名 <code>_VOskip</code>），絕不卡住拍照。</li>
<li>某一步失敗（配對太少，例如起飛瞬間）時，位置與航向維持上一張的值（<code>_VOfail</code>），下一張照常繼續。</li>
<li>每張處理時間和舊版相同（12/09 A 趟 Jetson 實測約 330 ms）；1 秒拍一張綽綽有餘。</li>
</ul>

<h2>5. 主要參數</h2>
<table>
<tr><th style="width:27%">參數</th><th style="width:13%">預設</th><th>說明</th></tr>
<tr class=best><td><code>--heading</code></td><td>image</td><td><code>image</code> = 起始方向 + 影像旋轉累加（新）；<code>compass</code> = 每張用羅盤（舊做法，比較用）</td></tr>
<tr class=best><td><code>--mount-yaw1</code></td><td>−7</td><td>cam1 影像上方相對機頭的角度（度）。重新安裝相機後要重新量</td></tr>
<tr class=best><td><code>--anchor-frames</code></td><td>20</td><td>起始方向取幾張羅盤平均</td></tr>
<tr class=best><td><code>--anchor-min-alt</code></td><td>10</td><td>取樣的最低相對高度（m）</td></tr>
<tr class=best><td><code>--anchor-min-speed</code></td><td>1</td><td>取樣的最低 VO 速度（m/s），排除懸停與垂直爬升</td></tr>
<tr><td><code>--calib1</code></td><td>calib_cam1.json</td><td>cam1 校正檔；只有給了校正檔的相機才做 VO</td></tr>
<tr><td><code>--tilt1</code></td><td>body</td><td>投影用的姿態：body = 機身 roll/pitch（固定安裝）；none = 只看 yaw（相機在雲台上保持水平時）</td></tr>
<tr><td><code>--ground-offset-m</code></td><td>0.3</td><td>起飛點地面到相機的高度，加到相對高度上</td></tr>
<tr><td><code>--vo-features</code> / <code>--vo-min-inliers</code> / <code>--vo-max-ray-deg</code></td><td>2000 / 20 / 70</td><td>SIFT 點數、最少內點數、離光軸最大角度</td></tr>
<tr><td><code>--shots</code> / <code>--interval</code></td><td>300 / 1</td><td>拍幾張、每張間隔秒數（shell 預設值）</td></tr>
</table>

<h2>6. 照片檔名格式</h2>
<p>gimbal 角度（GR/GP/GY、_nogim、_glim…）已從檔名移除（兩顆相機都固定安裝；photo_log.csv 仍有記錄）。有 VO 的相機（cam1），照片會先用短檔名存檔，VO 算完（約 0.3–0.5 秒後）再改名：</p>
<div class=fn><span class=g>PHOTO_20261209075225_151_cam1_</span><span class=a>25.0430173_121.4729171_49.96m</span><span class=g>_R-3.7_P+3.0_Y254.1</span><span class=v>_VO25.0429984_121.4729388_E3.04m</span>.png</div>
<table>
<tr><th style="width:28%">欄位</th><th>意義</th></tr>
<tr><td>時間、張數、cam1</td><td>拍照時間（年月日時分秒）、第幾張、哪顆相機</td></tr>
<tr><td><span style="color:#1f77b4">緯度_經度_高度m</span></td><td>實際 GPS 位置與相對高度（與舊版相同位置，舊的解析程式仍可讀）</td></tr>
<tr><td>R / P / Y</td><td>Pixhawk 機身 roll / pitch / yaw（羅盤）</td></tr>
<tr><td><span style="color:#d62728"><b>VO緯度_經度</b></span></td><td>VO 估計位置 = 第一張照片的 GPS 位置 + VO 累積移動量（只靠 VO 時，無人機以為自己在哪裡）</td></tr>
<tr><td><span style="color:#d62728"><b>E誤差m</b></span></td><td>VO 位置與這張實際 GPS 的水平距離（公尺）</td></tr>
<tr><td><code>_VOfail</code></td><td>這一步 VO 失敗；VO 位置沿用上一張</td></tr>
<tr><td><code>_VOskip</code></td><td>VO 忙碌，這張未計算</td></tr>
<tr><td><code>_Enogps</code> / <code>_VOnogps</code></td><td>沒有 GPS，無法計算誤差／沒有起點位置</td></tr>
</table>
<div class=note>cam0 沒有校正檔，不做 VO，檔名只到 <code>_Y…</code> 為止。photo_log.csv 記錄的是<b>存檔時的短檔名</b>；最終檔名請看 vo_log.csv 的 <code>file</code> 欄（<code>photo_file</code> 欄為原本的短檔名）。</div>

<h2>7. vo_log.csv 欄位</h2>
<table>
<tr><th style="width:32%">欄位</th><th>意義</th></tr>
<tr><td>shot, cam, file, photo_file, prev_file, dt_s</td><td>張數、相機、最終檔名、存檔時檔名、上一張、間隔秒數</td></tr>
<tr><td>h_m, matches, inliers, vo_ok, reason</td><td>相對高度、配對數、RANSAC 內點數、是否成功、失敗原因</td></tr>
<tr><td>compass_deg, heading_deg</td><td>羅盤 yaw；實際使用的影像航向</td></tr>
<tr><td>anchor_deg, anchor_n, anchor_locked</td><td>起始方向修正值、已取樣張數、是否已鎖定</td></tr>
<tr><td>vo_north_m, vo_east_m, vo_step_m</td><td>這一步的 VO 位移（北、東、長度）</td></tr>
<tr><td>gps_north_m, gps_east_m, gps_step_m, step_err_m</td><td>同一步的 GPS 位移與兩者差距（每步誤差）</td></tr>
<tr><td>vo_cum_north_m, vo_cum_east_m</td><td>VO 累積位置（相對第一張）</td></tr>
<tr><td>vo_cmp_cum_north_m, vo_cmp_cum_east_m</td><td>若用羅盤航向的累積位置（比較用）</td></tr>
<tr><td>gps_cum_north_m, gps_cum_east_m, cum_err_m</td><td>GPS 累積位置；VO 位置誤差（同檔名 E 值）</td></tr>
<tr><td>vo_lat, vo_lon</td><td>VO 估計經緯度（同檔名 VO 值）</td></tr>
<tr><td>fit_scale, fit_rot_deg, proc_ms</td><td>擬合縮放（約 1）、這一步的旋轉角、處理時間（ms）</td></tr>
</table>

<h2 class=pb>8. 做圖程式 plot_vo_route.py</h2>
<p>輸入資料夾，直接從照片檔名讀出實際 GPS 與 VO 位置來畫圖，不需要其他檔案；若同一資料夾有 vo_log.csv，會再標出航向取樣區間與鎖定位置。</p>
<pre>python3 plot_vo_route.py photo_obtained/&lt;資料夾&gt;                    # -> &lt;資料夾&gt;/VO_route_cam1.png
python3 plot_vo_route.py photo_obtained/&lt;資料夾&gt; --label-every 20   # 每 20 張標一次誤差（預設約 15 個標籤）
python3 plot_vo_route.py photo_obtained/&lt;資料夾&gt; --out route.png   # 指定輸出檔名
./run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh plot photo_obtained/&lt;資料夾&gt;   # 同上，透過 shell</pre>
<table>
<tr><th style="width:22%">圖上元素</th><th>說明</th></tr>
<tr><td>灰色粗線 / <span style="color:#d62728"><b>紅色線</b></span></td><td>實際 GPS / VO 演算路線，圖例中附航程</td></tr>
<tr><td>綠圓點、灰菱形、紅方塊</td><td>起點、GPS 終點、VO 終點（附終點誤差）</td></tr>
<tr><td><span style="color:#1f77b4">藍色短線與數字</span></td><td>每隔 N 張，GPS 到 VO 的連線與誤差；起降與懸停時疊在同一點的位置會自動略過</td></tr>
<tr><td><span style="color:#ff7f0e">橘色框</span></td><td>最大誤差的位置與張數</td></tr>
<tr><td>黃色星號 / 黃色區塊</td><td>航向定向鎖定位置 / 取樣區間（需要 vo_log.csv）</td></tr>
<tr><td>黑色 ×</td><td>VO 失敗的照片</td></tr>
<tr><td>右圖</td><td>每張的位置誤差、RMSE 虛線、高度（灰色背景）、右上角摘要</td></tr>
</table>
<p>照片可以直接放在資料夾中（Jetson 的輸出方式），也可以放在 <code>cam1/</code> 子資料夾。Jetson 若沒有中文字型，圖會自動改用英文標示（安裝 <code>sudo apt install fonts-noto-cjk</code> 即可顯示中文）。</p>
<img src="{F_B}"><div class=cap>圖 2　12/09 B 趟重播（photo_obtained/20261209B_imghead_replay）：RMSE {SB['rmse']:.2f} m、最大 {SB['mx']:.2f} m、終點 {SB['end']:.2f} m。</div>
<img src="{F_A}"><div class=cap>圖 3　12/09 A 趟重播（photo_obtained/20261209A_imghead_replay）：RMSE {SA['rmse']:.2f} m、最大 {SA['mx']:.2f} m、終點 {SA['end']:.2f} m。</div>

<h2>9. 重播工具：飛行後在電腦上驗證</h2>
<p>因為 VO 計算放在獨立的 vo_imghead.py，飛完之後可以把照片照即時的順序重跑一次，結果與 Jetson 上相同（GPS 只用來評分）。</p>
<pre># 複製到新資料夾、去掉 gimbal 檔名、產生新檔名與 vo_log.csv（原資料夾不動）
python3 replay_capture_imghead.py photo_obtained/20261209B_result photo_obtained/20261209B_imghead_replay
python3 plot_vo_route.py photo_obtained/20261209B_imghead_replay

# 只評估、不改檔名：比較不同參數
python3 replay_vo_imghead.py photo_obtained/20261209B_result --mount-yaw -5
python3 replay_vo_imghead.py photo_obtained/20261209B_result --anchor-frames 30
python3 replay_vo_imghead.py photo_obtained/20261209B_result --heading compass</pre>

<h2>10. 驗證結果（cam1，全程不用 GPS 修正）</h2>
<table>
<tr><th>飛行</th><th>做法</th><th>RMSE</th><th>最大</th><th>終點</th><th>航向鎖定</th></tr>
<tr><td>A 趟</td><td>舊程式（羅盤航向、安裝 0°），飛行時 Jetson 實際記錄</td><td>7.65 m</td><td>10.4 m</td><td>7.6 m</td><td>—</td></tr>
<tr class=best><td>A 趟</td><td>新程式重播</td><td>{SA['rmse']:.2f} m</td><td>{SA['mx']:.2f} m</td><td>{SA['end']:.2f} m</td><td>#{SA['lock']}</td></tr>
<tr><td>B 趟</td><td>離線最佳（關鍵幀 VO，需事後處理）</td><td>3.49 m</td><td>—</td><td>3.54 m</td><td>—</td></tr>
<tr class=best><td>B 趟</td><td>新程式重播</td><td>{SB['rmse']:.2f} m</td><td>{SB['mx']:.2f} m</td><td>{SB['end']:.2f} m</td><td>#{SB['lock']}</td></tr>
</table>
<p><b>參數敏感度</b>（replay_vo_imghead.py，RMSE；其餘參數為預設）：</p>
<table>
<tr><th>參數</th><th>A 趟</th><th>B 趟</th><th>說明</th></tr>
<tr><td>安裝偏角 0° / −3.8° / <b>−7°</b></td><td>7.0 / 3.7 / <b>1.7</b> m</td><td>5.1 / 2.2 / <b>2.0</b> m</td><td>影響最大，必須量準</td></tr>
<tr><td>定向張數 10 / <b>20</b> / 30</td><td>1.8 / <b>1.7</b> / 1.8 m</td><td>1.6 / <b>2.0</b> / 2.4 m</td><td>影響小，20 張是兩趟的折衷</td></tr>
<tr><td>航向：羅盤（+ −7°） / <b>影像</b></td><td>5.1 / <b>1.7</b> m</td><td>4.6 / <b>2.0</b> m</td><td>影像航向是主要改善來源</td></tr>
</table>
<div class=note>參數敏感度是在最後一版程式之前跑的，與最終數字可能有 ±0.02 m 的差異。兩趟都是同一天、同一場地、同樣的四邊形航線，在其他場地與天候下還需要再驗證。</div>

<h2>11. 限制與注意事項</h2>
<ul>
<li><b>安裝偏角要準：</b>差約 3°，誤差就可能加倍。重新安裝相機後，可用一趟有 GPS 的飛行，以 <code>replay_vo_imghead.py --mount-yaw</code> 試幾個值來決定。</li>
<li><b>起始方向仍依賴羅盤 20 張的平均：</b>若那段時間羅盤剛好有偏差，整條軌跡會一起轉一個固定角度。</li>
<li><b>距離略偏長：</b>VO 航程比 GPS 長約 1–3%，目前沒有做尺度修正；高度誤差會直接影響尺度。</li>
<li><b>誤差會隨時間累積：</b>這是相對定位（dead reckoning），飛越久誤差越大；長時間飛行仍需要定期用絕對定位（例如衛星圖比對）重設位置。</li>
<li><b>地面要平、要有紋理：</b>草地、水面、高低起伏大的地形，比對品質會下降。</li>
<li><b>VO 位置的起點是第一張照片的 GPS：</b>目前主要用於驗證；若要真正當作 GPS2 送給飛控，還需要加上「GPS 失效時以最後一個 GPS 位置重設起點」的邏輯。</li>
</ul>

<h2>12. 第一次實機飛行檢查清單</h2>
<ol>
<li>地面先跑 <code>--shots 20 --no-self-check</code>：確認兩顆相機都有照片、cam1 檔名有 <code>_VO…_E…m</code>、vo_log.csv 有內容。</li>
<li>確認啟動訊息：<code>heading=image  mount yaw: CAM1 -7.0 deg  anchor: 20 steps &gt;= 1 m/s above 10 m</code>。</li>
<li>飛行時以 <code>status</code> 或 <code>tail -f</code> 觀察：起飛後水平飛行約 20 秒內應出現 <code>heading anchor LOCKED</code>。</li>
<li>每張 <code>proc_ms</code> 應約 300–400 ms；結束摘要中 <code>skipped (VO busy)</code> 應為 0。</li>
<li>落地後執行 <code>plot</code>，檢查路線圖與誤差；若整條紅線呈一致的旋轉偏差，再檢查安裝偏角。</li>
</ol>
</body></html>"""

hp = os.path.join(HERE, "影像航向VO程式說明.html")
open(hp, "w", encoding="utf-8").write(html)
out = os.path.join(ROOT, "影像航向VO程式說明.pdf")
tmp = os.path.join(os.environ.get("TEMP", HERE), "imghead_doc_tmp.pdf")
edge = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
subprocess.run([edge, "--headless", "--disable-gpu", "--user-data-dir=" + os.path.join(os.environ.get("TEMP", HERE), "edge_pdf_profile"),
                "--no-pdf-header-footer", f"--print-to-pdf={tmp}", "file:///" + hp.replace("\\", "/")], check=True, timeout=120)
for i in range(20):
    try:
        shutil.copyfile(tmp, out); break
    except OSError:
        time.sleep(0.5)
print("A", {k: (round(v, 2) if isinstance(v, float) else v) for k, v in SA.items()})
print("B", {k: (round(v, 2) if isinstance(v, float) else v) for k, v in SB.items()})
print("->", out)
