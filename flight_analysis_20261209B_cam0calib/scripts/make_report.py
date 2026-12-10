import os
OUT=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
H='''<!doctype html><html lang="zh-Hant"><meta charset="utf-8"><title>CAM0 軌跡重新分析 20261209B</title><style>
@page{size:A4;margin:16mm}body{font-family:"Noto Sans CJK TC","Noto Serif CJK TC",sans-serif;font-size:11pt;line-height:1.6;color:#1b1b1b}
h1{font-size:19pt;margin:0 0 2mm}h2{font-size:14pt;margin:7mm 0 2mm;break-after:avoid}table{border-collapse:collapse;width:100%;break-inside:avoid;margin:2mm 0}th,td{border-bottom:1px solid #bbb;padding:1.5mm 2mm;text-align:left}th{background:#f0f3f7}td.b,tr.b td{font-weight:bold}img{max-width:100%;max-height:150mm;display:block;margin:2mm auto;break-inside:avoid}.s{color:#555;font-size:9.5pt}</style>
<h1>CAM0 軌跡重新分析：2026-12-09 第 B 趟</h1><p class="s">使用 2026-12-10 的 CAM0 魚眼校正（calib_cam0.json）。分析日期 2026-12-10。</p>
<p><b>結論：CAM0 航跡與 GPS 的平均誤差（RMSE）從 5.13 m 降到 2.21 m，終點誤差從 6.57 m 降到 1.33 m。</b>改善來自兩項一起使用：新的魚眼校正，以及把逐張配對改為關鍵幀 VO。只換校正、沿用原本的逐張配對，幾乎沒有改善（5.06 m）。</p>
<img src="fig1_cam0_tracks_zh.png">
<h2>1. 新舊結果</h2>
<table><tr><th>CAM0 方法</th><th>RMSE</th><th>最大</th><th>終點</th><th>每步誤差</th></tr>
<tr><td>原報告最佳（逐張配對 H，未校正）</td><td>5.13 m</td><td>8.63 m</td><td>6.57 m（2.3%）</td><td>0.49 m</td></tr>
<tr><td>校正＋逐張配對 H</td><td>5.06 m</td><td>9.64 m</td><td>7.12 m（2.5%）</td><td>0.54 m</td></tr>
<tr><td>校正＋關鍵幀（只看最近 30 張）</td><td>3.36 m</td><td>5.25 m</td><td>5.18 m（1.8%）</td><td>0.31 m</td></tr>
<tr class="b"><td>校正＋關鍵幀＋回訪修正</td><td>2.21 m</td><td>4.73 m</td><td>1.33 m（0.5%）</td><td>0.63 m</td></tr></table>
<p class="s">總航程 282.7 m。終點百分比以總航程計。原報告同一方法記為 5.14 m，差異只是計算捨入。參考：原報告另一份 CAM1 關鍵幀結果約 3.4～3.5 m（只看最近 30 張）。</p>
<img src="fig2_cam0_error_zh.png">
<p>回訪修正的意思是：飛回先前拍過的地面時，與舊照片比對，把累積的漂移拉回來。拉回時位置會小跳一下，所以每步誤差變大（0.31 → 0.63 m），整體位置則更準。</p>
<h2>2. 改善有多少來自校正？</h2>
<p>方法相同、只換鏡頭參數（f 610 px、中心在影像正中央 → 校正值 f 約 603 px、實際光軸中心）：</p>
<table><tr><th>RMSE</th><th>未校正</th><th>校正後</th></tr><tr><td>逐張配對 H</td><td>5.13 m</td><td>5.06 m</td></tr><tr><td>關鍵幀</td><td>4.52 m</td><td>3.36 m</td></tr><tr><td>關鍵幀＋回訪修正</td><td>2.83 m</td><td>2.21 m</td></tr></table>
<p>爬升段推得的鏡頭安裝傾角也從 +10.3°／−5.0° 降為 +4.8°／−3.2°。原報告推測過大的傾角來自鏡頭模型，這次證實大約一半確實是；剩下約 5° 較可能是實際安裝傾斜。</p>
<h2>3. 方法</h2>
<ul><li><b>沒有用 GPS 修正軌跡。</b>GPS 只用來：以第 1 段直線（shot 72–112）決定整條軌跡的旋轉方向，和計算誤差。這與原報告相同。</li>
<li>使用的資料：CAM0 照片 233 張、Pixhawk 相對高度與 roll／pitch。起飛時定方向，之後航向由影像計算，不看羅盤。</li>
<li>鏡頭傾角由垂直爬升段求得，不使用 GPS。特徵點只取離光軸 66° 以內（校正照片涵蓋的範圍），起落架遮罩沿用原報告。</li>
<li>233 張中有 7 張未計算，都在起飛前或落地後。</li></ul>
<h2>4. 各航段</h2>
<table><tr><th>航段 (shot)</th><th>原報告 H</th><th>校正＋關鍵幀＋回訪修正</th></tr>
<tr><td>1（72–112）</td><td>×1.00／−0.1°</td><td>×1.00／+1.0°</td></tr><tr><td>2（112–152）</td><td>×0.97／+2.2°</td><td>×0.96／+2.7°</td></tr><tr><td>3（152–183）</td><td>×0.95／−4.6°</td><td>×0.96／+1.0°</td></tr><tr><td>4（183–204）</td><td>×1.00／+0.4°</td><td>×0.95／+1.1°</td></tr><tr><td>5（204–238）</td><td>×0.94／−1.6°</td><td>×0.96／−1.7°</td></tr></table>
<p class="s">每格為 VO 長度比例／方向誤差（逆時針為正，正負號與原報告相反）。</p>
<h2>5. 用另一趟飛行驗證</h2>
<p>姿態權重由同一天的 A 趟選定，再套到 B 趟。A 趟結果：CAM0 RMSE 6.57 m（未校正逐張 H）→ <b>0.98 m</b>（本方法；不加回訪修正為 0.90 m）。兩趟都明顯改善，不是只對 B 趟有效。</p>
<h2>6. 限制</h2>
<ul><li>VO 長度仍比 GPS 短約 4～5%（第 2–5 段），是目前最大的剩餘誤差，原因尚未確認。</li>
<li>對安裝傾角敏感：B 趟若不修正傾角，RMSE 反而是 1.93 m，但 A 趟會變差為 3.12 m，因此沒有採用。</li>
<li>B 趟結果在挑選方法時也看過，所以 2.21 m 可能略為樂觀。</li>
<li>GPS 本身也有誤差（一般 GPS 約 1～2 m），再往下的差距不易判斷。</li>
<li>這是飛行後的離線計算，每張約 0.8～0.9 秒（當時多個程式同時執行）；上機即時使用前需再測速度。</li></ul>
<h2>7. 建議</h2>
<ol><li>CAM0 改用校正＋關鍵幀＋回訪修正。</li><li>下次起飛維持垂直爬升到 50 m，供程式求鏡頭傾角；或把 CAM0 鎖正後固定。</li><li>查明 4～5% 的長度偏短，例如比對相對高度與實際地形高度。</li></ol></html>'''
open(f"{OUT}/report_cam0_20261209B_zh.html","w",encoding="utf-8").write(H)
