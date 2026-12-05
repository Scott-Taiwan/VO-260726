"""關鍵幀 VO 概念問答整理（繁體中文）：從「是否採用關鍵幀」的討論開始。
kf_*.pkl + traj.pkl + fig6/fig7 -> ../關鍵幀VO_概念問答_20261205A.pdf（Edge 列印）。"""
import os, io, re, base64, pickle, subprocess
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
plt.rcParams.update({"font.family": ["Microsoft JhengHei", "DejaVu Sans"], "axes.unicode_minus": False, "font.size": 10})
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb")); S = {s["variant"]: s for s in T["summ"]}
K = {t: pickle.load(open(os.path.join(HERE, f"kf_{t}.pkl"), "rb"))["summ"] for t in
     ("cam1", "cam1_f1137", "cam1_f1137_noloop", "cam0_f610", "cam0_f610_att_s1", "cam0_f610_tilt", "cam0_f610_pp", "cam0_f610_pp_noloop")}
a1, c1, b1, b0, a0 = S["A_cam1"], S["C_cam1"], S["B_cam1"], S["B_cam0"], S["A_cam0"]
k1, k0 = K["cam1_f1137"], K["cam0_f610_pp_noloop"]; PP = k0["pp_px"]


def b64(png):
    return "data:image/png;base64," + base64.b64encode(png).decode()


def img(name):
    return b64(open(os.path.join(OUT, name), "rb").read())


# 示意圖：平移 vs 傾斜在畫面上造成的移動（針孔相機看平地，cam1 視野 f 1137 px）
f = 1137.0; xs = np.linspace(-600, 600, 9); ys = np.linspace(-330, 330, 5); X, Y = np.meshgrid(xs, ys)
x, y = X / f, Y / f; d = np.radians(3.0)
fig, axs = plt.subplots(1, 2, figsize=(11, 3.4))
for ax, (u, v, ttl) in zip(axs, ((np.full_like(x, d) * f, np.zeros_like(y), "平移：每個點移動量相同"),
                                 (d * (1 + x ** 2) * f, d * x * y * f, "傾斜 3°：越靠邊緣移動越多，且會扭成梯形"))):
    ax.quiver(X, Y, u, -v, angles="xy", scale_units="xy", scale=0.25, color="#1F3A5F", width=0.004)
    ax.set_xlim(-700, 860); ax.set_ylim(-400, 400); ax.set_aspect("equal"); ax.set_title(ttl, fontweight="bold")
    ax.set_xlabel("畫面 x (px)"); ax.set_ylabel("畫面 y (px)"); ax.grid(alpha=0.3)
fig.tight_layout(); buf = io.BytesIO(); fig.savefig(buf, dpi=150, format="png", bbox_inches="tight"); plt.close(fig)
FIG_TILT = b64(buf.getvalue())

html = f"""<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><title>關鍵幀 VO 概念問答</title>
<style>
@page {{ size: A4; margin: 15mm; }}
body {{ font-family: 'Microsoft JhengHei', 'Segoe UI', sans-serif; font-size: 10pt; color: #222; line-height: 1.55; }}
h1 {{ font-size: 18pt; color: #1F3A5F; margin: 0 0 2px 0; }}
h2 {{ page-break-after: avoid; font-size: 12pt; color: #1F3A5F; border-bottom: 2px solid #1F3A5F; padding-bottom: 2px; margin: 16px 0 6px 0; }}
.q {{ color: #8a2a2a; font-weight: 700; }}
.sub {{ color: #555; margin-bottom: 8px; }}
table {{ page-break-inside: avoid; border-collapse: collapse; width: 100%; font-size: 9pt; margin: 4px 0 6px 0; }}
th {{ background: #1F3A5F; color: white; padding: 4px 5px; text-align: left; font-weight: 600; }}
td {{ border-bottom: 1px solid #ddd; padding: 3px 5px; }}
tr.best td {{ background: #E2F0D9; font-weight: 600; }}
.box {{ background: #F3F6FA; border-left: 4px solid #1F3A5F; padding: 6px 10px; margin: 6px 0; }}
.note {{ background: #FFF8E1; border-left: 4px solid #E0A800; padding: 5px 10px; margin: 6px 0; font-size: 9.5pt; }}
img {{ page-break-inside: avoid; width: 100%; margin: 4px 0 0 0; }}
.cap {{ font-size: 8.5pt; color: #555; margin: 0 0 8px 0; }}
ul, ol {{ margin: 3px 0; padding-left: 20px; }} li {{ margin: 3px 0; }}
code {{ font-family: Consolas, monospace; font-size: 9pt; background: #f2f2f2; padding: 0 3px; }}
th code {{ background: transparent; color: white; }}
.pb {{ page-break-before: always; }}
pre {{ page-break-inside: avoid; font-family: Consolas, 'Microsoft JhengHei', monospace; font-size: 8.3pt; background: #f4f4f4; border: 1px solid #ddd; padding: 5px 7px; margin: 4px 0; white-space: pre-wrap; }}
</style></head><body>
<h1>關鍵幀 VO 概念問答整理</h1>
<div class=sub>2026-12-05 第 A 趟飛行分析的後續討論・cam0 166° 魚眼（固定安裝）／cam1 77°（雲台）・高度 50 m</div>

<div class=box><b>重點速記</b>
<ul>
<li><b>逐張配對（方法 A/B/C）</b>：第 k 張只和第 k+1 張比，位移一步一步加總。<b>關鍵幀</b>：每張都對「地面地圖」直接定位，誤差不會逐張累加。</li>
<li>cam1：關鍵幀 RMSE <b>{k1['rmse_m']} m</b>（方法 A {a1['rmse_m']} m），每步誤差 {a1['step_err_rms_m']} → {k1['step_err_rms_m']} m，路徑由鋸齒變平滑。</li>
<li>cam0：關鍵幀＋魚眼模型＋Pixhawk 姿態先驗＋主點修正後 RMSE <b>{k0['rmse_m']} m</b>（方法 B {b0['rmse_m']} m）。原本約 7 m 的偏移來自<b>主點偏移</b>約 ({PP[0]:.0f}, {PP[1]:.0f}) px。</li>
<li>cam1 路徑跳動的根源是<b>雲台每張約 2–3° 的實際指向晃動</b>：它沒有被任何記錄值反映出來，只能靠關鍵幀從影像的透視變形辨認。</li>
<li><b>總結（Q10）</b>：不裝雲台、直接用飛控傾角，路徑就<b>平滑</b>；再加上正確的鏡頭校正（焦距、主點）與關鍵幀定位，位置才會<b>準</b>。</li>
<li><b>下一步（Q11）</b>：用棋盤格（建議 ChArUco）做鏡頭校正，確認 cam0 的焦距、主點與畸變；校正程式 <code>camera_calib.py</code> 的用法見 Q12。</li>
</ul></div>

<h2>Q1　這次分析有採用關鍵幀嗎？</h2>
<p class=q>問：請問你有採用關鍵幀的作法嗎？</p>
<p>原本的三種方法（A 純影像、B ＋機身姿態、C ＋機身＋雲台）<b>都沒有</b>採用：第 k 張只和第 k+1 張配對，再把 218 步的位移一步步加總。
專案裡已有關鍵幀程式 <code>kf_vo.py</code>（11/29 用過：cam1 逐張 RMSE 14.6 m → 關鍵幀 6.6 m），做法是：</p>
<ul>
<li>約每 10 張存一張關鍵幀；新照片和<b>最多 3 張</b>地面重疊的關鍵幀配對，而不只是和上一張比。</li>
<li>優先比對<b>最舊</b>的關鍵幀。飛回曾經拍過的地面時，會直接對齊到舊關鍵幀，等於自動做<b>迴路閉合</b>，消除累積誤差。</li>
<li>加上「鏡頭應接近朝下」的<b>傾斜先驗</b>（σ 8°），窄角的 cam1 才穩定。</li>
</ul>

<h2>Q2　cam1 用關鍵幀的結果</h2>
<table>
<tr><th>cam1 方法</th><th>每步誤差 (m)</th><th>RMSE (m)</th><th>巡航段 RMSE (m)</th><th>最大 (m)</th><th>終點 (m)</th></tr>
<tr><td>A 純影像（逐張）</td><td>{a1['step_err_rms_m']}</td><td>{a1['rmse_m']}</td><td>3.02</td><td>{a1['max_m']}</td><td>{a1['end_m']}</td></tr>
<tr><td>C ＋機身＋雲台（逐張）</td><td>{c1['step_err_rms_m']}</td><td>{c1['rmse_m']}</td><td>3.65</td><td>{c1['max_m']}</td><td>{c1['end_m']}</td></tr>
<tr><td>關鍵幀 f 1211 px（11/29 焦距）</td><td>{K['cam1']['step_err_rms_m']}</td><td>{K['cam1']['rmse_m']}</td><td>{K['cam1']['cruise_rmse_m']}</td><td>{K['cam1']['max_m']}</td><td>{K['cam1']['end_m']}</td></tr>
<tr class=best><td>關鍵幀 f 1137 px（第 1 段校正）</td><td>{k1['step_err_rms_m']}</td><td>{k1['rmse_m']}</td><td>{k1['cruise_rmse_m']}</td><td>{k1['max_m']}</td><td>{k1['end_m']}</td></tr>
<tr><td>關鍵幀 f 1137 px，關閉迴路閉合</td><td>{K['cam1_f1137_noloop']['step_err_rms_m']}</td><td>{K['cam1_f1137_noloop']['rmse_m']}</td><td>{K['cam1_f1137_noloop']['cruise_rmse_m']}</td><td>{K['cam1_f1137_noloop']['max_m']}</td><td>{K['cam1_f1137_noloop']['end_m']}</td></tr>
</table>
<ul>
<li>四段巡航航段誤差 1.2–2.1 m（方法 A 2.9–3.2 m）；每步雜訊降到約 1.1 m。</li>
<li><b>關鍵幀需要自己的焦距校正</b>：用 1211 px 會長約 6%，改用第 1 段推得的 1137 px 才準。11/29 也偏好較短焦距（約 1170 px）。</li>
<li>迴路閉合效果有限（RMSE {K['cam1_f1137_noloop']['rmse_m']} → {k1['rmse_m']} m）；懸停＋下降段關鍵幀略差於 A，所以終點誤差仍以 A 最小。</li>
</ul>
<img src="{img('fig6_kf_cam1_zh.png')}"><div class=cap>圖 1　cam1：關鍵幀與逐張配對比較（淡紅底 = 參考舊關鍵幀的迴路閉合區間）。</div>

<div class=pb></div><h2>Q3　把關鍵幀移植到 cam0 魚眼</h2>
<p>需要三項改動（<code>kf_vo.py</code> 新增選用參數，cam1 的結果完全不變）：</p>
<ol>
<li><b>等距離魚眼投影</b>（r = f·θ，f 610 px）：只用光軸 55° 以內的點並遮蔽起落架。誤差與 RANSAC 門檻在魚眼像素空間計算。</li>
<li><b>傾斜先驗改用 Pixhawk roll/pitch</b>（σ 1°）：cam0 隨機身傾斜。沿用 cam1 的「垂直向下」先驗時 RMSE {K['cam0_f610']['rmse_m']} m；
完全不給姿態時，爬升中傾角一路跑到 30° 以上，最後失敗。</li>
<li><b>主點偏移校正</b>：假設「垂直爬升時沒有水平移動」，用爬升段（7 → 50 m）求出讓 VO 水平漂移歸零的主點偏移 ({PP[0]:.0f}, {PP[1]:.0f}) px，<b>不用 GPS</b>。</li>
</ol>
<table>
<tr><th>cam0 方法（f 610 px）</th><th>每步誤差 (m)</th><th>RMSE (m)</th><th>最大 (m)</th><th>終點 (m)</th></tr>
<tr><td>B ＋機身姿態（逐張）</td><td>{b0['step_err_rms_m']}</td><td>{b0['rmse_m']}</td><td>{b0['max_m']}</td><td>{b0['end_m']}</td></tr>
<tr><td>關鍵幀，先驗 = 垂直向下</td><td>{K['cam0_f610']['step_err_rms_m']}</td><td>{K['cam0_f610']['rmse_m']}</td><td>{K['cam0_f610']['max_m']}</td><td>{K['cam0_f610']['end_m']}</td></tr>
<tr><td>關鍵幀，先驗 = Pixhawk 姿態</td><td>{K['cam0_f610_att_s1']['step_err_rms_m']}</td><td>{K['cam0_f610_att_s1']['rmse_m']}</td><td>{K['cam0_f610_att_s1']['max_m']}</td><td>{K['cam0_f610_att_s1']['end_m']}</td></tr>
<tr><td>　＋ 安裝傾角 9.5°（爬升校正）</td><td>{K['cam0_f610_tilt']['step_err_rms_m']}</td><td>{K['cam0_f610_tilt']['rmse_m']}</td><td>{K['cam0_f610_tilt']['max_m']}</td><td>{K['cam0_f610_tilt']['end_m']}</td></tr>
<tr><td>　＋ 主點偏移（爬升校正）</td><td>{K['cam0_f610_pp']['step_err_rms_m']}</td><td>{K['cam0_f610_pp']['rmse_m']}</td><td>{K['cam0_f610_pp']['max_m']}</td><td>{K['cam0_f610_pp']['end_m']}</td></tr>
<tr class=best><td>　＋ 主點偏移，關閉迴路閉合</td><td>{k0['step_err_rms_m']}</td><td>{k0['rmse_m']}</td><td>{k0['max_m']}</td><td>{k0['end_m']}</td></tr>
</table>
<ul>
<li><b>為什麼選主點偏移而不是安裝傾角</b>：兩者都能消除爬升漂移，但安裝傾角讓側飛、倒飛航段出現約 −4° 方向誤差；主點偏移則四段方向都在 ±1.1° 以內。
偏移主要在垂直方向，我推測是 IMX219 的 1280×720 模式裁切區域沒有對準鏡頭光軸（<b>待棋盤格校正確認</b>）。</li>
<li><b>cam0 不適合開迴路閉合</b>：魚眼在 50 m 高度覆蓋約 70 m，整趟都會參考到爬升時精度較差的舊關鍵幀。</li>
</ul>
<img src="{img('fig7_kf_cam0_zh.png')}"><div class=cap>圖 2　cam0：關鍵幀與方法 B。方塊 = 巡航開始（shot 75）時的位置，未修正主點時偏移在爬升中就已產生。</div>

<div class=pb></div><h2>Q4　關鍵幀是找前面六張圖來比對嗎？固定六張嗎？</h2>
<p><b>不是前面六張，也不固定。</b>分三層：</p>
<ol>
<li><b>存</b>：每 10 張成功的照片存一張關鍵幀（<code>kf_every=10</code>），內容是特徵點和它們在地面上的座標。舊的不會丟掉。</li>
<li><b>候選</b>：從所有關鍵幀中挑「地面覆蓋範圍和目前預測位置重疊」且高度比在 0.55–1.8 的，<b>由最舊的開始</b>，最多 6 張（<code>max_tries=6</code>），
再附加<b>前一張照片</b>。這些候選彼此至少間隔 10 張，也可能是 100 多張以前的。</li>
<li><b>採用</b>：依序比對，成功（≥12 個 RANSAC 內點且分布面積夠大）就採用，湊滿 <b>3 張</b>（<code>max_refs=3</code>）即停止。實際每張用 1–3 張參考。</li>
</ol>
<table>
<tr><th>執行</th><th>用 1 張</th><th>用 2 張</th><th>用 3 張</th><th>最舊參考相隔（中位數／最大）</th></tr>
<tr><td>cam1 f 1137</td><td>23</td><td>96</td><td>90</td><td>10 / 178 張</td></tr>
<tr><td>cam0 主點修正</td><td>23</td><td>30</td><td>156</td><td>29 / 178 張</td></tr>
<tr><td>cam0 主點修正，無迴路閉合</td><td>23</td><td>38</td><td>148</td><td>22 / 30 張</td></tr>
</table>
<div class=note>注意：關鍵幀只增不減，每次都從最舊的掃起。長航程在 Jetson 上可能變慢，需加數量上限或空間索引。</div>

<h2>Q5　什麼是 RANSAC？</h2>
<p><b>RANSAC</b>（RANdom SAmple Consensus，隨機抽樣一致）是在大量錯誤資料中仍能估出正確模型的方法。SIFT 配對後常有 30–70% 是錯配
（草地、重複紋理、影子），直接全部拿來算會被拉歪。</p>
<ol>
<li>隨機抽最少的點（相似轉換 2 組、單應矩陣 4 組），算出一個候選模型；</li>
<li>把所有配對套用此模型，誤差小於門檻（例如 4 px）的算<b>內點</b>；</li>
<li>重複幾百到幾千次，保留內點最多的模型，最後只用內點精算。</li>
</ol>
<p>原理：抽到全是正確配對時會有一大群支持者；錯配彼此不一致，湊不出大群。
本專案中：逐張方法用 <code>cv2.estimateAffinePartial2D</code>（相似轉換），關鍵幀用 <code>cv2.findHomography</code>（同一地平面）篩錯配；
<code>MIN_INLIERS</code> 不足判 FAIL，<code>MIN_INLIER_RATIO</code> 過低標 LOW-CONFIDENCE。
弱點：重複紋理可能形成「一致但錯誤」的大群；門檻太嚴會丟掉好點、太鬆會收進錯配（魚眼邊緣尤其要在魚眼像素空間判斷）。</p>

<h2>Q6　找到關鍵幀後，現在的座標是怎麼算出來的？</h2>
<p class=q>問：是不是把現在的無人機位置投影到最遠的關鍵幀上，利用該張的座標來算現在的座標？</p>
<p>方向接近，但實際是<b>用關鍵幀上已知的地面點座標，反推現在相機的位置</b>（相機後方交會，類似 PnP），而且 1–3 張參考的點<b>合併一起解</b>。</p>
<ol>
<li><b>存關鍵幀時</b>：每個特徵點的光線依當時的相機姿態與高度投影到地面，得到世界座標 (X, Y)。每張關鍵幀就是一小塊地面地圖。</li>
<li><b>現在這張</b>：與參考配對後得到「已知地面點 (X, Y) ↔ 現在照片上的像素」幾百組對應。</li>
<li><b>求解</b>：未知數是相機 3 軸旋轉＋水平位置 (x, y) 共 5 個，高度直接用 Pixhawk 相對高度。調整這 5 個值，讓所有地面點投影回照片的位置和實際像素的差最小（soft-L1 穩健最小平方）。</li>
</ol>
<p><b>和逐張的差別</b>：逐張是「上一張位置＋這一步位移」，每步誤差累加；關鍵幀是直接在地圖座標中定位，誤差只繼承參考關鍵幀本身的誤差。
參考到很舊的關鍵幀時，累積誤差被拉回來，就是迴路閉合；但若舊關鍵幀本身不準（cam0 爬升時的關鍵幀），誤差也會被帶進來。</p>
<div class=note>補充：候選的挑選是「地面有重疊（距離要<b>近</b>）的關鍵幀中，時間上<b>最舊</b>的優先」，不是「最遠的」。</div>

<div class=pb></div><h2>Q7　為什麼 cam1 用關鍵幀的路徑平滑，方法 A 卻左右跳動？</h2>
<p><b>根源：cam1 每張照片的實際指向會晃動約 2–3°</b>（雲台造成，記錄的雲台角度看不出來）。</p>
<ul>
<li><b>方法 A</b>：假設鏡頭永遠垂直，用只有 4 個自由度（平面旋轉、縮放、x/y 平移）的相似轉換，<b>沒有傾斜參數</b>。
傾斜 Δθ 就被當成平移 h·tan Δθ；50 m 高度 3° ≈ 2.6 m。鏡頭左晃右晃，航跡就鋸齒狀跳動。</li>
<li><b>關鍵幀</b>：
<ol>
<li>解完整的 3 軸旋轉＋位置，用透視投影，能把晃動歸給「旋轉」而不是「位置」（原理見 Q8）；</li>
<li>每張直接對同一張地圖定位，不是逐張相減，相鄰結果自然連貫；</li>
<li>2–3 張參考、幾百個點一起解，雜訊被平均；</li>
<li>傾斜先驗在難以分辨時讓解偏向接近垂直。</li>
</ol></li>
</ul>
<table>
<tr><th>本次巡航段數據</th><th>數值</th></tr>
<tr><td>關鍵幀估出的 cam1 傾角</td><td>中位數 2.6°，相鄰兩張變化 RMS 1.8°</td></tr>
<tr><td>方法 A 每步誤差</td><td>2.56 m，等於 50 m 高度下約 2.9° 的角度</td></tr>
<tr><td>關鍵幀每步誤差</td><td>1.06 m</td></tr>
</table>
<p>A 的跳動雖大但會互相抵消、不太累積，所以 A 的終點誤差反而最小；關鍵幀改善的是<b>每一張當下的位置精度</b>。</p>

<h2>Q8　關鍵幀真的能看出傾角是晃動，而不把它當作位移嗎？</h2>
<p><b>可以，但只能部分分辨，而且有條件。</b>針孔相機看平地，以正規化座標 x = 像素偏移／f：</p>
<ul>
<li><b>平移 t</b>：每點移動 t／h，整片等量；</li>
<li><b>傾斜 δ</b>：每點移動約 δ·(1 + x²)，另有 δ·x·y 側向分量，中心移得少、邊緣移得多，還會扭成梯形。</li>
</ul>
<img src="{FIG_TILT}"><div class=cap>圖 3　cam1 畫面上，平移與 3° 傾斜造成的特徵點移動（中心幾乎相同，邊緣不同）。</div>
<p>cam1（f 1137 px）的 3° 傾斜在中心移動約 60 px，與平移相同；到水平邊緣兩者相差約 <b>19 px</b>，而配對精度約 1 px，量得出來。
本次方法 A 的每步誤差相當於 2.9° 晃動，關鍵幀降到約 1.2°：<b>大部分分開了，但沒有完全分開</b>。分辨能力取決於：</p>
<ol>
<li><b>視野寬度</b>：x² 項在窄鏡頭上很小，難以區分。所以程式預設加傾斜先驗。</li>
<li><b>特徵點分布到畫面邊緣</b>：點都集中在中心時分不出來。</li>
<li><b>鏡頭模型準確</b>：未校正的徑向畸變也是 x² 形式，會和傾斜混淆（cam1 目前無畸變係數；cam0 的主點偏移也是同類問題）。</li>
<li><b>地面平坦</b>、<b>高度準確</b>。</li>
</ol>
<div class=note>反例：cam0 魚眼視野雖寬，但不給姿態先驗時傾角在爬升中跑到 30° 以上而失敗。實務上最穩的是「影像分辨＋外部真實傾角（IMU 或可信的雲台實際角度）」並用。</div>

<div class=pb></div><h2>Q9　方法 B 已經納入機身傾角，為什麼路徑還是跳動？</h2>
<p>要看是哪顆鏡頭：</p>
<table>
<tr><th>鏡頭</th><th>A 每步誤差</th><th>B 每步誤差</th><th>C 每步誤差</th></tr>
<tr><td>cam0（固定安裝）</td><td>{a0['step_err_rms_m']} m</td><td><b>{b0['step_err_rms_m']} m</b>（平滑）</td><td>—</td></tr>
<tr><td>cam1（雲台）</td><td>{a1['step_err_rms_m']} m</td><td><b>{b1['step_err_rms_m']} m</b>（更跳）</td><td>{c1['step_err_rms_m']} m</td></tr>
</table>
<ul>
<li><b>cam0 的 B 平滑</b>：鏡頭鎖在機身上，Pixhawk 的 roll/pitch 就是鏡頭的實際傾角，扣掉後傾斜不再被誤當位移。</li>
<li><b>cam1 的 B 更跳</b>：
<ol>
<li>雲台已把機身傾斜抵消，鏡頭實際接近水平，B 卻套用機身傾角（roll 約 1.9°、pitch 約 2.6° RMS），反而加入假的傾斜；</li>
<li>真正的 2–3° 晃動來自雲台本身，不在機身姿態裡，也不在雲台回報值裡（回報的雲台 roll 剛好等於負的機身 roll，看起來是補償指令而非實際指向）。</li>
</ol></li>
<li><b>C 也救不回來</b>：加上雲台回報角後與機身傾斜互相抵消，大致回到「假設垂直」，所以 C 接近 A，但真正的晃動仍在。</li>
</ul>
<div class=box><b>結論</b>：方法 B 有沒有效，取決於<b>輸入的傾角是不是鏡頭真正的傾角</b>。
cam0 的機身姿態就是鏡頭姿態，有效；cam1 沒有任何記錄值能反映真正的晃動，只能靠關鍵幀從影像辨認。
若想讓 cam1 也用 B，可檢查雲台振盪，或改為固定安裝。</div>

<div class=pb></div><h2>Q10　總結：不裝雲台，直接用飛控傾角就能得到平滑路徑嗎？</h2>
<p class=q>問：結論是不是「無人機拍照時會傾斜，機身傾角可從飛控取得；不安裝雲台，直接用傾角排除傾斜造成的投影，就能得到平滑的路徑」？</p>
<p><b>大致是這樣</b>，但要補兩點：<b>平滑不等於準確</b>，而且結論是有條件的。</p>
<p><b>正確的部分</b>：cam0 鎖在機身上，鏡頭傾角就是機身傾角，可以直接從 Pixhawk 取得。扣掉傾角造成的投影偏移後，路徑就平滑了。</p>
<table>
<tr><th>cam0（固定安裝）</th><th>每步誤差</th></tr>
<tr><td>方法 A（不扣傾角）</td><td>{a0['step_err_rms_m']} m</td></tr>
<tr><td>方法 B（扣 Pixhawk 傾角）</td><td>{b0['step_err_rms_m']} m</td></tr>
<tr class=best><td>關鍵幀＋姿態先驗</td><td>{k0['step_err_rms_m']} m</td></tr>
</table>
<p>反而是有雲台的 cam1 比較跳（方法 A 每步 {a1['step_err_rms_m']} m），因為雲台每張約 2–3° 的晃動沒有任何記錄值可以扣除。
所以在這次的系統中，<b>「固定安裝＋飛控傾角」比雲台更好</b>。</p>
<p><b>補充一：平滑不等於準確。</b>cam0 方法 B 雖然平滑，RMSE 仍有 {b0['rmse_m']} m。要讓位置也準，還需要：</p>
<ol>
<li><b>鏡頭參數要對</b>：焦距（705 → 610 px）與<b>主點</b>（偏移約 ({PP[0]:.0f}, {PP[1]:.0f}) px）。主點錯了，扣傾角時就會扣錯，爬升時就偏了約 7 m。</li>
<li><b>用關鍵幀而不是逐張相加</b>：直接對地面地圖定位，誤差不會一步步累積。</li>
<li><b>航向不要只靠羅盤</b>：方法 B 用羅盤航向，飛行中偏了約 4–6°；關鍵幀的航向來自影像。</li>
</ol>
<p>以上都做到後，cam0 才達到 RMSE <b>{k0['rmse_m']} m</b>，與 cam1 關鍵幀（{k1['rmse_m']} m）相當。</p>
<p><b>補充二：成立的前提。</b></p>
<ul>
<li>傾角要和拍照時間對齊（拍照程式已對齊到拍攝時間，本次良好）。</li>
<li>鏡頭在機身上的安裝方向要知道（本次的安裝偏航角用第 1 段航段擬合）。</li>
<li>目前只驗證了一趟：50 m 高、地面平坦、航向固定不轉。主點偏移也只用這趟的爬升段估出，還需要棋盤格校正和下一趟飛行確認。</li>
</ul>
<div class=box><b>一句話總結</b>：不裝雲台、直接用飛控傾角，可以得到<b>平滑</b>的路徑；再加上正確的鏡頭校正（焦距、主點）和關鍵幀定位，位置才會<b>準</b>。</div>

<div class=pb></div><h2>Q11　棋盤格校正的做法是什麼？需要哪些材料？</h2>
<p>用一張<b>已知尺寸的平面圖案</b>從多個角度拍照，由 OpenCV 反推鏡頭的<b>內部參數</b>：焦距 fx/fy、主點 cx/cy、畸變係數。
本次 cam0 的焦距與主點問題，就是要靠它確認。</p>
<p><b>材料</b></p>
<table>
<tr><th>項目</th><th>建議</th></tr>
<tr><td>標定板</td><td><b>ChArUco 板</b>（棋盤格＋ArUco 碼），魚眼特別建議用它：板子只有一部分在畫面內也能偵測，容易取得邊緣資料。
普通棋盤格也可以（例如內角點 9×6、方格 25–30 mm）。</td></tr>
<tr><td>列印</td><td>A3 以上<b>霧面紙</b>（避免反光），列印時關閉「縮放以符合頁面」。</td></tr>
<tr><td>背板</td><td>貼在<b>完全平整的硬板</b>上（壓克力、鋁板、厚珍珠板）；板子彎曲會直接造成誤差。</td></tr>
<tr><td>量具</td><td>游標卡尺量實際方格邊長，填入程式。</td></tr>
<tr><td>光線</td><td>均勻的室內光或陰天戶外，不要有強烈反光或陰影。</td></tr>
<tr><td>相機</td><td>Jetson 上的 cam0、cam1，使用<b>與拍照程式完全相同的設定</b>。</td></tr>
<tr><td>腳架（選用）</td><td>固定相機、移動板子，比較容易拍得穩。</td></tr>
</table>
<p><b>步驟</b></p>
<ol>
<li><b>固定相機設定（最重要）</b>：解析度與感光元件模式要和飛行時一樣（1280×720，同一個 GStreamer pipeline／sensor-mode）。
主點偏移很可能來自這個模式的裁切，換模式就不準。鏡頭對焦要鎖定（M12 鏡頭轉一下焦距就變，校正後不要再動）；曝光要短，避免模糊。</li>
<li><b>拍攝 20–40 張</b>：板子要出現在畫面的<b>中心、四個角落與四邊</b>，魚眼的邊緣（偏離光軸 40–70°）最需要資料。
板子要有不同傾斜角度（約 ±30–45°）與不同距離，佔畫面約 1/4 到 1/2；拍攝時板子要靜止。兩顆鏡頭各拍一組。</li>
<li><b>偵測角點</b>：<code>cv2.findChessboardCorners</code> 加上 <code>cv2.cornerSubPix</code> 精修到次像素；ChArUco 板用 <code>cv2.aruco.CharucoDetector</code>。偵測失敗的照片丟掉。</li>
<li><b>計算參數</b>：K 內含 fx、fy、cx、cy；D 為畸變係數。
@@CODE@@</li>
<li><b>檢查結果</b>：重投影誤差 RMS 針孔 &lt; 0.5 px、魚眼 &lt; 1 px，太大就刪掉誤差最大的幾張重算；用 <code>cv2.fisheye.undistortImage</code> 去畸變，看直線是否變直；並與本次估計值比對（下表）。</li>
<li><b>存檔</b>：K、D、影像尺寸、sensor mode、鏡頭編號、日期存成 JSON／YAML。<b>換鏡頭、重新對焦或改解析度都要重做。</b></li>
<li><b>套用並驗證</b>：<code>kf_vo.py</code>、<code>vo_methods.py</code> 的光線計算改用 <code>cv2.fisheye.undistortPoints</code>（cam0）或 <code>cv2.undistortPoints</code>（cam1），
取代目前的「等距離＋手調主點」。再用 20261205A 的照片重跑，檢查爬升段漂移是否接近 0、四段長度比例是否接近 1.00、是否不再需要用 GPS 校焦距。</li>
</ol>
<table>
<tr><th>參數</th><th>本次飛行反推的估計</th><th>校正後應該接近</th></tr>
<tr><td>cam0 主點 cx, cy</td><td>約 ({639.5 + PP[0]:.0f}, {359.5 + PP[1]:.0f}) px（畫面中心 + ({PP[0]:.0f}, {PP[1]:.0f})）</td><td>若接近，就證實主點偏移的推論</td></tr>
<tr><td>cam0 焦距</td><td>610 px（等距離模型、無畸變）</td><td>fisheye 模型的 fx 加上 k1–k4，數值不會完全相同，要看整體投影是否一致</td></tr>
<tr><td>cam1 焦距</td><td>1211 px（11/29）／關鍵幀偏好 1137 px</td><td>若加了畸變後一致，就能解釋關鍵幀的焦距偏差</td></tr>
</table>
<div class=note><b>注意</b>
<ul>
<li>棋盤格只能校正鏡頭<b>內部參數</b>。鏡頭在機身上的安裝角度（安裝偏航角、傾角）是外部參數，仍要用飛行資料（第 1 段航段、爬升段）或另外量測。</li>
<li>主點偏移屬於內部參數，在桌上校正就能確認，不需要裝在無人機上拍。</li>
<li>魚眼邊緣往往要多拍幾張，板子要拍到幾乎碰到畫面邊緣，否則 k3、k4 會估不準。</li>
</ul></div>

<div class=pb></div><h2>Q12　校正程式 camera_calib.py 怎麼用？</h2>
<p>程式位置：<code>gpsless_VO_image/camera_calib.py</code>（與拍照程式同一資料夾）。共有四個子指令：</p>
<table>
<tr><th>指令</th><th>在哪裡跑</th><th>做什麼</th></tr>
<tr><td><code>board</code></td><td>PC</td><td>產生可列印的 ChArUco 板 <code>calib_board_A3.pdf</code>：12×9 格、方格 28 mm、A3 橫式，附 100 mm 比例尺檢查列印縮放</td></tr>
<tr><td><code>capture</code></td><td>Jetson</td><td>用拍照程式<b>同一個</b> <code>open_camera()</code> 開相機（解析度、感光元件模式、曝光與飛行時相同）；
偵測到板子、畫面清晰且位置與之前不同時才自動存檔，並印出畫面 4×3 區域的覆蓋次數</td></tr>
<tr><td><code>calibrate</code></td><td>PC 或 Jetson</td><td>偵測角點、解出 K、D，自動剔除條件不好或誤差太大的照片；輸出 JSON、覆蓋圖、去畸變對照圖，並與本次飛行估計值比對</td></tr>
<tr><td><code>selftest</code></td><td>任何地方</td><td>用已知鏡頭參數合成影像，測試整個流程是否正確，不需要相機</td></tr>
</table>
<p><b>使用流程</b></p>
@@CODE2@@
<p><b>拍攝時的操作</b></p>
<ul>
<li>相機固定（可用腳架），慢慢移動板子：中心、四角、四邊、傾斜 ±30–45°、遠近都要有；每個位置停一下，畫面清晰才會存檔。</li>
<li>螢幕上會提示：<code>board not found</code>（沒看到板子）、<code>blurry</code>（請拿穩）、<code>same view as before</code>（請換位置或角度）。</li>
<li>覆蓋表中 <code>##</code> 代表該區域已有 3 張以上；結束時會列出不足 3 張的區域，魚眼要特別補拍邊緣。</li>
<li>有螢幕可加 <code>--preview</code> 看即時畫面（按 q 結束）；隨時可按 Ctrl-C 停止，已存的照片都保留。</li>
<li>Jetson 內建 OpenCV 若沒有 aruco 模組，<code>capture</code> 會改成每隔一段時間存一張、不檢查板子；之後在 PC 上 <code>calibrate</code> 時再過濾。</li>
</ul>
<p><b>輸出檔案</b>（預設存在照片資料夾內）</p>
<table>
<tr><th>檔案</th><th>內容</th></tr>
<tr><td><code>calib_cam0.json</code></td><td>K、D、重投影誤差 RMS、使用的照片、主點偏移、r(θ) 對照表、OpenCV 版本與日期</td></tr>
<tr><td><code>calib_cam0_coverage.png</code></td><td>所有角點在畫面上的分布；藍色十字 = 主點，灰色十字 = 畫面中心，紅點 = 誤差較大的照片</td></tr>
<tr><td><code>calib_cam0_undistorted.png</code></td><td>左：原圖；右：去畸變，直線應該變直</td></tr>
</table>
<p><b>如何判讀結果</b></p>
<ul>
<li><b>重投影誤差 RMS</b>：魚眼 &lt; 1 px、針孔 &lt; 0.5 px 為合格（程式會顯示 OK 或 TOO HIGH）。</li>
<li><b>cam0</b>：比對「校正主點偏移 vs 飛行估計 ({PP[0]:+.1f}, {PP[1]:+.1f}) px」與「0–55° 最佳等距離焦距 vs 610 px」。若接近，就證實第 5.2 節的推論。</li>
<li><b>cam1</b>：比對 5–30° 的等效針孔焦距與 1211／1137 px，看鏡頭畸變能否解釋關鍵幀偏好較短焦距的現象。</li>
<li>覆蓋圖上若有大片空白區域（尤其魚眼邊緣），那裡的模型是外插的，應補拍後重算。</li>
</ul>
<p><b>程式驗證（selftest，合成影像）</b></p>
<table>
<tr><th>模型</th><th>真值</th><th>校正結果</th><th>投影差異</th></tr>
<tr><td>魚眼（模擬 cam0）</td><td>fx 610.0、cx 674.5、cy 457.5</td><td>fx 610.8、cx 674.5、cy 457.4</td><td>10–65° 皆 &lt; 0.5 px</td></tr>
<tr><td>針孔（模擬 cam1）</td><td>fx 1180.0、cx 652.0、cy 371.0</td><td>fx 1180.1、cx 652.3、cy 370.8</td><td>皆 &lt; 0.4 px</td></tr>
</table>
<div class=note><b>注意</b>
<ul>
<li>方格尺寸只影響板子的位置估計，<b>不影響 K、D</b>；列印比例稍有誤差沒關係，但板子<b>一定要平</b>。</li>
<li>校正結果只適用於同一解析度與感光元件模式（1280×720）；換鏡頭、重新對焦或改解析度都要重做。</li>
<li>程式同時支援 OpenCV 4（Jetson）與 OpenCV 5（PC）。<code>capture</code> 尚未在 Jetson 實機上測試。</li>
<li>之後可用程式內的 <code>load_calib()</code>、<code>pixels_to_rays()</code> 讓 <code>kf_vo.py</code> 直接用校正結果計算光線，取代目前手調的主點。</li>
</ul></div>

<h2>附錄　名詞與參數</h2>
<table>
<tr><th>名詞</th><th>說明</th></tr>
<tr><td>關鍵幀</td><td>約每 10 張存一張的參考照片，帶有特徵點的地面座標（小塊地圖）</td></tr>
<tr><td>迴路閉合</td><td>飛回舊地點時直接對齊到舊關鍵幀，把累積誤差拉回</td></tr>
<tr><td>內點／錯配</td><td>RANSAC 中符合模型的配對／不符合的配對</td></tr>
<tr><td>傾斜先驗</td><td>求解時對傾角加的約束：cam1 拉向垂直（σ 8°），cam0 拉向 Pixhawk 姿態（σ 1°）</td></tr>
<tr><td>主點</td><td>鏡頭光軸在影像上的位置；預設為畫面中心，cam0 實測偏移約 ({PP[0]:.0f}, {PP[1]:.0f}) px</td></tr>
<tr><td>每步誤差</td><td>巡航段每 1 秒 VO 位移與 GPS 位移的差（雜訊程度）</td></tr>
<tr><td>RMSE／終點誤差</td><td>整趟位置誤差的均方根／最後一張的位置誤差（只用第 1 段航段對齊）</td></tr>
</table>
<table>
<tr><th><code>kf_vo.KeyframeVO</code> 參數</th><th>cam1</th><th>cam0</th></tr>
<tr><td>鏡頭模型、焦距</td><td>pinhole，1137 px</td><td>equidist，610 px，主點偏移 ({PP[0]:.0f}, {PP[1]:.0f}) px，θ ≤ 55°</td></tr>
<tr><td>kf_every / max_tries / max_refs</td><td>10 / 6 / 3</td><td>10 / 6 / 3</td></tr>
<tr><td>傾斜先驗</td><td>垂直向下 σ 8°</td><td>Pixhawk roll/pitch σ 1°（<code>down_cam</code>）</td></tr>
<tr><td>迴路閉合</td><td>開</td><td>關（<code>max_ref_age=30</code>）</td></tr>
</table>
<div class=cap style="margin-top:8px">相關檔案：gpsless_VO_image/kf_vo.py；flight_analysis_20261205A/scripts/kf_run.py、kf_cam0_tilt.py、kf_plot_zh.py、kf_plot0_zh.py；
完整分析見 VO_飛行分析報告_20261205A.pdf。</div>
</body></html>"""

html = re.sub(r"(?<=[^\x00-\x7f])\n(?=\S)", "", html)      # CJK line breaks in the source would print as spaces
CODE = """<pre># cam0 魚眼：OpenCV fisheye 模型（等距離投影 + k1–k4 畸變）
rms, K, D, rvecs, tvecs = cv2.fisheye.calibrate(
    obj_pts, img_pts, (1280, 720), None, None,
    flags=cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_CHECK_COND | cv2.fisheye.CALIB_FIX_SKEW)

# cam1 針孔：一般模型（k1, k2, p1, p2, k3）
rms, K, D, rvecs, tvecs = cv2.calibrateCamera(obj_pts, img_pts, (1280, 720), None, None)</pre>"""
CODE2 = """<pre># 1. PC：產生標定板，100% 列印（不要「縮放以符合頁面」），貼在平整硬板上
python camera_calib.py board                      # 選項：--paper A4、--square-mm、--squares X Y

# 2. Jetson：拍校正照片（一次一顆鏡頭）
python3 camera_calib.py capture --cam 0 --shots 40
python3 camera_calib.py capture --cam 1 --shots 40
#    室內太暗：加 --exposure-ms 2 20（曝光不影響校正結果）
#    照片存在 photo_obtained/calib/&lt;日期時間&gt;_calib_cam0/

# 3. 把照片資料夾複製到 PC 後校正
python camera_calib.py calibrate photo_obtained/calib/&lt;資料夾&gt; --model fisheye --label cam0
python camera_calib.py calibrate photo_obtained/calib/&lt;資料夾&gt; --model pinhole --label cam1
#    若印出的方格不是 28 mm，加 --square-mm &lt;卡尺量到的值&gt;（board 與 calibrate 的板子參數要一致）

# 任何時候：不用相機測試程式本身
python camera_calib.py selftest --model fisheye</pre>"""
html = html.replace("@@CODE@@", CODE).replace("@@CODE2@@", CODE2)                    # inserted after the CJK newline cleanup so the code keeps its lines
hp = os.path.join(OUT, "qa_keyframe_20261205A_zh.html"); pdf = os.path.join(OUT, "關鍵幀VO_概念問答_20261205A.pdf")
open(hp, "w", encoding="utf-8").write(html)
edge = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
tmp = os.path.join(OUT, "_tmp_qa_zh.pdf")
subprocess.run([edge, "--headless", "--disable-gpu", "--no-pdf-header-footer", f"--print-to-pdf={tmp}", "file:///" + hp.replace("\\", "/")],
               check=True, timeout=120)
try:
    os.replace(tmp, pdf)
except OSError:
    pdf = pdf[:-4] + "_new.pdf"; os.replace(tmp, pdf)
print("wrote", pdf, os.path.getsize(pdf))
