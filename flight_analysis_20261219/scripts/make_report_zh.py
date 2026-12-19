"""20261219 飛行報告（繁體中文）：traj.pkl + fig*_zh.png + 動畫截圖 -> report_20261219_zh.html -> PDF（Edge 列印）
先跑 prep.py、plots_zh.py、animate_zh.py。"""
import os, subprocess
import pickle
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE); ROOT = os.path.dirname(OUT)
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
shot, eo, en, ee, h = T["shot"], T["err_old"], T["err_new"], T["err_ekf"], T["h"]
K = lambda s: int(np.where(shot == s)[0][0])
gps = T["gps"]; path = float(np.nansum(np.linalg.norm(np.diff(gps[shot >= 105], axis=0), axis=1)))

ST = {"ok": ("已修正", "#E2F0D9", "#2d6a1f"), "part": ("部分改善", "#FFF4D6", "#8a6100"), "no": ("未改善", "#FDECEA", "#a1281b")}
badge = lambda k: f"<span class=badge style='background:{ST[k][1]};color:{ST[k][2]}'>{ST[k][0]}</span>"

# 重播關鍵張數
keyrows = ""
for s, note in ((105, "起飛原點重設（2.3 m）"), (113, "nav ON 後"), (114, "舊 log「誤差」跳到 0.49 m 的那張"), (123, "爬升中橫移最大"),
                (146, "EKF yaw reset 前"), (147, "yaw reset 後（VO 失敗，yaw bridge）"), (159, "第 1 次 LAND"), (200, "LAND 下降／ALT_HOLD"),
                (242, "第 2 次 LAND"), (250, "舊版誤差最大附近"), (268, "高速返航連續失敗後"), (300, "最後一張")):
    k = K(s)
    keyrows += f"<tr><td>{s}</td><td>{note}</td><td>{h[k]:.1f}</td><td>{eo[k]:.1f}</td><td><b>{en[k]:.1f}</b></td></tr>\n"


def prob(no, title, status, what, why, fix, shots=""):
    return f"""<div class=prob><div class=ph><span class=pn>問題 {no}</span> {title} {badge(status)}{f"<span class=shots>{shots}</span>" if shots else ""}</div>
<table class=pt><tr><td class=k>發生什麼</td><td>{what}</td></tr><tr><td class=k>原因</td><td>{why}</td></tr>
<tr><td class=k>新版</td><td>{fix}</td></tr></table></div>"""


P = [
    prob(1, "nav 在地面上就啟動（還沒起飛 Pixhawk 已在用 VO）", "ok",
         "程式開始後 443.8 s（shot 約 5，飛機還在地上）<code>vo_fc_log.csv</code> 的 <code>nav_on</code> 就變成 1，程式設 <code>GPS_PRIMARY 1</code>。"
         "地面時 EKF（以及 Home）就已偏離真實 GPS1 <b>9.8 m</b>（北 9.1、東 3.8）。464–479 s VO 短暫失敗，EKF 被拉回 GPS1，然後又跳回 VO（shot 43 跳 9.5 m）。",
         "<code>FcGpsSender.update()</code> 在第一張照片時以 <code>reset=True</code> 呼叫，<code>reset</code> 分支會設 <code>in_air = True</code>（而且鎖住）。之後只要 5 個好步就切 nav，不必真的離地。",
         "<code>in_air = took_off and rel_alt ≥ nav_min_alt</code>，不再鎖住。<code>took_off</code> 只在真正的起飛 origin reset 才成立。"
         "單元測試：地面不切 nav（PASS）；SITL 地面 15 s VO 良好也不切 nav（PASS）。", "shot 1–104"),
    prob(2, "VO 起飛原點取自 EKF 位置 → 整趟錯位 10.7 m", "ok",
         "起飛 2.3 m 時（shot 105）origin reset 把 VO 原點設成「當時 GLOBAL_POSITION_INT」。因為問題 1，那時 EKF 已在用 VO，所以原點就是 VO 自己的位置，比真實 GPS1 偏 <b>10.7 m</b>，整趟都帶著這個錯位。",
         "GLOBAL_POSITION_INT 是 EKF 的輸出，nav 模式下它就是 VO，不是獨立的真值。",
         "新類別 <code>Gps1Gyro</code> 向 Pixhawk 要 GPS_RAW_INT（真實 GPS1，2 Hz），用拍照時刻 <code>shot_time_boot_ms</code> 找最近的 GPS1 定位並以其速度外插。"
         "VO 原點與 log 的參考位置都改用它（高度仍用原本的值）。重播：shot 105 原點 = GPS1（與 EKF 差 10.7 m，已被印出）。", "shot 105"),
    prob(3, "起飛低空 VO 失敗 → GPS1/VO 來回切換，EKF 跳 10–11 m，GPS Glitch", "part",
         "2–5 m 高時 VO 失敗（草地太近、畫面移動太大，只有 2–16 個匹配點）。543.1 s 程式切回 GPS1，EKF 跳 10.9 m；550.2 s（shot 112）5 個好步後又切到 VO，EKF 再跳 11.3 m。"
         "551.2 s lane switch，552.4–562.8 s「GPS Glitch or Compass error」，569.8 s 又一次。這時正是 AUTO 起飛爬升、準備飛 WP1。",
         "nav 的開啟條件只看「5 個好步」，起飛爬升中、航向 anchor 還沒鎖、VO 位置又錯 10 m，就把 EKF 切過去。",
         "新版 nav 要等航向 anchor 鎖定（≥ 10 m、≥ 1 m/s、20 張）才開，起飛爬升時一定留在 GPS1；加上問題 2 修正，切換時 VO 與 GPS1 差距只有約 1 m，EKF 不會再跳 11 m。"
         "SITL：爬升中等待（anchor 0/20）PASS，航線上鎖定後才切 nav，拒止段無 glitch。<br><b>未改：</b>低於約 5 m 時 VO 本身仍然會失敗（相機與 1 秒拍照間隔的限制）。", "shot 104–132"),
    prob(4, "shot 113 → 114 誤差 11.18 m 突然變 0.49 m", "ok",
         "<code>vo_log.csv</code> 的 <code>cum_err_m</code> 從 11.18 m 掉到 0.49 m，看起來 VO 突然變準。",
         "舊版 log 的參考是 GLOBAL_POSITION_INT（EKF）。shot 114 時 EKF 跳到 VO 的座標上，參考變成 VO 自己，所以誤差「看起來」變小。"
         f"用真實 GPS1 比對，113/114 的真誤差都約 {eo[K(113)]:.1f} / {eo[K(114)]:.1f} m。",
         f"log 的參考位置改為真實 GPS1（同問題 2）。重播的新誤差 113/114 = <b>{en[K(113)]:.2f} / {en[K(114)]:.2f} m</b>（原點正確後本來就很小）。", "shot 113–114"),
    prob(5, "shot 120–127 純爬升，誤差卻爬到約 6 m（實際有橫移）", "part",
         "照片和 GPS1 都顯示飛機在爬升時真的橫移了：先往東約 4 m，再往西南約 10 m，速度 1–3.4 m/s。姿態 roll/pitch 晃 ±5–14°、yaw rate ±8°/s，VO 單步誤差 1–2.3 m。",
         "飛控在追 shot 112 的 11 m EKF 跳變；而 EKF 處於 GPS Glitch 狀態、拒收 VO，位置估測在 VO 與 IMU 之間拉扯。晃動大時 VO 單步也比較不準。",
         f"新版在起飛爬升時不會切 nav，也不會有 11 m 跳變，所以這段的成因不存在。重播（同一批照片、同樣的晃動）真誤差最大 {np.nanmax(en[(shot >= 120) & (shot <= 127)]):.2f} m（shot 123），shot 127 回到 {en[K(127)]:.2f} m。"
         "<br><b>未改：</b>大姿態晃動時 VO 單步誤差較大，這是影像本身的限制。", "shot 120–127"),
    prob(6, "航向回授迴圈：EKF yaw reset / lane switch 被寫進 VO 航向", "part",
         "VO 的比例尺很準（每步 VO/GPS 中位數 1.00），但方向一路變錯：shot 108–146 約 −21°，149–165 約 −66°，166–220 約 −88°，221–252 約 −95°。"
         "584.3 s（shot 146–147）EKF3「emergency yaw reset」−47°；595.7 / 603.4 s lane switch −31° / +34°。飛了 150 m 後 VO 與真實位置差約 <b>190 m</b>。",
         "VO 失敗那一步用「EKF yaw 的變化」補航向（yaw bridge）。shot 147 的 bridge 把 reset 的 −50.4° 當成真的旋轉，shot 159 又吃進 −30.9°。"
         "nav 時 EKF 又用 VO 速度修正自己的 yaw，兩者互相參考，沒有獨立的航向基準。WP_YAW_BEHAVIOR=0，機頭其實沒轉。",
         "yaw bridge 改用陀螺儀積分（ATTITUDE 的 q、r 轉成 ψ̇ = (q sinφ + r cosφ)/cosθ）；陀螺資料不足時才用 EKF，而且超過 20°/s 的 EKF 跳變一律忽略並印出。"
         "重播：shot 147 −50.4° → <b>+4.9°</b>，shot 159 −30.9° → <b>−1.6°</b>，shot 268 +137.8° → +50.3°；shot 253–297 的真實轉彎與陀螺一致（1–2° 內）。"
         "<br><b>未改：</b>Pixhawk 自己的 EKF emergency yaw reset 仍可能發生；nav 期間 EKF yaw 仍會被 VO 速度拉動（這只影響飛控，不再污染 VO）。建議 <code>EK3_GSF_RST_MAX = 0</code>（未測）。", "shot 146–165"),
    prob(7, "第 1 次自動降落（EKF Failsafe → LAND）", "part",
         "596.5 s，<b>shot 159</b>（PHOTO_20261219093329_159），AUTO、49 m。EKF yaw 錯約 70°，位置控制繞圈（toilet-bowl），真實速度到 9.8 m/s，EKF 卻以為約 2 m/s；"
         "VO 回報 7–12 m/s 但方向轉了 60–90°。速度檢定比 SV 2.28（門檻 2×FS_EKF_THRESH = 1.6，約 1 s）→ LAND。下降時 EKF 仍以 VO 定位，被帶著橫移約 70 m。629.7 s（shot 192、9.3 m）手動切 ALT_HOLD。",
         "問題 6 的航向錯誤 → 位置控制方向錯 → 越飛越快 → VO 速度與 IMU 推算互相矛盾 → EKF variance failsafe。",
         "根本原因（VO 航向被 EKF 跳變污染）已斷開：重播中 shot 159 的 VO 航向是 265°（實飛 185°），沒有吃進 EKF 的 −50° 與 −31°。"
         "另外，單步速度上限（問題 8）也會限制這種情況送出的速度：本次 shot 157/158/160 的速度 innovation 8.2/7.6/10.5 → 3.4/3.7/3.7 m/s。"
         "<br><b>未改：</b>failsafe 機制本身沒動；VO 位置與 IMU 長時間矛盾時，仍會照設計切 LAND。", "shot 159–192"),
    prob(8, "第 2 次自動降落：單張 VO 跳點", "part",
         "679.5 s，<b>shot 242</b>（PHOTO_20261219093452_242），LOITER 爬升到 58–60 m（665.1 s、shot 227 起 LOITER）。"
         "shot 241/242/244 VO 單步 5.2/4.1/7.0 m（真值 3.5/0.55/2.5 m），VO 速度 7.3 m/s 往 272°，真實 2.1 m/s 往北；SV 0.65 → 2.08 → LAND。"
         "680.6 s failsafe 已解除，但模式停在 LAND，直到 726.8 s（shot 289、7 m）才切 LOITER；中間由使用者在 LAND 中用搖桿把飛機飛回來。",
         "單張照片的 VO 位移錯誤（RANSAC 鎖到錯的對應），直接變成速度送進 EKF。",
         "新增<b>單步速度上限</b>（<code>--fc-vlim 3.0</code>、<code>--fc-vlim-rel 0.3</code>、<code>--fc-vmax 15</code>）：送給 Pixhawk 的 VO 速度，"
         "與 Pixhawk 自己在該步中點的速度相差不得超過 3.0 + 0.3 × 速度 m/s（這個差就是觸發 failsafe 的 EKF 速度 innovation），也不得超過 15 m/s；"
         "被截掉的部分加到回報的速度精度（sacc）上。只限制速度，位置仍是 VO 的（見 4.4）。"
         "<br>離線（本次飛行的實飛 VO）：速度 innovation 最大 10.5 → <b>4.9 m/s</b>；shot 240/241/244 的 7.2/4.8/5.6 → 3.3/3.6/4.0 m/s。"
         "<br>SITL：拒止段注入 3 張 6 m 跳點，<b>關閉時第 2 張就 EKF Failsafe → LAND</b>（重現本次），<b>開啟後不降落、5 個航點飛完</b>；正常 VO 時 920 次送出 0 次被限制。"
         "<br><b>未改：</b>跳點本身的位置誤差仍留在 VO 裡（SITL 3 × 6 m = 18 m，之後整條航線偏 18 m；EKF 有 81% 時間處於 GPS Glitch 狀態），只是不再觸發降落。", "shot 241–244"),
    prob(9, "手動高速返航時 VO 連續失敗", "no",
         "shot 253–268：速度 8–11 m/s、pitch −23° ～ −31°、下方是樹林，照片動態模糊，連續失敗 16 張。694.1 s 程式切回 GPS1，EKF 一下跳 124 m 回到真實位置。",
         "1 秒拍一張時畫面重疊不足、模糊，樹林紋理又不穩定。",
         f"新版不能改善影像本身。重播用 fill（以最近速度補位）跨過缺口，20 步共 129.8 m，誤差在 shot 268 達 {en[K(268)]:.0f} m（新版全程最大），之後維持約 {en[K(300)]:.0f} m。"
         "VO 導航時請把速度控制在 5 m/s 以下、避免大傾角與樹林上空。", "shot 253–268"),
    prob(10, "救機中程式自動重新接管 VO", "ok",
         "714.2 s（shot 276、16 m、正在下降）程式累積 5 個好步後自動把 Pixhawk 切回 VO，EKF 位置瞬間跳 63 m 到錯誤的 VO 座標；724.8 s VO 再中斷才回到 GPS1。",
         "舊版 VO 掉了之後沒有記住「已經放棄」，好步一夠就重新接管。",
         "新版 VO 失效切回 GPS1 後就一直留在 GPS1（印出 \"stays OFF\"），要加 <code>--fc-renav</code> 才會重新接管。"
         "單元測試 PASS；SITL：VO 中斷 6 s 後 2.5 s 回 GPS1，VO 恢復後仍留在 GPS1（--fc-renav 則重新用 VO）。", "shot 276–287"),
    prob(11, "落地翻倒（Crash 自動上鎖）", "no",
         "733.8 s 觸地，0.6 s 內 pitch 從 −3° 到 −61° 並停住，736.4 s「Crash: Disarming AngErr=91」。落地點在真實起飛點西方約 39 m。",
         "下降速度約 0.8–1 m/s、期望姿態正常，比較像觸地時腳架卡到或地面傾斜，與 VO 無關。",
         "與程式無關，未改善。請檢查槳、機臂、腳架，降落選平坦地面。", "shot 296–298"),
    prob(12, "起降時離地太近的照片", "no",
         "shot 102–107（起飛）和 289–297（降落）離草地 0.3–5 m，1 秒間隔下畫面位移太大，只有 2–16 個匹配點。",
         "相機視野在低空太小，這是預期中的限制。",
         "新版只是不在這段切 nav（問題 1、3），VO 本身在低空仍會失敗。", "shot 102–107、289–297"),
]

SUMROWS = [(1, "nav 在地面啟動", "ok", "要真的起飛且高度 ≥ nav_min_alt"), (2, "VO 原點取自 EKF（10.7 m）", "ok", "原點改用真實 GPS1（GPS_RAW_INT）"),
           (3, "起飛時 GPS1/VO 來回切、EKF 跳 11 m", "part", "nav 等航向 anchor 鎖定；低空 VO 失敗仍在"),
           (4, "113→114 誤差假跳", "ok", "log 參考改為真實 GPS1"), (5, "120–127 爬升中橫移", "part", "成因（EKF 跳變）已消除；晃動時單步誤差仍在"),
           (6, "航向回授（yaw reset 被寫進 VO）", "part", "陀螺 yaw bridge；EKF 自己的 reset 仍可能發生"),
           (7, "LAND 1（shot 159）", "part", "根本原因已斷開；failsafe 機制不變"), (8, "LAND 2（shot 242，單張跳點）", "part", "單步速度上限：不再觸發 LAND（SITL 驗證）；跳點的位置誤差仍在"),
           (9, "高速返航 VO 連續失敗", "no", "影像限制；飛行操作上限速"), (10, "救機中自動重新接管", "ok", "預設留在 GPS1，--fc-renav 才重新接管"),
           (11, "落地翻倒", "no", "機架／地面，與程式無關"), (12, "起降低空照片失敗", "no", "相機限制")]
sumrows = "".join(f"<tr><td>{n}</td><td>{t}</td><td>{badge(s)}</td><td>{d}</td></tr>" for n, t, s, d in SUMROWS)
n_ok = sum(1 for r in SUMROWS if r[2] == "ok"); n_part = sum(1 for r in SUMROWS if r[2] == "part"); n_no = sum(1 for r in SUMROWS if r[2] == "no")

html = f"""<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><title>VO 飛行報告 2026-12-19</title>
<style>
@page {{ size: A4; margin: 14mm; }}
body {{ font-family: 'Microsoft JhengHei', 'Segoe UI', sans-serif; font-size: 10pt; color: #222; line-height: 1.5; }}
h1 {{ font-size: 18pt; color: #1F3A5F; margin: 0 0 2px 0; }}
h2 {{ page-break-after: avoid; font-size: 12.5pt; color: #1F3A5F; border-bottom: 2px solid #1F3A5F; padding-bottom: 2px; margin: 14px 0 6px 0; }}
h3 {{ page-break-after: avoid; font-size: 11pt; color: #1F3A5F; margin: 10px 0 4px 0; }}
.sub {{ color: #555; margin-bottom: 8px; }}
table {{ page-break-inside: avoid; border-collapse: collapse; width: 100%; font-size: 9pt; margin: 4px 0 6px 0; }}
th {{ background: #1F3A5F; color: white; padding: 4px 5px; text-align: left; font-weight: 600; }}
td {{ border-bottom: 1px solid #ddd; padding: 3px 5px; vertical-align: top; }}
.box {{ background: #F3F6FA; border-left: 4px solid #1F3A5F; padding: 6px 10px; margin: 6px 0; }}
.warn {{ background: #FDECEA; border-left: 4px solid #C0392B; padding: 6px 10px; margin: 6px 0; }}
.note {{ background: #FFF8E1; border-left: 4px solid #E0A800; padding: 5px 10px; margin: 6px 0; font-size: 9.5pt; }}
code {{ font-family: Consolas, monospace; font-size: 8.8pt; background: #f2f2f2; padding: 0 3px; }}
img {{ page-break-inside: avoid; width: 100%; margin: 4px 0 0 0; }}
.cap {{ font-size: 8.5pt; color: #555; margin: 0 0 8px 0; }}
ul, ol {{ margin: 3px 0; padding-left: 18px; }} li {{ margin: 3px 0; }}
.facts td {{ border: none; padding: 1px 8px 1px 0; }} .facts td:first-child {{ color: #555; width: 20%; }}
.pb {{ page-break-before: always; }}
.badge {{ display: inline-block; font-size: 8.5pt; font-weight: 700; padding: 0 7px; border-radius: 9px; margin-left: 4px; }}
.prob {{ page-break-inside: avoid; border: 1px solid #d8dee6; border-radius: 4px; margin: 7px 0; }}
.ph {{ background: #F3F6FA; padding: 4px 8px; font-weight: 700; color: #1F3A5F; font-size: 10.3pt; }}
.pn {{ color: #fff; background: #1F3A5F; border-radius: 3px; padding: 0 6px; margin-right: 4px; font-size: 9pt; }}
.shots {{ float: right; font-weight: 400; color: #666; font-size: 8.8pt; }}
.pt {{ margin: 0; font-size: 9.2pt; }} .pt td {{ border-bottom: 1px solid #eee; }} .pt td.k {{ width: 11%; color: #555; white-space: nowrap; }}
</style></head><body>
<h1>VO 導航飛行報告 – 2026-12-19（<code>run_vo_fc.sh --vo-to-fc nav</code>）</h1>
<div class=sub>Jetson Orin Nano 即時 VO（cam1 77°，heading=image）→ MAVLink GPS_INPUT（GPS 2）→ Pixhawk 6C 以 VO 導航・與真實 GPS 1 比對・新版 vo_fc.py 改善驗證</div>
<table class=facts>
<tr><td>日期／地點</td><td>2026-12-19 上午 09:30–09:36（台灣時間），草地與停車場旁</td></tr>
<tr><td>機體／飛控</td><td>HEXA/X、Pixhawk 6C、ArduCopter 4.6.3；GPS1 u-blox，GPS2 = MAVLink（GPS2_TYPE 14）；EK3_SRC1 POSXY/VELXY = GPS，YAW = 羅盤</td></tr>
<tr><td>資料</td><td>Jetson <code>photo_obtained/20261219_093042_vo_camboth/</code>（cam0、cam1 各 300 張，<code>vo_log.csv</code>、<code>vo_fc_log.csv</code>）；Pixhawk log 18（USB 下載）</td></tr>
<tr><td>飛行</td><td>解鎖 531 s → 觸地 734 s（Pixhawk 開機秒數）；最高 61 m；起飛後真實 GPS1 航程約 {path:.0f} m（逐張加總）；模式 STABILIZE → AUTO → LAND → ALT_HOLD → LOITER → LAND → LOITER</td></tr>
<tr><td>真值</td><td>Pixhawk log 的 GPS[0]（真實 GPS 1）。<b>注意：</b>舊版 <code>vo_log.csv</code> 的 gps 欄位是 EKF 位置，nav 模式下就是 VO 自己，不能當真值</td></tr>
<tr><td>動畫</td><td><code>VO_anim_20261219_zh.mp4</code>（cam1 照片 + 航跡 + 誤差 + 事件說明，約 84 s）</td></tr>
</table>

<div class=box><b>結論摘要</b><ol>
<li><b>VO 的距離很準，方向錯了。</b>每步 VO/GPS 的比例中位數 1.00，但移動方向誤差從 −21° 一路變成 −95°，飛 150 m 後 VO 與真實位置差約 <b>190 m</b>（shot 248）。</li>
<li><b>方向錯的根本原因是航向回授迴圈：</b>VO 失敗時用 EKF yaw 的變化補航向，而 EKF 在 shot 146–147 發生 emergency yaw reset（−47°）、shot 158 lane switch（−31°），這些估測跳變被當成真的旋轉寫進 VO；nav 時 EKF 又拿 VO 速度修正 yaw。</li>
<li><b>WP1 之前就飛得怪，是程式 bug：</b>nav 在地面（shot 5）就啟動，VO 原點又取自已經被 VO 帶歪的 EKF 位置，起點錯 10.7 m；起飛時 GPS1/VO 來回切，EKF 跳 10–11 m 並出現 GPS Glitch。</li>
<li><b>兩次自動降落都是 EKF Failsafe → LAND：</b>shot 159（航向錯 → 繞圈、速度矛盾）與 shot 242（單張 VO 跳點 → 速度矛盾）。新版加了陀螺 yaw bridge（第 1 次的根本原因）和單步速度上限（第 2 次）；SITL 中同樣的跳點不再觸發降落。</li>
<li><b>救機時程式在 shot 276 自動再切回 VO</b>，EKF 跳 63 m；落地時翻倒，Crash 自動上鎖。</li>
<li><b>新版 vo_fc.py：</b>12 個問題中 <b>{n_ok} 個已修正、{n_part} 個部分改善、{n_no} 個未改善</b>（見第 3 節）。用同一批 300 張照片重播新版：
shot 250 誤差 {eo[K(250)]:.0f} m → <b>{en[K(250)]:.0f} m</b>，shot 252 之前最大 {np.nanmax(en[shot <= 252]):.0f} m（舊版 {np.nanmax(eo[shot <= 252]):.0f} m）。
SITL 驗證 PASS（拒止段 EKF 誤差 RMS 1.23 m）。</li>
</ol></div>

<div class=note><b>版本狀態：</b>所有修改都已 commit 並複製到 Jetson（2026-12-19）：問題 1、3、6、10 → 8f8ce0f（SITL ec7452a）；問題 2、4（VO 原點與 log 參考改用真實 GPS 1）與問題 8（單步速度上限 <code>--fc-vlim</code>）→ <b>3df1775</b>。Jetson 上原本的檔案備份為 <code>vo_fc.py.bak_20261219b</code>。</div>

<h2>1. 飛行時間軸</h2>
<img src="fig4_timeline_zh.png"><div class=cap>圖 1：高度、飛行模式（上方色帶）、Pixhawk 以 VO 導航的時段（淺橘底）與 VO 失敗的照片（底部橘色刻度）。</div>
<table><tr><th style="width:9%">時間 s</th><th style="width:8%">shot</th><th>事件</th></tr>
<tr><td>438.4</td><td>1</td><td>程式第一張照片</td></tr>
<tr><td>443.8</td><td>~5</td><td><b>地面上 nav ON</b>（bug，問題 1），<code>GPS_PRIMARY 1</code>；EKF／Home 偏 9.8 m</td></tr>
<tr><td>464.6–479.0</td><td>26–41</td><td>VO 失敗 → GPS1 → 再切回 VO，EKF 在地面來回跳約 9.5 m</td></tr>
<tr><td>531–533.8</td><td>94–96</td><td>log 開始、解鎖，STABILIZE 手動起飛</td></tr>
<tr><td>542.8–543.1</td><td>105</td><td>2.3 m 起飛原點重設（用 EKF 位置，錯 10.7 m，問題 2）；VO 失敗 → <code>GPS_PRIMARY 0</code>，EKF 跳 10.9 m</td></tr>
<tr><td>545.9</td><td>108</td><td>切 AUTO（Mission 1 起飛到 50 m）</td></tr>
<tr><td>550.2</td><td>112</td><td>5 個好步 → nav ON，EKF 跳 11.3 m（問題 3）</td></tr>
<tr><td>551.2 / 552.4</td><td>113 / 114</td><td>EKF lane switch；<b>GPS Glitch or Compass error</b>（到 562.8 s）</td></tr>
<tr><td>564.5 / 569.8</td><td>127 / 132</td><td>Mission 2 飛往 WP1；再一次 GPS Glitch</td></tr>
<tr><td>584.3</td><td>146–147</td><td><b>EKF3 emergency yaw reset（−47°）</b>＋ lane switch；VO yaw bridge −50.4°（問題 6）</td></tr>
<tr><td>595.7</td><td>158</td><td>lane switch（yaw −31°）</td></tr>
<tr><td>596.5</td><td><b>159</b></td><td><b>第 1 次 EKF Failsafe → LAND</b>（49 m，問題 7）</td></tr>
<tr><td>603.4</td><td>165</td><td>lane switch（yaw +34°）</td></tr>
<tr><td>629.7</td><td>192</td><td>手動切 ALT_HOLD（9.3 m）</td></tr>
<tr><td>665.1</td><td>227</td><td>切 LOITER，爬升到 58–60 m（仍以 VO 定位，誤差已約 170 m）</td></tr>
<tr><td>679.5</td><td><b>242</b></td><td><b>第 2 次 EKF Failsafe → LAND</b>（問題 8）；680.6 s 解除，模式仍是 LAND</td></tr>
<tr><td>693.8–694.1</td><td>256</td><td>VO 中斷 → <code>GPS_PRIMARY 0</code>，EKF 跳 124 m 回到真實位置（問題 9）</td></tr>
<tr><td>705.3</td><td>267</td><td>EKF3 yaw aligned using GPS（yaw 回正）</td></tr>
<tr><td>714.2</td><td>276</td><td><b>程式自動再切回 VO</b>，EKF 跳 63 m（問題 10）</td></tr>
<tr><td>724.8</td><td>287</td><td>VO 中斷 → GPS1</td></tr>
<tr><td>726.8</td><td>289</td><td>切 LOITER 降落</td></tr>
<tr><td>733.8–736.4</td><td>296–298</td><td>觸地翻倒（pitch −61°），Crash 自動上鎖（問題 11）</td></tr>
</table>
<div class=cap>shot 與時間的對應：照片的 <code>shot_time_boot_ms</code>（Pixhawk 開機時鐘），約 shot ≈ 秒數 − 437.5。</div>

<h2 class=pb>2. 航跡與誤差</h2>
<img src="fig1_route_zh.png"><div class=cap>圖 2：實飛時的真實 GPS1（藍）與 VO（橘，送給 Pixhawk 的 GPS 2）。虛線連接同一時刻的兩點。橘線大致就是 Pixhawk「以為自己飛的路線」。</div>
<img src="fig2_heading_error_zh.png"><div class=cap>圖 3：上：每步 VO 移動方向減真實 GPS 移動方向；下：位置誤差。淺橘底為 VO 導航時段。584 s 的 yaw reset 之後方向誤差跳一階，切回 GPS1 後回到約 +11°。</div>
<table><tr><th>時段（shot）</th><th>步數</th><th>方向誤差中位數</th><th>比例 VO/GPS</th></tr>
<tr><td>108–146（起飛～WP1，yaw reset 前）</td><td>26</td><td>−21°</td><td>1.01</td></tr>
<tr><td>149–165（yaw reset 後）</td><td>15</td><td>−66°</td><td>1.01</td></tr>
<tr><td>166–220（LAND／ALT_HOLD）</td><td>49</td><td>−88°</td><td>1.00</td></tr>
<tr><td>221–252（LOITER／第 2 次 LAND）</td><td>25</td><td>−95°</td><td>1.14</td></tr>
<tr><td>258–300（回到 GPS1）</td><td>16</td><td>+11°</td><td>0.90</td></tr></table>
<div class=cap>每步位移 &gt; 1.5 m 才計算方向。</div>

<h2 class=pb>3. 問題逐項說明與新版改善</h2>
<table><tr><th style="width:5%">#</th><th style="width:33%">問題</th><th style="width:13%">新版</th><th>做法</th></tr>{sumrows}</table>
{''.join(P)}

<h2 class=pb>4. 新版驗證</h2>
<h3>4.1 用同一批照片重播新版 vo_fc.py（開迴路）</h3>
<p>把 300 張 cam1 照片依原本的時間送進新版 <code>vo_fc.LiveVOtoMP</code>（真正的 VO 程式碼），Pixhawk 的 ATTITUDE／IMU 陀螺與 GPS_RAW_INT 由 log 18 依時間餵入（<code>scripts/replay_fix.py</code>）。
這是開迴路：飛機還是照實際的（被錯誤導航的）路線飛，所以它驗證的是「同樣的照片和姿態，新版算出的 VO 會差多少」，不是「新版會怎麼飛」。</p>
<img src="fig3_old_vs_new_zh.png"><div class=cap>圖 4：左：真實 GPS1（藍）、實飛 VO（橘）、新版重播 VO（綠）。右：兩者與真實 GPS1 的距離。</div>
<table><tr><th>shot</th><th>說明</th><th>高度 m</th><th>實飛 VO 誤差 m</th><th>新版重播誤差 m</th></tr>{keyrows}</table>
<ul>
<li>重播整體：每步誤差中位數 0.38 m；VO 成功的步加總：VO 504.1 m、GPS 475.1 m（比例 1.06）；20 步用 fill 補位（129.8 m），33 步用陀螺 bridge 補航向。</li>
<li>shot 159 的 VO 航向：舊 185°、新 265°（陀螺 bridge 沒有吃進 EKF 的 −50° 與 −31°）。</li>
<li>shot 253 之後的誤差主要來自高速返航時連續 16 張失敗（問題 9），不是航向。</li>
</ul>
<h3>4.2 nav 切換邏輯（單元測試，全部 PASS）</h3>
<ul><li>地面上 VO 一直良好：不切 nav。</li><li>起飛 reset + 5 個好步 + 航向 anchor 鎖定：才切 nav。</li>
<li>VO 失效回到 GPS1 後，預設一直留在 GPS1；<code>--fc-renav</code> 會重新接管；<code>--fc-nav-before-anchor</code> 可不等 anchor。</li></ul>
<h3>4.3 SITL（<code>sitl_vo_fc.py</code>，ArduCopter SITL，VO 誤差取自 20261213A 實飛）</h3>
<table><tr><th>檢查</th><th>預設</th><th>--fc-renav</th></tr>
<tr><td>地面 15 s、VO 良好：不切 nav</td><td>PASS</td><td>PASS</td></tr>
<tr><td>爬升到 50 m：nav 等待（anchor 0/20）</td><td>PASS</td><td>PASS</td></tr>
<tr><td>航線上 anchor 鎖定後 nav ON</td><td>PASS（起飛後 48 個好步）</td><td>PASS</td></tr>
<tr><td>拒止段（只有 VO，5 個航點）EKF − 真值</td><td>RMS 1.23 m、最大 2.49 m、無 glitch</td><td>RMS 1.22 m、最大 2.30 m</td></tr>
<tr><td>回到 Home：與起飛點距離</td><td>1.54 m</td><td>相近</td></tr>
<tr><td>VO 中斷 6 s（GPS1 開著）</td><td>2.5 s 回 GPS1，VO 恢復後<b>留在 GPS1</b></td><td>回 GPS1，VO 恢復後再用 VO</td></tr>
<tr><td>GPS1 關閉 + VO 中斷</td><td>3.0 s 後 EKF failsafe LAND，已落地</td><td>9.6 s 後 LAND，已落地</td></tr></table>
<div class=cap>對照 20261213（爬升中就切 nav）：拒止段 RMS 1.30 m、最大 2.62 m。SITL 沒有影像，無法測 GPS1 原點與陀螺 bridge；這兩項由 4.1 的重播驗證。</div>
<img src="../sitl_vo_fc_20261219/default/sitl_vo_fc.png" style="width:88%"><div class=cap>圖 5：SITL 預設參數的結果（sitl_vo_fc_20261219/default）。</div>

<h3>4.4 單步速度上限（問題 8）</h3>
<p>送給 Pixhawk 的 VO 速度 v 限制在 Pixhawk 自己速度 v<sub>FC</sub>（VO 該步中點的時刻）附近：|v − v<sub>FC</sub>| ≤ 3.0 + 0.3 × |v<sub>FC</sub>| m/s，且 |v| ≤ 15 m/s；
被截掉的部分加到回報的速度精度上。|v − v<sub>FC</sub>| 正是 EKF 的速度 innovation，failsafe 就是它太大（速度檢定比 SV ≥ 1.6）才觸發。<b>只限制速度，位置不改</b>：正確的 VO 仍能用位置把錯的 EKF 拉回來，速度每次最多修正一個上限值。</p>
<div class=note>先試過的另一種做法（離線，未採用）：把可疑的一步整個換成預測值（上一個好步速度 ＋ Pixhawk 的速度變化）。在本次 log 上它換掉了 19 步、累積出 40 m 的偏差，因為這趟 EKF 的速度本身就跟著錯的 VO 在走，預測不可靠。</div>
<table><tr><th>測試</th><th>結果</th></tr>
<tr><td>離線：本次實飛 VO（158 步）</td><td>18% 的步被限制；速度 innovation p95 5.8 → 4.0 m/s、最大 10.5 → 4.9 m/s；與 GPS1 的速度誤差中位數不變（2.39 m/s）</td></tr>
<tr><td>離線：新版重播 VO（160 步）</td><td>36% 的步被限制（這趟 EKF 速度本身是錯的，正確的 VO 和它差很多）；與 GPS1 的速度誤差中位數 0.88 → 1.13 m/s，<b>這是代價</b>：EKF 錯的時候修正變慢</td></tr>
<tr><td>單元測試（真正的 <code>_send()</code>）</td><td>Pixhawk 2 m/s 往北、VO 跳點 7.3 m/s 往西 → 送出與 Pixhawk 差 3.6 m/s、sacc 1.0 → 5.0；正常步不變；<code>--fc-vlim 0</code> 關閉；20 m/s 截到 15 m/s：PASS</td></tr>
<tr><td>SITL 正常（20261213A 誤差，無跳點）</td><td>所有檢查 PASS；拒止段 EKF − 真值 RMS 1.20 m、最大 2.19 m（未加上限時 1.23 / 2.49 m）；920 次送出 <b>0 次</b>被限制</td></tr>
<tr><td>SITL 跳點，上限<b>關閉</b>（<code>--fc-vlim 0</code>）</td><td>拒止段第 30、31 張各 +6 m 往西 → 第 2 張後「EKF variance: over thresholds」→ <b>EKF Failsafe → LAND</b>，航點 2 沒到（重現本次 LAND 2）</td></tr>
<tr><td>SITL 跳點，上限<b>開啟</b></td><td>第 30、31、33 張各 +6 m → <b>不降落</b>，5 個航點都飛到，返航、fallback、lost 測試照常；但航線帶著 18 m 偏差（跳點誤差留在 VO 裡），EKF 有 81% 時間為 GPS Glitch</td></tr>
</table>
<img src="fig5_sitl_vlim_zh.png"><div class=cap>圖 6：SITL 拒止段注入 VO 跳點。橘＝上限關閉（第 2 張跳點後 EKF failsafe 降落），藍＝上限開啟（不降落，但帶著 18 m 的跳點誤差；281 s 重新開啟 GPS 1 後歸零）。</div>

<h2 class=pb>5. 尚未解決的問題與下次飛行建議</h2>
<div class=warn><b>新版仍未處理的風險：</b><ol>
<li><b>Pixhawk 自己的 EKF emergency yaw reset</b>（GSF）仍可能發生；新版只是不再把它寫進 VO。建議測試期間 <code>EK3_GSF_RST_MAX = 0</code>（目前 2），先在 SITL 驗證。</li>
<li><b>單張照片 VO 跳點的位置誤差</b>：單步速度上限已讓它不再觸發 velocity failsafe（SITL 驗證），但跳點的位移仍留在 VO 位置裡（SITL 3 張 6 m = 18 m），之後整段導航都會偏。待辦：在 VO 端（vo_core）用 inlier 比例／與陀螺的一致性剔除這種步，或加大 hacc。在 EKF 速度本身錯的情況下，上限也會讓正確 VO 的速度修正變慢。</li>
<li><b>nav 期間 EKF yaw 仍會被 VO 速度拉動</b>（EK3_SRC1_YAW = 羅盤，但 GPS 速度也會修正 yaw）。可在 SITL 試 <code>--fc-vel none</code> + <code>EK3_SRC1_VELXY 0</code>（只送位置）。</li>
<li><b>高速、大傾角、樹林上空</b> VO 會連續失敗；fill 補位會累積誤差（重播 shot 268 達 {en[K(268)]:.0f} m）。</li>
<li><b>起降低於約 5 m</b> VO 會失敗；新版只是不在這段切 nav。</li>
<li><b>落地翻倒</b>與程式無關。</li></ol></div>
<div class=box><b>下次飛行檢查清單：</b><ol>
<li>Jetson 上已是新版 <code>vo_fc.py</code>（3df1775）。啟動時確認印出 GPS_RAW_INT 的時間基準、「position reference = real GPS 1」，起飛後「VO origin = GPS 1 position」。</li>
<li>飛前在 Mission Planner 確認 <code>GPS_PRIMARY 0</code>、<code>GPS_AUTO_SWITCH 1</code>，HUD 的 EKF 位置與 GPS1 一致（本次飛行後已讀回確認正確還原）。</li>
<li>起飛時先用 GPS1 飛到 ≥ 10 m、以 ≥ 1 m/s 平飛，等 log 出現 anchor locked 與 nav ON 再進任務。</li>
<li>VO 導航時速度 ≤ 5 m/s，避開樹林與大傾角機動；保持 1 秒拍照間隔下畫面重疊充足。</li>
<li>VO 失效後程式會留在 GPS1，除非有意測試，不要加 <code>--fc-renav</code>。</li>
<li>飛後檢查槳、機臂、腳架；降落選平坦地面。</li></ol></div>

<h2>6. 動畫與檔案</h2>
<img src="anim_frame_shot159.png"><div class=cap>圖 7：動畫畫面（shot 159，第 1 次自動降落）。左：真實 GPS1（藍）、實飛 VO（橘）、新版重播 VO（綠）；右上：cam1 照片與模式／導航來源；右下：誤差；下方：事件說明與新版的處理。</div>
<table><tr><th>檔案（flight_analysis_20261219/）</th><th>內容</th></tr>
<tr><td><code>VO_anim_20261219_zh.mp4</code></td><td>回放動畫（shot 94–300，4 fps，事件處停 2 秒）</td></tr>
<tr><td><code>VO_vs_GPS1_20261219.csv</code></td><td>逐張：實飛 VO、真實 GPS1、EKF、誤差、航向</td></tr>
<tr><td><code>replay_newversion_vo_log.csv</code></td><td>新版 vo_fc.py 重播的 vo_log（誤差參考 = 真實 GPS1）</td></tr>
<tr><td><code>pixhawk_log18_20261219.bin</code></td><td>Pixhawk log 18</td></tr>
<tr><td><code>scripts/</code></td><td>prep.py → plots_zh.py → plot_sitl_vlim_zh.py → animate_zh.py → make_report_zh.py；replay_fix.py（重播）</td></tr>
<tr><td><code>../sitl_vo_fc_20261219/</code></td><td>SITL：default、renav、vlim_default、spike_vlim_off、spike_vlim_on</td></tr></table>
</body></html>"""

hp = os.path.join(OUT, "report_20261219_zh.html"); pdf = os.path.join(OUT, "VO_飛行報告_20261219.pdf")
open(hp, "w", encoding="utf-8").write(html)
edge = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
tmp = os.path.join(OUT, "_tmp_report_zh.pdf")
subprocess.run([edge, "--headless", "--disable-gpu", "--user-data-dir=" + os.path.join(os.environ.get("TEMP", OUT), "edge_pdf_profile"),
                "--no-pdf-header-footer", f"--print-to-pdf={tmp}", "file:///" + hp.replace("\\", "/")], check=True, timeout=120)
try:
    os.replace(tmp, pdf)
except PermissionError:
    pdf = pdf[:-4] + "_new.pdf"; os.replace(tmp, pdf)
print("wrote", pdf, os.path.getsize(pdf))
