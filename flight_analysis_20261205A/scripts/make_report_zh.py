"""20261205A 飛行 VO 分析簡報（繁體中文，cam0 焦距 610 px 版）：
traj.pkl + cam0_diag.json + fig*_zh.png -> report_20261205A_zh.html -> PDF（Edge 列印）。"""
import os, re, json, pickle, subprocess, base64
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.dirname(HERE)
T = pickle.load(open(os.path.join(HERE, "traj.pkl"), "rb"))
D = json.load(open(os.path.join(HERE, "cam0_diag.json"), encoding="utf-8"))
S = {s["variant"]: s for s in T["summ"]}; M = T["meta"]
g = lambda k: np.array([m[k] for m in M]); cr = T["alt"] > 45
roll_res = float(np.sqrt(np.mean((g("roll") + g("gr"))[cr] ** 2)))
pitch_res = float(np.sqrt(np.mean((g("pitch") + g("gp"))[cr] ** 2)))
roll_b = float(np.sqrt(np.mean(g("roll")[cr] ** 2))); pitch_b = float(np.sqrt(np.mean(g("pitch")[cr] ** 2)))
a0, b0, a1, b1, c1 = (S[k] for k in ("A_cam0", "B_cam0", "A_cam1", "B_cam1", "C_cam1"))
k_c0, k_al = M[T["k_c0"]]["shot"], M[T["k_al"]]["shot"]
sc1 = [a1["legcal_scale"], b1["legcal_scale"], c1["legcal_scale"]]
B705, B610, X, BD = D["B"]["705"], D["B"]["610"], D["cross"], D["bands_705"]
r705 = [l["ratio"] for l in B705["legs"]]; r610 = [l["ratio"] for l in B610["legs"]]

# keyframe VO (kf_run.py): cam1, f 1211 (11/29) / 1137 (leg 1 calibrated) / 1137 without loop closure
KF = {t: pickle.load(open(os.path.join(HERE, f"kf_{t}.pkl"), "rb")) for t in ("cam1", "cam1_f1137", "cam1_f1137_noloop")}
kf, kfn, kf0 = KF["cam1_f1137"]["summ"], KF["cam1_f1137_noloop"]["summ"], KF["cam1"]["summ"]
shv = g("shot"); SEGS = [tuple(int(x) for x in l["shots"].split("–")) for l in D["legs"]] + [(210, int(shv[-1]))]
seg_rm = lambda e: [float(np.sqrt(np.mean(e[(shv >= a) & (shv <= b)] ** 2))) for a, b in SEGS]
loop_sh = [int(shv[i]) for i, r in enumerate(KF["cam1_f1137"]["frames"]) if r["oldest_ref_age"] and r["oldest_ref_age"] > 30]
kfrows = ""
for lbl, s, best in (("A 純影像（逐張配對）", a1, False), ("C ＋機身＋雲台", c1, False), ("關鍵幀，f 1211 px（11/29 值）", kf0, False),
                     ("關鍵幀，f 1137 px（第 1 段校正）", kf, True), ("關鍵幀，f 1137 px，關閉迴路閉合", kfn, False)):
    cru = s["cruise_rmse_m"] if "cruise_rmse_m" in s else round(float(np.sqrt(np.mean(T["res"][s["variant"]]["err"][cr] ** 2))), 2)
    kfrows += (f"<tr{' class=best' if best else ''}><td>{lbl}</td><td>{s['step_err_rms_m']}</td><td>{s['rmse_m']}</td><td>{cru}</td>"
               f"<td>{s['max_m']}</td><td>{s['end_m']}（{s['end_pct']:.2f}%）</td><td>{s['best_rmse_m']}</td></tr>\n")
# keyframe VO on cam0 (166 deg equidistant fisheye, f 610): gravity prior from Pixhawk roll/pitch, principal-point fix
K0 = {t: pickle.load(open(os.path.join(HERE, f"kf_{t}.pkl"), "rb")) for t in
      ("cam0_f610", "cam0_f610_att_s1", "cam0_f610_tilt", "cam0_f610_pp", "cam0_f610_pp_noloop")}
k0b, k0p = K0["cam0_f610_pp_noloop"]["summ"], K0["cam0_f610_pp"]["summ"]; PPX = k0b["pp_px"]
TL = K0["cam0_f610_tilt"]["summ"]["mount_tilt_deg"]; tilt_mag = float(np.hypot(*TL))
kc0 = T["k_c0"]; gps_ = T["gps"]; LEGI = [(int(np.where(shv == a)[0][0]), int(np.where(shv == b)[0][0])) for a, b in SEGS[:4]]


def legdir(v):
    out = []
    for a, b in LEGI:
        g_, d_ = gps_[b] - gps_[a], v[b] - v[a]
        out.append((float(np.linalg.norm(d_) / np.linalg.norm(g_)), float(np.degrees(np.arctan2(g_[0] * d_[1] - g_[1] * d_[0], g_ @ d_)))))
    return out


kf0rows = ""
for lbl, key, best in (("B ＋機身姿態（逐張配對）", None, False),
                       ("關鍵幀，傾斜先驗 = 垂直向下（同 cam1）", "cam0_f610", False),
                       ("關鍵幀，傾斜先驗 = Pixhawk 姿態", "cam0_f610_att_s1", False),
                       (f"　＋ 安裝傾角 {tilt_mag:.1f}°（爬升校正）", "cam0_f610_tilt", False),
                       (f"　＋ 主點偏移 ({PPX[0]:.0f}, {PPX[1]:.0f}) px（爬升校正）", "cam0_f610_pp", False),
                       ("　＋ 主點偏移，關閉迴路閉合", "cam0_f610_pp_noloop", True)):
    if key is None:
        s_, v_, e_ = b0, T["res"]["B_cam0"]["vo"], T["res"]["B_cam0"]["err"]
    else:
        s_, v_, e_ = K0[key]["summ"], K0[key]["vo"], K0[key]["err"]
    ld = legdir(v_)
    kf0rows += (f"<tr{' class=best' if best else ''}><td>{lbl}</td><td>{e_[kc0]:.1f}</td><td>×{min(r for r, _ in ld):.2f}–×{max(r for r, _ in ld):.2f}</td>"
                f"<td>{min(d for _, d in ld):+.1f}° ~ {max(d for _, d in ld):+.1f}°</td><td>{s_['step_err_rms_m']}</td><td>{s_['rmse_m']}</td>"
                f"<td>{s_['max_m']}</td><td>{s_['end_m']}</td></tr>\n")
segrows = ""
SEGN = ["第 1 段", "第 2 段", "第 3 段", "第 4 段", "懸停＋下降"]
for i, (nm, (a, b)) in enumerate(zip(SEGN, SEGS)):
    vals = [seg_rm(T["res"]["A_cam1"]["err"])[i], seg_rm(T["res"]["C_cam1"]["err"])[i],
            seg_rm(KF["cam1_f1137"]["err"])[i], seg_rm(KF["cam1_f1137_noloop"]["err"])[i]]
    segrows += f"<tr><td>{nm}（shot {a}–{b}）</td>" + "".join(f"<td>{v:.2f}</td>" for v in vals) + "</tr>\n"


def img(name):
    return "data:image/png;base64," + base64.b64encode(open(os.path.join(OUT, name), "rb").read()).decode()


rows = ""
for name, cam, desc in (("A_cam0", "cam0 166° 固定", "A 純影像"), ("B_cam0", "cam0 166° 固定", "B ＋機身姿態"),
                        ("A_cam1", "cam1 77° 雲台", "A 純影像"), ("B_cam1", "cam1 77° 雲台", "B ＋機身姿態"),
                        ("C_cam1", "cam1 77° 雲台", "C ＋機身＋雲台")):
    s = S[name]
    rows += (f"<tr{' class=best' if name == 'A_cam1' else ''}><td>{cam}</td><td>{desc}</td><td>{s['pairs'] - s['fail']}/{s['pairs']}</td>"
             f"<td>{s['step_err_rms_m']}</td><td>{s['rmse_m']}</td><td>{s['max_m']}</td>"
             f"<td>{s['end_m']}（{s['end_pct']}%）</td><td>{s['legcal_rmse_m']} <span class=k>(×{s['legcal_scale']})</span></td>"
             f"<td>{s['best_rmse_m']}</td></tr>\n")

NAMES = ["往前", "側飛", "倒飛", "倒飛偏側"]
legrows = ""
for i, lg in enumerate(D["legs"]):
    legrows += (f"<tr><td>第 {i + 1} 段（shot {lg['shots']}）</td><td>{lg['len_m']} m</td><td>{NAMES[i]}（{lg['rel_nose_deg']:+.0f}°）</td>"
                f"<td>×{r705[i]:.2f}</td><td>{B705['legs'][i]['dir_deg']:+.1f}°</td>"
                f"<td>×{r610[i]:.2f}</td><td>{B610['legs'][i]['dir_deg']:+.1f}°</td>"
                f"<td>×{D['C_cam1_legs'][i]['ratio']:.2f} / {D['C_cam1_legs'][i]['dir_deg']:+.1f}°</td></tr>\n")

FOC = [(591, "比例換算（705 ÷ 1.193）"), (610, "第 1 段比例 = 1.00（採用）"), (630, ""), (650, ""), (705, "11/29 值")]
sweeprows = ""
for f, note in FOC:
    b = D["B"][str(f)]; rr = [l["ratio"] for l in b["legs"]]
    sweeprows += (f"<tr{' class=best' if f == 610 else ''}><td>{f} px</td><td>{note}</td><td>×{min(rr):.2f}–×{max(rr):.2f}</td>"
                  f"<td>{b['rmse']}</td><td>{b['max']}</td><td>{b['end']}</td><td>{b['best_rmse']}</td></tr>\n")

html = f"""<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><title>VO 飛行分析報告 2026-12-05 A</title>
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
.k {{ color: #777; font-weight: normal; font-size: 8pt; }}
.box {{ background: #F3F6FA; border-left: 4px solid #1F3A5F; padding: 6px 10px; margin: 6px 0; }}
.note {{ background: #FFF8E1; border-left: 4px solid #E0A800; padding: 5px 10px; margin: 6px 0; font-size: 9.5pt; }}
img {{ page-break-inside: avoid; width: 100%; margin: 4px 0 0 0; }}
.cap {{ font-size: 8.5pt; color: #555; margin: 0 0 8px 0; }}
ul {{ margin: 3px 0; padding-left: 18px; }} li {{ margin: 3px 0; }}
.facts td {{ border: none; padding: 1px 8px 1px 0; }} .facts td:first-child {{ color: #555; width: 22%; }}
.pb {{ page-break-before: always; }}
</style></head><body>
<h1>視覺里程計（VO）飛行分析報告 – 2026-12-05 第 A 趟</h1>
<div class=sub>雙鏡頭（cam0 166° 魚眼，固定安裝；cam1 77°，裝在雲台上）・VO 與 Pixhawk GPS 比對・三種姿態處理方法</div>

<div class=box><b>結論摘要：</b>本次最佳結果是 <b>cam1 搭配方法 A（純影像）</b>：位置 RMSE <b>{a1['rmse_m']} m</b>，終點誤差
<b>{a1['end_m']} m（總航程 {a1['gps_path_m']} m 的 {a1['end_pct']}%）</b>。
cam0 原本的航跡明顯偏移，主因是沿用 11/29 的焦距 705 px <b>太長約 17%</b>，每段航段都只量到 82–84%，誤差逐段累積；
改用 <b>610 px</b>（第 1 段長度比例剛好 1.00）後，cam0 方法 B 的最大誤差由 {B705['max']} m 降到 <b>{B610['max']} m</b>，RMSE 由 {B705['rmse']} m 降到 {B610['rmse']} m。
加入機身姿態（方法 B）對固定安裝的 cam0 效果最明顯：每秒位移誤差由 {a0['step_err_rms_m']} m 降到 {b0['step_err_rms_m']} m，是所有組合中最低。
cam1 的 B、C 都沒有勝過 A，因為雲台已讓鏡頭保持水平，而 cam1 每張約 3° 的指向晃動沒有反映在記錄的雲台角度中。<br>
<b>關鍵幀 VO（第 5 節）：</b>cam1 改用關鍵幀（每幀同時對多張舊關鍵幀配對，並有迴路閉合）後，RMSE 降到 <b>{kf['rmse_m']} m</b>
（巡航段 {kf['cruise_rmse_m']} m），與 cam0 關鍵幀（{k0b['rmse_m']} m）<b>並列本次最低</b>，每步誤差由 {a1['step_err_rms_m']} m 降到 {kf['step_err_rms_m']} m；
但需把焦距改為第 1 段校正的 1137 px（用 1211 px 時 RMSE {kf0['rmse_m']} m）。終點誤差仍以方法 A 的 {a1['end_m']} m 最小（關鍵幀 {kf['end_m']} m）。<br>
<b>關鍵幀移植到 cam0 魚眼（第 5.2 節）：</b>改用等距離魚眼模型、以 Pixhawk 姿態作傾斜先驗，並修正<b>主點偏移</b>
（約 ({PPX[0]:.0f}, {PPX[1]:.0f}) px，只用垂直爬升段校正、不用 GPS）後，cam0 RMSE 由方法 B 的 {b0['rmse_m']} m 降到 <b>{k0b['rmse_m']} m</b>
（最大 {k0b['max_m']} m、終點 {k0b['end_m']} m、每步誤差 {k0b['step_err_rms_m']} m），與 cam1 關鍵幀相當。
cam0 先前約 7 m 的偏移，就是這個主點偏移造成的：它在垂直爬升時就已經產生。</div>

<div class=note><b>雲台數值的使用方式：</b>cam0 沒有裝雲台，cam0 檔名中的雲台數值（GR/GP/GY）在所有分析中<b>一律不使用</b>；
cam0 只做方法 A、方法 B 與關鍵幀（第 5.2 節，使用機身姿態）。雲台數值只用在 cam1 的方法 C。<br>
<b>本版更新：</b>cam0 焦距由 705 px 改為 610 px（原因與焦距比較見第 4 節），所有 cam0 結果、圖表與影片均已重新產生；cam1 結果不變。新增第 5 節「關鍵幀 VO」（5.1 cam1、5.2 cam0 魚眼），回放影片也加入兩顆鏡頭的關鍵幀航跡（紅色粗線：cam1 實線、cam0 虛線）。</div>

<h2>1. 飛行與資料</h2>
<table class=facts>
<tr><td>照片</td><td>每顆鏡頭 219 張（shot 53–271），每秒 1 張，1280×720，曝光 1 ms，共 {T['t'][-1]:.0f} 秒</td></tr>
<tr><td>飛行剖面</td><td>垂直爬升到 50 m → 三邊形航線（約 2 m/s）→ 懸停 → 垂直下降回起降點</td></tr>
<tr><td>GPS 航程</td><td>總長 {a1['gps_path_m']} m（巡航高度段 {T['cum_g'][cr][-1] - T['cum_g'][cr][0]:.0f} m，shot {g('shot')[cr][0]}–{g('shot')[cr][-1]}）</td></tr>
<tr><td>航向</td><td>全程維持約 232°（無人機以側飛、倒飛方式飛完航線，沒有轉向）</td></tr>
<tr><td>姿態（巡航段）</td><td>機身 roll RMS {roll_b:.1f}°、pitch RMS {pitch_b:.1f}°；cam1 機身＋雲台 roll RMS {roll_res:.2f}°、pitch RMS {pitch_res:.1f}°；雲台從未到達極限</td></tr>
<tr><td>使用的高度</td><td>每張照片檔名中的 Pixhawk 相對高度（起降點上鏡頭離地另加 0.3 m）</td></tr>
</table>

<h2>2. 分析方法</h2>
<ul>
<li><b>特徵配對（三種方法共用）：</b>CLAHE ＋ RootSIFT、雙向比率測試、RANSAC 相似轉換、導引式再配對；cam0 遮蔽起落架。
兩顆鏡頭都是 218 組中 212 組配對成功，失敗的 6 組都在地面（shot 55–58、270–271，高度低於 1 m）。</li>
<li><b>方法 A – 純影像：</b>假設鏡頭垂直向下；位移取自影像的相似轉換，航向由影像旋轉逐張累加。</li>
<li><b>方法 B – 機身 roll/pitch/yaw：</b>每個配對點的光線先依機身姿態（含羅盤航向）旋轉，再與地面相交，
以消除傾斜；航向每張直接讀羅盤（不會累積漂移）。cam0、cam1 都做。</li>
<li><b>方法 C – 機身＋雲台：</b>同 B，但鏡頭旋轉 = 機身 × 雲台。<b>只用於 cam1</b>；cam0 沒有雲台，其檔名的雲台數值不使用。</li>
<li><b>鏡頭參數：</b>cam1 使用 11/29 校正的焦距 1211 px（本次未重新擬合）。cam0 使用 <b>610 px</b>，
取第 1 段直線航段（shot {k_c0}–{k_al}）長度比例 = 1.00 的值，其餘約 190 m 不參與。</li>
<li><b>對齊方式：</b>每組結果只用一個固定旋轉角（A：起始航向＋安裝角；B/C：鏡頭安裝偏航角），
<b>只用同一段第 1 段直線航段</b>擬合（60 m），其餘約 190 m 完全沒有參與擬合。爬升段不納入，因為垂直爬升時 GPS 飄移了約 1.7 m。</li>
</ul>

<div class=pb></div><h2>3. 結果</h2>
<table>
<tr><th>鏡頭</th><th>方法</th><th>配對成功</th><th>每步誤差 RMS (m)</th><th>RMSE (m)</th><th>最大 (m)</th><th>終點誤差 (m)</th><th>航段校正 RMSE<br>（比例）</th><th>最佳對齊 RMSE</th></tr>
{rows}</table>
<div class=cap>每步誤差 = 巡航段每 1 秒位移與 GPS 位移的差（雜訊程度）。航段校正 = 比例與旋轉都用第一段航段擬合。
最佳對齊 = 用整趟飛行擬合旋轉（樂觀上限）。cam0 焦距 610 px。</div>
<img src="{img('fig1_tracks_zh.png')}"><div class=cap>圖 1　VO 航跡與 GPS 比較。左：cam0（A、B，f 610 px）；右：cam1（A、B、C）。</div>
<img src="{img('fig2_error_zh.png')}"><div class=cap>圖 2　位置誤差隨飛行變化（灰色 = 高度）。</div>

<div class=pb></div><h2>4. cam0 航跡偏移的原因</h2>
<p>前一版（焦距 705 px）cam0 的航跡在第 3、4 段整段往內偏約 10 m。把航線分成 4 段，逐段比較 VO 與 GPS 的長度與方向：</p>
<table>
<tr><th>航段</th><th>GPS 長度</th><th>相對機頭方向</th><th>705 px 長度</th><th>705 px 方向</th><th>610 px 長度</th><th>610 px 方向</th><th>cam1 C（參考）</th></tr>
{legrows}</table>
<ul>
<li><b>主因：焦距 705 px 太長。</b>不論往前、側飛或倒飛，705 px 時每段都只量到 ×{min(r705):.2f}–×{max(r705):.2f}，
而且只用影像中心（偏離光軸 0–25°）的特徵點時比例也是 ×{BD['0-25']['scale']}，所以是焦距本身不對，不是方向性的變形。
第 1 段短了約 10 m、第 2 段再短約 12 m，西邊轉角因此落在實際位置東邊約 15 m，第 3、4 段就變成平行往內偏的線。
11/29 的 705 px 是用方法 A 求得的；在固定安裝的魚眼鏡頭上，方法 A 的傾斜雜訊很大，算出的焦距很可能有偏差。</li>
<li><b>修正：</b>取第 1 段長度比例 = 1.00 的焦距 610 px，套用到整趟飛行後其他三段也落在 ×{min(r610):.2f}–×{max(r610):.2f}，
等於得到獨立驗證；最大誤差由 {B705['max']} m 降到 {B610['max']} m（圖 5）。</li>
<li><b>剩下的誤差 – 羅盤航向：</b>第 3、4 段仍有約 +5° 的方向誤差。使用同一個羅盤的 cam1 方法 C 也有同向趨勢
（{D['C_cam1_legs'][0]['dir_deg']:+.1f}° → {D['C_cam1_legs'][3]['dir_deg']:+.1f}°），表示羅盤讀值在飛行中慢慢偏了約 4–6°；60 m 偏 5° 側向就差約 5 m。</li>
<li><b>剩下的誤差 – 魚眼邊緣：</b>偏離光軸 40–55° 的特徵點，比例只有 ×{BD['40-55']['scale']}（中心 ×{BD['0-25']['scale']}），
等距離魚眼模型在邊緣不準，需要完整的鏡頭校正。</li>
<li><b>後續發現（第 5.2 節）：</b>方法 B 在<b>爬升結束時</b>就已偏了約 7 m，原因是 cam0 的主點偏移約 ({PPX[0]:.0f}, {PPX[1]:.0f}) px。
這個偏移是 cam0 位置誤差的最大來源，比羅盤偏移影響更大。修正後的關鍵幀 VO 四段方向誤差都在 ±1.1° 以內。</li>
</ul>
<p><b>焦距比較（cam0 方法 B）：</b></p>
<table>
<tr><th>焦距</th><th>來源</th><th>四段長度比例</th><th>RMSE (m)</th><th>最大 (m)</th><th>終點 (m)</th><th>最佳對齊 RMSE</th></tr>
{sweeprows}</table>
<div class=cap>630–650 px 的 RMSE 比 610 px 略低，但四段都偏短 4–9%：航跡縮小剛好抵消了羅盤約 +5° 的航向偏移，是誤差互相抵消，
不是量得比較準，換一趟航向偏移不同的飛行就可能變差。因此採用讓距離量對的 610 px。每步誤差不受焦距影響（約 0.4 m）。</div>
<img src="{img('fig5_cam0_focal_zh.png')}"><div class=cap>圖 5　cam0 方法 B：焦距 705 px 與 610 px 的航跡及每段長度比例。</div>

<div class=pb></div><h2>5. 關鍵幀 VO</h2>
<h3>5.1 cam1（雲台）</h3>
<p>方法 A/B/C 都是「逐張配對」：每張只和前一張比，每一步的誤差都會直接累加。關鍵幀 VO（<code>kf_vo.py</code>）改為：</p>
<ul>
<li>每張新照片同時對<b>最多 3 張關鍵幀</b>配對（約每 10 張存一張關鍵幀），用多組量測聯合解出位置，單張配對的雜訊被平均掉；</li>
<li>加入<b>傾斜先驗</b>（σ 8°）：鏡頭在雲台上接近垂直，限制解出的傾角，避免 RANSAC 把傾斜誤當成位移；</li>
<li><b>迴路閉合</b>：飛回曾經拍過的地方時，可直接和很久以前的關鍵幀配對（本次 shot {loop_sh[0]}–{loop_sh[-1]}，共 {len(loop_sh)} 張回到起飛區上空），把累積誤差拉回來。</li>
</ul>
<p>評估方式與 A/B/C 完全相同：逐張即時處理、高度取自檔名、不使用 GPS；只用第 1 段直線航段擬合一個旋轉角。</p>
<table>
<tr><th>cam1 方法</th><th>每步誤差 RMS (m)</th><th>RMSE (m)</th><th>巡航段 RMSE (m)</th><th>最大 (m)</th><th>終點誤差 (m)</th><th>最佳對齊 RMSE</th></tr>
{kfrows}</table>
<div class=cap>失敗 {kf['fail']} 張，全部在地面（高度低於 1 m）。每張處理時間中位數約 {kf['ms_median']:.0f} ms（PC）。</div>
<p><b>分段誤差 RMSE (m)：</b></p>
<table>
<tr><th>區段</th><th>A 純影像</th><th>C ＋機身＋雲台</th><th>關鍵幀 f 1137</th><th>關鍵幀 f 1137，無迴路閉合</th></tr>
{segrows}</table>
<ul>
<li><b>四段巡航航段全部明顯改善：</b>由 A 的約 3 m 降到 1.2–2.1 m。每步誤差從 {a1['step_err_rms_m']} m 降到 {kf['step_err_rms_m']} m，
說明第 6 節提到的「cam1 每張約 3° 指向晃動」在多張關鍵幀聯合求解下大部分被平均掉。</li>
<li><b>焦距：</b>使用 11/29 的 1211 px 時，關鍵幀航跡整體長了約 {(kf0['legcal_scale'] - 1) * 100:.0f}%（第 1 段比例 ×{kf0['legcal_scale']}），RMSE {kf0['rmse_m']} m；
改用第 1 段校正的 1137 px 後比例 ×{kf['legcal_scale']}。11/29 的關鍵幀測試同樣偏好較短的焦距（約 1170 px），
表示關鍵幀解法（含傾斜先驗）與逐張相似轉換對焦距的「有效值」不同，兩者需各自校正。</li>
<li><b>迴路閉合：</b>關閉後整體 RMSE 由 {kf['rmse_m']} 升到 {kfn['rmse_m']} m，迴路閉合區段（懸停＋下降）由
{seg_rm(KF['cam1_f1137']['err'])[4]:.2f} 升到 {seg_rm(KF['cam1_f1137_noloop']['err'])[4]:.2f} m；但終點誤差反而略小（{kfn['end_m']} m），本次航程短，效益有限。</li>
<li><b>懸停＋下降段</b>是關鍵幀唯一不如 A 的區段（{seg_rm(KF['cam1_f1137']['err'])[4]:.2f} 對 {seg_rm(T['res']['A_cam1']['err'])[4]:.2f} m）：
低空時影像比例變化快，關鍵幀之間的重疊下降。</li>
</ul>
<img src="{img('fig6_kf_cam1_zh.png')}"><div class=cap>圖 6　cam1 關鍵幀 VO（f 1137 與 1211 px）與方法 A、C 的航跡及誤差比較（淡紅底 = 迴路閉合區間）。</div>

<div class=pb></div><h3>5.2 cam0 魚眼（固定安裝）</h3>
<p>移植到 cam0 需要三項改動（<code>kf_vo.py</code> 新增 <code>lens="equidist"</code>，cam1 的針孔模型行為不變）：</p>
<ul>
<li><b>等距離魚眼投影</b>（r = f·θ，f 610 px），只用偏離光軸 55° 以內的特徵點並遮蔽起落架；重投影誤差與 RANSAC 門檻都在魚眼像素空間計算，
避免邊緣點在切平面上被過度放大。</li>
<li><b>傾斜先驗改用 Pixhawk roll/pitch</b>（σ 1°）：cam0 隨機身傾斜，不能像 cam1 一樣假設垂直向下。
若沿用 cam1 的「垂直向下」先驗，166° 鏡頭的傾斜與平移幾乎無法區分，RMSE 為 {K0['cam0_f610']['summ']['rmse_m']} m。</li>
<li><b>主點偏移校正（只用垂直爬升段）：</b>加入姿態先驗後，四段航段的長度與方向都已正確，但航跡在<b>爬升時</b>就偏了約 7 m（每爬升 1 m 偏約 0.15 m）。
這是光軸位置估錯的特徵。假設「垂直爬升時沒有水平移動」，用 shot 59–75 的爬升段（7 → 50 m）求出讓 VO 水平位移歸零的修正量，
<b>過程中不使用 GPS</b>。</li>
</ul>
<table>
<tr><th>cam0 方法（f 610 px）</th><th>shot 75 誤差 (m)</th><th>四段長度比例</th><th>四段方向誤差</th><th>每步誤差 (m)</th><th>RMSE (m)</th><th>最大 (m)</th><th>終點 (m)</th></tr>
{kf0rows}</table>
<div class=cap>shot 75 = 爬升結束、開始巡航。其中約 1.5 m 是 GPS 本身在低空（shot 56–59）的跳動，VO 無法也不應追上。</div>
<ul>
<li><b>修正方式選主點偏移，不選安裝傾角：</b>兩者都能讓爬升偏移歸零。但用安裝傾角（{tilt_mag:.1f}°）時，側飛與倒飛的第 2、3 段出現約 −4° 的方向誤差
（傾角會隨機身姿態一起轉動）；主點偏移則讓四段方向都在 ±1.1° 以內、長度 ×0.98–×1.00。
偏移主要在垂直方向（{PPX[1]:.0f} px），符合 IMX219 的 1280×720 模式從感光元件裁切一條帶狀區域、而該區域沒有對準鏡頭光軸的情況。
這也解釋了第 6 節「cam1 與 cam0 平均指向相差約 {X['const_deg']}°」，以及方法 B 在爬升段同樣約 7 m 的偏移。</li>
<li><b>迴路閉合在 cam0 上反而略差</b>（{k0p['rmse_m']} 對 {k0b['rmse_m']} m）：魚眼在 50 m 高度的覆蓋範圍約 70 m，
整趟巡航都會參考到爬升時的舊關鍵幀，而那些關鍵幀的地面座標精度較低。cam0 建議關閉迴路閉合，或只把巡航高度的關鍵幀當作迴路閉合參考。</li>
<li><b>雜訊最低：</b>每步誤差 {k0b['step_err_rms_m']} m，是所有鏡頭與方法中最低，比方法 B（{b0['step_err_rms_m']} m）更好。</li>
</ul>
<img src="{img('fig7_kf_cam0_zh.png')}"><div class=cap>圖 7　cam0 關鍵幀 VO 與方法 B。方塊 = 巡航開始時（shot 75）的位置：未修正主點時，偏移在爬升中就已產生。</div>

<div class=pb></div><img src="{img('fig3_step_attitude_zh.png')}"><div class=cap>圖 3　各鏡頭、各方法的每步誤差，以及記錄的機身與雲台角度。</div>
<img src="{img('fig4_heading_zh.png')}"><div class=cap>圖 4　航向：方法 A 由影像旋轉累加（漂移 cam1 {a1['head_drift_end_deg']}°、cam0 {a0['head_drift_end_deg']}°）；B/C 使用羅盤。</div>

<div class=pb></div><h2>6. 發現</h2>
<ul>
<li><b>關鍵幀是本次最有效的改進：</b>不需要任何姿態資料，只改變配對方式（多張關鍵幀＋迴路閉合），cam1 RMSE 由 {a1['rmse_m']} 降到 {kf['rmse_m']} m（−{100 * (1 - kf['rmse_m'] / a1['rmse_m']):.0f}%），
效果遠大於加入機身或雲台角度（B/C）。前提是焦距要針對關鍵幀解法校正（第 5 節）。</li>
<li><b>cam0 的大偏移來自主點偏移，不是 VO 方法本身：</b>修正約 ({PPX[0]:.0f}, {PPX[1]:.0f}) px 的主點偏移後，cam0 關鍵幀 RMSE {k0b['rmse_m']} m，與 cam1 關鍵幀（{kf['rmse_m']} m）相當，
每步雜訊更低。固定安裝的魚眼＋Pixhawk 姿態，可以達到與雲台鏡頭相同的精度。</li>
<li><b>機身姿態對固定鏡頭有效：</b>cam0 使用方法 B 後，每步雜訊下降 {100 * (1 - b0['step_err_rms_m'] / a0['step_err_rms_m']):.0f}%
（{a0['step_err_rms_m']} → {b0['step_err_rms_m']} m），是所有組合中最低，航向也不再漂移。cam0 方法 B 的位置誤差（RMSE {b0['rmse_m']} m）主要來自主點偏移造成的爬升段偏移（第 5.2 節），其次是羅盤航向偏移（第 4 節）。</li>
<li><b>cam1 焦距獲得驗證：</b>第一段航段擬合的比例為 ×{min(sc1)}–×{max(sc1)}，11/29 的數值（1211 px）可直接沿用到本次飛行。</li>
<li><b>雲台鏡頭：C 優於 B，但都沒有勝過 A。</b>把機身傾斜套用在雲台鏡頭上（B）在物理上不正確，反而增加雜訊（RMSE {b1['rmse_m']} m）；
加上雲台角度（C）抵消了大部分（{c1['rmse_m']} m），但鏡頭本來就已經水平，可以修正的部分很少。</li>
<li><b>雲台回報的是補償值，而非實際指向：</b>雲台 roll 正好等於負的機身 roll（兩者相加 RMS 只有 {roll_res:.2f}°），實際馬達做不到這麼精準，
因此回報值很可能是補償指令。以同一張 shot 的 cam1 與 cam0 互相比對（{X['n']} 組），在 50 m 高度仍有沿航向 {X['along_std']} m、垂直航向 {X['cross_std']} m 的散佈，
代表鏡頭實際指向每張相差約 3°。這個散佈在兩個方向差不多大，懸停時也存在，所以不是時間誤差（兩鏡頭平均時間差只有 {X['dt_s']} s）。
它不會累積成位置誤差，但決定了 cam1 每步 2.6–3.4 m 的雜訊。另外 cam1 的平均指向與 cam0 相差約 {X['const_deg']}°（地面上固定偏移約 {X['const_m']} m）。</li>
<li><b>方法 A 的航向漂移是長航程的主要風險：</b>累加航向漂移了 {a1['head_drift_end_deg']}°（cam1）與 {a0['head_drift_end_deg']}°（cam0），
大部分發生在開始巡航的那一下（shot 約 80）。本次被航段對齊吸收，所以沒有影響 A 的結果；
但在有轉向的較長航程中，這類漂移預期會變大，B/C 讀羅盤就能避免。不過羅盤本身也會偏移（本次約 4–6°，下降段還有 ±10° 的跳動，見圖 4）。</li>
</ul>

<h2>7. 建議</h2>
<ul>
<li>即時系統（<code>live_vo_gps.py</code>）優先採用<b>關鍵幀 VO</b>；焦距暫用 1137 px，並在下一趟飛行用第 1 段航段再驗證一次，
確認焦距偏差是穩定的（11/29 約 1170 px、本次 1137 px）。</li>
<li>cam0 關鍵幀可直接用於即時系統：參數為 f 610 px、主點偏移 ({PPX[0]:.0f}, {PPX[1]:.0f}) px、Pixhawk 姿態先驗 σ 1°、關閉迴路閉合。
每次起飛的垂直爬升可順便檢查主點偏移，例如爬升時 VO 水平漂移超過 1 m 就發出警告。</li>
<li>用棋盤格做一次正式的 <b>cam0 魚眼校正</b>（OpenCV fisheye 模型，含 k1–k4 畸變係數），<b>一定要包含主點 (cx, cy)</b>，
確認本次估出的主點偏移（約 {PPX[1]:.0f} px 垂直）。也要確認拍照程式使用的感光元件模式與裁切區域固定不變，因為換模式主點就會變。
在那之前 cam0 焦距先用 <b>610 px</b>，不要再用 705 px。</li>
<li>把主點修正也套用到方法 B（<code>vo_methods.py</code>）與即時用的 cam0 管線。</li>
<li>飛一趟<b>較長、且有實際轉向</b>的航線。本次航向固定不變，把 cam1 的累加航向換成羅盤航向（垂直投影位移＋羅盤航向）
並沒有改善（RMSE 3.47 m 對 {a1['rmse_m']} m）；羅盤航向的價值要在 A 真的發生漂移的飛行中才看得出來。同時建議檢查羅盤校正。</li>
<li>檢查<b>雲台</b>是否有振盪或振動；或改為把 cam1 固定安裝並使用方法 B，本次已證明方法 B 在固定鏡頭上效果良好。</li>
<li>拍照程式（維護性修正）：相機 appsink 只有 <code>drop=True</code> 沒有 <code>max-buffers=1</code>，有取到舊影格的風險。
本次並非誤差原因，但建議修正。</li>
</ul>
<div class=cap style="margin-top:10px">檔案：flight_analysis_20261205A/ – VO_result_20261205A.csv（逐張結果）、VO_summary_20261205A.csv、
VO_anim_20261205A_zh.mp4（中文回放影片，含 cam0/cam1 關鍵幀航跡）、fig1–7_zh、scripts/（vo_pairs.py、vo_methods.py、cam0_diag.py、cross_cam.py、
kf_run.py、kf_cam0_tilt.py（爬升段主點／傾角校正）、kf_plot_zh.py、kf_plot0_zh.py、plots_zh.py、animate_zh.py、make_report_zh.py）；
關鍵幀程式 gpsless_VO_image/kf_vo.py（新增魚眼模型與姿態先驗）。</div>
</body></html>"""

html = re.sub(r"(?<=[^\x00-\x7f])\n(?=\S)", "", html)      # CJK line breaks in the source would print as spaces
hp = os.path.join(OUT, "report_20261205A_zh.html"); pdf = os.path.join(OUT, "VO_飛行分析報告_20261205A.pdf")
open(hp, "w", encoding="utf-8").write(html)
edge = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
tmp = os.path.join(OUT, "_tmp_report_zh.pdf")
subprocess.run([edge, "--headless", "--disable-gpu", "--no-pdf-header-footer", f"--print-to-pdf={tmp}", "file:///" + hp.replace("\\", "/")],
               check=True, timeout=120)
try:                                   # the old PDF may be open in a viewer (locked): then keep a suffixed copy
    os.replace(tmp, pdf)
except OSError:
    pdf = pdf[:-4] + "_new.pdf"; os.replace(tmp, pdf)
print("wrote", pdf, os.path.getsize(pdf))
