import json, os
import numpy as np
from docx import Document
from docx.shared import Pt, Cm, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.oxml.ns import qn
from docx.oxml import OxmlElement

HERE = os.path.dirname(os.path.abspath(__file__)); D = os.path.dirname(HERE)
T = json.load(open(os.path.join(HERE, "traj.json")))
S = {s["variant"]: s for s in T["summ"]}
baro = np.array(T["baro"]); gps = np.array(T["gps"]); meta = T["meta"]; n = len(meta)
cr = np.where(baro > 48)[0]
c0, c1, fu = S["cam0_baro_calib"], S["cam1_baro_calib"], S["fused_baro_calib"]

doc = Document()
st = doc.styles["Normal"]; st.font.name = "Calibri"; st.font.size = Pt(10.5)
st.element.rPr.rFonts.set(qn("w:eastAsia"), "Microsoft JhengHei")
for name in ["Heading 1", "Heading 2", "Heading 3", "Title"]:
    s = doc.styles[name]; s.element.get_or_add_rPr().get_or_add_rFonts().set(qn("w:eastAsia"), "Microsoft JhengHei")
    s.font.color.rgb = RGBColor(0x1F, 0x3A, 0x5F)
sec = doc.sections[0]; sec.left_margin = sec.right_margin = Cm(2.0); sec.top_margin = sec.bottom_margin = Cm(2.0)


def shade(cell, hexcolor):
    tcPr = cell._tc.get_or_add_tcPr()
    sh = OxmlElement("w:shd"); sh.set(qn("w:val"), "clear"); sh.set(qn("w:color"), "auto"); sh.set(qn("w:fill"), hexcolor); tcPr.append(sh)


def table(headers, rows, widths=None, hl_rows=()):
    t = doc.add_table(rows=1, cols=len(headers)); t.style = "Table Grid"; t.alignment = WD_TABLE_ALIGNMENT.CENTER
    for i, h in enumerate(headers):
        c = t.rows[0].cells[i]; c.text = ""; r = c.paragraphs[0].add_run(h); r.bold = True; r.font.size = Pt(9.5)
        r.font.color.rgb = RGBColor(0xFF, 0xFF, 0xFF); shade(c, "1F3A5F")
    for j, row in enumerate(rows):
        cells = t.add_row().cells
        for i, v in enumerate(row):
            cells[i].text = ""; r = cells[i].paragraphs[0].add_run(str(v)); r.font.size = Pt(9.5)
            if j in hl_rows: shade(cells[i], "E2F0D9"); r.bold = True
    if widths:
        for row in t.rows:
            for i, w in enumerate(widths): row.cells[i].width = Cm(w)
    doc.add_paragraph()
    return t


def para(text, bold=False, size=None, color=None):
    p = doc.add_paragraph(); r = p.add_run(text); r.bold = bold
    if size: r.font.size = Pt(size)
    if color: r.font.color.rgb = RGBColor(*color)
    return p


def bullet(text, level=0):
    p = doc.add_paragraph(style="List Bullet" if level == 0 else "List Bullet 2")
    if "：" in text and text.index("：") < 30:
        a, b = text.split("：", 1); r = p.add_run(a + "："); r.bold = True; p.add_run(b)
    else:
        p.add_run(text)
    return p


def fig(path, caption, w=16.5):
    doc.add_picture(path, width=Cm(w)); doc.paragraphs[-1].alignment = WD_ALIGN_PARAGRAPH.CENTER
    p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = p.add_run(caption); r.italic = True; r.font.size = Pt(9); r.font.color.rgb = RGBColor(0x55, 0x55, 0x55)


# ---------------- cover ----------------
doc.add_heading("雙鏡頭視覺里程計 (VO) 飛行測試分析報告（含 GPS 真值比對）", 0)
para("測試日期：2026-11-29　｜　機體：F450 + Jetson Orin Nano + Pixhawk　｜　鏡頭：IMX219 ×2 (cam0 166°、cam1 77°)", size=10, color=(0x55, 0x55, 0x55))

doc.add_heading("一、摘要", 1)
for t in [
    f"本次飛行 1 趟（巡航 50 m），兩顆鏡頭各 {n} 張相片（shot {meta[0]['shot']}–{meta[-1]['shot']}，每秒 1 張）。與 11/21 最大的不同是：檔名記錄了 Pixhawk 的 GPS 位置與相對高度，因此 (1) 高度直接採用 Pixhawk 值，不再由影像推估；(2) 第一次可以用 GPS 真值檢驗 VO 的實際精度。",
    f"影像配對非常成功：兩顆鏡頭皆 {c1['ok']}/{c1['pairs']} 對成功（11/21 cam1 只有 116/138）。本次場地有道路、步道、停車場等豐富紋理，且巡航速度僅約 1.9 m/s。",
    f"重要發現 ①　焦距參數偏差：以 GPS 比對，VO 位移比實際長 cam1 約 {c1['scale_k']} 倍、cam0 約 {c0['scale_k']} 倍。推斷 1280×720 拍攝模式會裁切感光元件，實際視角比規格（77° / 166°）窄。11/21 報告的距離數字也同樣偏大約 20–30%。",
    "重要發現 ②　機身姿態晃動：逐張比對時，VO 每步位移約為 GPS 的 2 倍。這主要是機身俯仰／滾轉造成的假位移（50 m 高度時傾斜 1° ≈ 0.9 m），會讓路徑長度膨脹，但前後大致互相抵消，對淨位置的影響較小。",
    "重要發現 ③　航向累積誤差是目前最大的誤差來源：飛機在航線轉角處每秒轉向 40–60°（一次轉彎在 2 秒內轉約 95–115°），兩顆鏡頭在每個大轉彎累計相差約 10–15°。轉角一錯，之後整段航跡都會跟著偏轉。",
    f"精度（焦距校正後、Pixhawk 高度、僅用起始段對齊方向）：cam1 位置 RMSE {c1['init_rmse_m']} m、終點誤差 {c1['init_end_m']} m（飛行距離的 {c1['init_end_pct']}%）；"
    f"雙鏡頭平均融合 RMSE {fu['init_rmse_m']} m、最大誤差 {fu['init_max_m']} m；cam0 單獨 RMSE {c0['init_rmse_m']} m，明顯較差。",
    "獨立驗證（4.5 節）：模擬 GPS 在 shot 146 失效、VO 從當下 GPS 位置接手，後半段只用前半段算出的校正係數。cam0 RMSE 由 15.1 降到 9.3 m、cam1 由 13.9 降到 11.6 m，證實校正係數在沒看過的資料上仍有效；GPS 失效 60 秒後誤差約 10–19 m。",
    "最優先建議：拍照時同步記錄 Pixhawk 的姿態（roll / pitch / yaw）。有了羅盤航向，就能消除最大的航向累積誤差；有了俯仰／滾轉，就能補償晃動造成的假位移。",
]:
    bullet(t)

# ---------------- data ----------------
doc.add_heading("二、測試資料", 1)
dur = (np.datetime64(meta[-1]["time"]) - np.datetime64(meta[0]["time"])).astype(int)
table(["項目", "內容"], [
    ["資料夾", "photo_obtained/20261129_result/（cam0、cam1 子資料夾）"],
    ["檔名格式", "PHOTO_<時間>_<序號>_<cam>_<緯度>_<經度>_<相對高度>m.png"],
    ["相片數 / 時間", f"每顆鏡頭 {n} 張，shot {meta[0]['shot']}–{meta[-1]['shot']}，{meta[0]['time'][11:]} – {meta[-1]['time'][11:]}（{dur} 秒）"],
    ["Pixhawk 相對高度", f"巡航段 shot {meta[cr[0]]['shot']}–{meta[cr[-1]]['shot']}，平均 {baro[cr].mean():.2f} m，標準差 {baro[cr].std():.2f} m"],
    ["GPS 航線", f"四邊形航線，GPS 路徑長 {c1['gps_path_m']} m，最遠離家 {np.linalg.norm(gps, axis=1).max():.1f} m，降落點距起飛點 {c1['gps_closure_m']} m"],
    ["巡航地速（GPS）", f"中位數 {np.median(np.linalg.norm(np.diff(gps, axis=0), axis=1)[cr[:-1]]):.2f} m/s，最大 {np.linalg.norm(np.diff(gps, axis=0), axis=1).max():.2f} m/s"],
    ["曝光設定", "曝光 1 ms 固定，gain 1–10.6×，TNR 關閉"],
    ["飛行日誌", "photo_capture_dualcam_GPS_20261129_111606.log（記錄到第 179 張後中斷，但檔名已含完整資料，不影響分析）"],
], widths=[4, 13])

# ---------------- method ----------------
doc.add_heading("三、計算方法", 1)
for t in [
    "影像比對：與 11/21 完全相同。灰階 + CLAHE、SIFT（6000 點）+ RootSIFT、Lowe ratio 0.8 + 雙向一致、RANSAC 相似轉換 + 引導式再比對。",
    "cam0 起落架遮罩（新）：本次腳架位置與 11/21 不同（佔畫面左下與右下約 22%），重新手繪遮罩（scripts/mask_cam0.png）。cam1 畫面內無機身，不遮罩。",
    "高度（新）：每張相片位移 = 影像平移量 × 該張的 Pixhawk 相對高度（+0.3 m 相機離地高）。同時保留 11/21 的「純影像推算高度」方法做對照。",
    "GPS 真值：把經緯度換算成以起飛點為原點的東 / 北公尺座標（ENU）。",
    f"方向對齊：VO 座標系是「第一張影像的方向」，要旋轉一個角度才能和地圖對齊。主要結果只用 GPS 航跡的前 {30} m（到 shot {meta[T['k_align']]['shot']}）決定這個角度，相當於實務上用起飛時的羅盤航向對齊；另外提供「全程最佳對齊」作為理論上限。",
    "焦距校正（新）：用前半段飛行（shot 43–145）的 GPS，比較 20 秒區間內 VO 與 GPS 的淨位移，取中位數作為校正係數，再套用到整段飛行。後半段（shot 146–248）沒有參與校正，可當作獨立驗證。",
    "雙鏡頭融合（新）：11/21 的「cam1 為主、cam0 補位」方式在本次等於只用 cam1（兩顆鏡頭失敗的是同一對相片）。本次改成兩顆鏡頭各自校正後，逐步把位移取平均（cam0 先旋轉到 cam1 的座標系）。",
]:
    bullet(t)

# ---------------- results ----------------
doc.add_heading("四、計算結果", 1)
doc.add_heading("4.1 統計總表（Pixhawk 高度）", 2)
rows, order = [], [("cam0_baro_nominal", "cam0 166°", "未校正"), ("cam0_baro_calib", "cam0 166°", f"÷{c0['scale_k']}"),
                    ("cam1_baro_nominal", "cam1 77°", "未校正"), ("cam1_baro_calib", "cam1 77°", f"÷{c1['scale_k']}"),
                    ("fused_baro_calib", "融合 (平均)", "各自校正")]
for v, cam, k in order:
    s = S[v]
    rows.append([cam, k, f"{s['ok']}/{s['pairs']}", s["vo_path_m"], s["init_rmse_m"], s["init_rmse_2nd_half_m"], s["init_max_m"],
                 f"{s['init_end_m']} ({s['init_end_pct']}%)", s["best_rmse_m"]])
table(["鏡頭", "焦距", "配對成功", "VO 路徑(m)", "RMSE(m)", "驗證段RMSE", "最大誤差", "終點誤差 m (%)", "最佳對齊RMSE"], rows,
      widths=[2.0, 1.7, 1.7, 1.8, 1.6, 1.9, 1.7, 2.6, 2.0], hl_rows=(3, 4))
para(f"GPS 路徑長 {c1['gps_path_m']} m。RMSE / 最大 / 終點誤差皆為「起始段對齊」；「最佳對齊 RMSE」為理論上限。VO 路徑長遠大於 GPS 是機身晃動造成的鋸齒（見 4.4）。", size=9, color=(0x55, 0x55, 0x55))

doc.add_heading("4.2 VO 航跡圖（Pixhawk 高度、焦距已校正）", 2)
para("每張圖：左側為 VO 航跡（顏色代表相片序號、每 10 張標示序號），灰色粗線為 GPS 真值，細灰線連接同一張相片的 VO 與 GPS 位置（即誤差）。右上為高度剖面，右下為位置誤差隨時間的變化，虛線左側為校正段、右側為驗證段。")
fig(os.path.join(D, "VO_path_F3_cam1.png"), "圖 1　cam1 (77°)")
fig(os.path.join(D, "VO_path_F3_cam0.png"), "圖 2　cam0 (166° 廣角)")
fig(os.path.join(D, "VO_path_F3_fused.png"), "圖 3　雙鏡頭融合（平均）")
fig(os.path.join(D, "VO_3D_F3.png"), "圖 4　三維航跡（含高度）", w=15)
fig(os.path.join(D, "VO_compare_20261129.png"), "圖 5　方法比較：(a) 三種 VO 與 GPS (b) 焦距校正前後 (c) 誤差隨時間 (d) 累積航向")

doc.add_heading("4.3 高度：Pixhawk vs 純影像推算", 2)
va0 = np.array(T["res"]["cam0_vision_calib"]["alt"]); va1 = np.array(T["res"]["cam1_vision_calib"]["alt"])
for t in [
    f"Pixhawk 相對高度在巡航段非常穩定（{baro[cr].mean():.1f} ± {baro[cr].std():.2f} m）。",
    f"11/21 的純影像推算高度在巡航段與 Pixhawk 最多相差 cam1 {np.abs(va1[cr] - baro[cr]).max():.1f} m、cam0 {np.abs(va0[cr] - baro[cr]).max():.1f} m（圖 1、2 右上虛線）。由此可證實 11/21 報告中「巡航段高度起伏 ±15 m」主要是推算誤差，不是真實高度變化。",
    f"以軌跡誤差來看，「融合 + 純影像高度」的 RMSE（{S['fused_vision_calib']['init_rmse_m']} m）反而比「融合 + Pixhawk 高度」（{fu['init_rmse_m']} m）低。這是因為高度誤差剛好抵消了部分航向誤差，屬於巧合，不代表影像高度比較準。只有一趟飛行，無法據此下結論，建議仍以 Pixhawk 高度為準。",
]:
    bullet(t)

doc.add_heading("4.4 結果解讀", 2)
for t in [
    "航跡形狀：VO 正確還原了四邊形航線的四段與轉角位置。起飛、爬升到第一個轉角（shot 43–98）cam1 誤差都在 10 m 以內。",
    "誤差在轉角處跳升：圖 1 右下的誤差曲線在 shot 約 100 與 135 突然上升，正好是兩個大轉彎。圖 5(d) 顯示兩鏡頭量到的航向差也是在這兩處跳升（約 10° 與 15°）。轉彎時每秒轉 40–60°，相鄰相片間機身同時旋轉又平移，旋轉角估計誤差變大。",
    "鋸齒狀軌跡：逐張位移約為 GPS 的 2 倍，但 20 秒區間的淨位移只差 1.2–1.3 倍（校正前），代表大部分是可抵消的姿態晃動，不是持續累積的誤差。",
    f"cam0 較差的原因：除了焦距偏差較大（{c0['scale_k']}），魚眼鏡頭只使用理論等距離模型，影像邊緣的幾何誤差會影響旋轉角估計。兩鏡頭航向差在第二個轉角（shot 135）後擴大到 30° 以上、到降落時約 40°；以 GPS 判斷偏掉的主要是 cam0，因此 cam0 後半段整體偏轉（圖 5a 紅線）。",
    "焦距校正的效果：校正後 cam1 的 RMSE 從 22.7 m 降到 17.8 m、終點誤差從 19.1 m 降到 16.0 m。校正係數只用前半段飛行求得，後半段也同樣改善，表示這個係數可以沿用到之後的飛行（只要拍攝模式不變）。",
]:
    bullet(t)

doc.add_heading("4.5 獨立驗證：shot 146 重設到 GPS，只驗證後半段", 2)
RV = json.load(open(os.path.join(HERE, "reset.json"))); rv = {r["variant"]: r for r in RV["rows"]}
para("4.1 的「驗證段 RMSE」雖然沒有用後半段來算係數，但後半段的誤差仍包含前半段累積下來的偏差，不是乾淨的後半段精度。"
     "因此另外模擬「GPS 在 shot 146 失效」的情境：")
for t in [
    "重設：shot 146 時把 VO 位置設為當下的 GPS 位置；方向用重設前 10 張（shot 136–146）的 GPS 航跡決定。之後 VO 完全獨立推算，不再使用任何 GPS。",
    "校正係數：只用前半段（shot 43–145）算出的係數（cam1 1.205、cam0 1.323）。後半段的 GPS 只用來評分。",
    f"後半段內容：GPS 飛行距離 {RV['gps_dist_2nd']:.0f} m、{RV['dur_2nd']:.0f} 秒，包含巡航（shot 146–204）與降落（shot 204–248）。",
]:
    bullet(t)
order = [("cam0_baro_nominal", "cam0 未校正"), ("cam0_baro_calib", "cam0 校正"), ("cam1_baro_nominal", "cam1 未校正"),
         ("cam1_baro_calib", "cam1 校正"), ("fused_baro_calib", "融合 校正")]
table(["組合", "RMSE (m)", "最大 (m)", "終點誤差 m (%)", "30 秒後", "60 秒後", "方向理想時 RMSE", "不重設 RMSE"],
      [[lab, rv[v]["rmse"], rv[v]["max"], f"{rv[v]['end']} ({rv[v]['end_pct']}%)", rv[v]["e30"], rv[v]["e60"], rv[v]["best_rmse"], rv[v]["noreset_rmse"]]
       for v, lab in order], widths=[2.4, 1.7, 1.6, 2.7, 1.5, 1.5, 2.8, 2.2], hl_rows=(1, 3))
para("「方向理想時 RMSE」= 重設方向改用後半段 GPS 求得的最佳角度（理論上限，實務做不到），用來區分「方向誤差」與「VO 本身誤差」。", size=9, color=(0x55, 0x55, 0x55))
fig(os.path.join(D, "VO_reset_validation_20261129.png"), "圖 6　shot 146 重設後，後半段 VO 與 GPS 比對")
for t in [
    f"焦距校正係數在沒看過的資料上仍然有效：cam0 RMSE {rv['cam0_baro_nominal']['rmse']} → {rv['cam0_baro_calib']['rmse']} m，cam1 {rv['cam1_baro_nominal']['rmse']} → {rv['cam1_baro_calib']['rmse']} m。",
    f"GPS 失效後的實用精度：大約 30 秒後誤差 8–13 m、60 秒後 10–19 m（依鏡頭而定）。",
    f"重設時的方向是關鍵：cam1 若方向理想，RMSE 可降到 {rv['cam1_baro_calib']['best_rmse']} m；實際用 10 張 GPS 航跡估方向偏了約 {abs(rv['cam1_baro_calib']['head_deg'] - rv['cam1_baro_calib']['head_best_deg']):.0f}°，誤差就翻倍。這再次說明記錄羅盤航向的重要性。",
    "方向視窗的選擇（敏感度）：方向視窗若包含 shot 133–135 的大轉彎，cam1 結果會明顯變差（N = 20 時 RMSE 23.6 m）。本節採用 N = 10（轉彎結束後）。下表列出各種視窗長度的結果，供判斷這個選擇的影響：",
]:
    bullet(t)
table(["方向視窗", "GPS 航跡長", "cam0 校正 RMSE / 終點", "cam1 校正 RMSE / 終點", "融合 RMSE / 終點"], [
    ["5 張 (141–146)", "10.0 m", "8.3 / 7.6", "13.7 / 18.7", "13.7 / 14.0"],
    ["8 張 (138–146)", "14.8 m", "9.9 / 6.4", "11.2 / 15.2", "14.7 / 15.6"],
    ["10 張 (136–146) ← 採用", "17.5 m", "9.3 / 5.5", "11.6 / 15.8", "14.6 / 15.5"],
    ["12 張 (134–146)", "19.5 m", "9.7 / 6.2", "12.8 / 17.6", "14.6 / 15.5"],
    ["15 張 (131–146)，含轉彎", "17.8 m", "8.9 / 4.9", "20.4 / 27.4", "13.5 / 13.6"],
    ["20 張 (126–146)，含轉彎", "16.5 m", "10.7 / 7.6", "23.6 / 31.6", "12.9 / 12.7"],
], widths=[4.4, 2.2, 3.6, 3.6, 3.4], hl_rows=(2,))
for t in [
    "後半段 cam0 反而比 cam1 好：後半段飛機幾乎沒有轉機頭（航向圖在 shot 135 之後是平的），cam0 最大的弱點「轉彎時航向誤差大」沒有出現；而 cam0 視野大、特徵點分布廣，直線飛行時位移估計較穩。cam0 的終點誤差 5.5 m 有部分是降落段誤差剛好抵消（圖 6 右，shot 210–230 誤差下降），應以 RMSE 9.3 m 為準。",
    "融合在後半段沒有優於單鏡頭：兩鏡頭的方向估計各自有偏差，取平均後方向仍偏約 9°。融合的效益主要在前半段（有大轉彎時兩鏡頭誤差可互相抵消），需要更多飛行資料才能確定最佳融合方式。",
    "限制：後半段只有約 58 秒巡航、一個不轉機頭的航線轉角，條件比前半段簡單；且仍是同一趟飛行。要確認係數能沿用，建議下次飛行直接套用本次係數做完全獨立的測試。",
]:
    bullet(t)

# ---------------- error sources ----------------
doc.add_heading("五、誤差來源總結", 1)
table(["誤差來源", "影響", "本次證據", "解法"], [
    ["航向累積誤差（轉彎）", "最大：轉角一錯，後續整段偏轉", "兩鏡頭航向差在 2 個轉角各跳 10–15°", "記錄 Pixhawk 羅盤航向（yaw）"],
    ["焦距參數偏差", "距離固定偏長 20–32%", f"校正係數 cam1 {c1['scale_k']}、cam0 {c0['scale_k']}", "棋盤格校正，或用本次係數"],
    ["機身俯仰／滾轉", "逐步位移雜訊（約 2 倍），路徑長膨脹", "逐步 VO/GPS 比 ≈ 2，20 秒區間降到 1.2", "記錄 roll / pitch 做傾斜補償"],
    ["cam0 魚眼模型", "旋轉角與比例誤差較大", "cam0 RMSE 約為 cam1 的 1.8 倍", "cv2.fisheye.calibrate 正式校正"],
    ["高度", "本次已用 Pixhawk 高度，影響很小", "巡航段 ±0.2 m", "—"],
], widths=[3.3, 4.2, 5.0, 4.5])

# ---------------- suggestions ----------------
doc.add_heading("六、建議（依優先順序）", 1)
sugg = [
    ("1. 檔名或 log 同步記錄 Pixhawk 姿態（最優先）",
     ["本次已記錄 GPS 與相對高度，非常有幫助。下一步請從 MAVLink ATTITUDE 訊息加記 roll、pitch、yaw（或 VFR_HUD.heading）。",
      "用 yaw 取代 VO 自己累積的航向，預期可把終點誤差從約 16–20 m 降到數公尺等級（主要誤差來源直接消失）。",
      "用 roll / pitch 把影像點投影回水平地面，可消除鋸齒與路徑長膨脹。"]),
    ("2. 更新焦距參數",
     [f"在 1280×720 模式下，建議 cam1 針孔焦距改為約 {1005 * c1['scale_k']:.0f} px（原 1005），cam0 等距離魚眼焦距約 {533 * c0['scale_k']:.0f} px（原 533）。",
      "專案的 config.py 中 FX_PIXELS / FY_PIXELS 也應依同一原則重新驗證（目前註解註明尚未用實際飛行校正）。",
      "最終仍建議用棋盤格做正式校正，並在 1280×720 模式下拍校正照片（模式不同，視角就不同）。"]),
    ("3. 轉彎策略",
     ["航線轉角改用較慢的轉向速率（ArduPilot WP_YAW_BEHAVIOR 或 ATC_RATE_Y_MAX 調低），或採「不轉機頭」的飛行模式（WP_YAW_BEHAVIOR = 0）。",
      "轉彎時把拍照頻率提高到 2–3 Hz，讓相鄰相片保有足夠重疊，旋轉角估計會更準。"]),
    ("4. 雙鏡頭融合",
     ["兩顆鏡頭各自校正後取平均，RMSE 比單用 cam1 低約 23%，建議保留雙鏡頭架構。",
      "cam0 正式校正後，可改成依內點數或殘差加權平均。"]),
    ("5. 迴圈閉合（Loop closure）",
     ["本次起降點相距僅 0.7 m。若起飛第一張與降落最後一張影像可直接比對，就能把整條航跡的累積誤差回頭修正。"]),
]
for title, items in sugg:
    doc.add_heading(title, 3)
    for it in items: bullet(it)

# ---------------- appendix ----------------
doc.add_heading("附錄 A　CSV 欄位說明（VO_result_20261129.csv）", 1)
table(["欄位", "說明"], [
    ["variant", "計算組合：cam0 / cam1 / fused × baro（Pixhawk 高度）/ vision（影像推算高度）× nominal（未校正）/ calib（校正後）"],
    ["shot / file / time / dt_s", "序號、檔名、拍攝時間、與上一張的時間差"],
    ["lat / lon / rel_alt_m", "檔名中的 Pixhawk GPS 與相對高度"],
    ["alt_used_m", "該組合計算位移時使用的高度"],
    ["gps_E_m / gps_N_m", "GPS 換算的東 / 北座標（m，起飛點為原點）"],
    ["status / n_matches / n_inliers", "OK(來源鏡頭) / FAIL(hold)、比對點數、內點數"],
    ["vo_x_m / vo_y_m / heading_deg", "VO 原始座標（第一張影像座標系：X 右、Y 機頭）與累積航向"],
    ["vo_E/N_init_m、err_init_m", "起始段對齊後的 VO 東 / 北座標與位置誤差"],
    ["vo_E/N_best_m、err_best_m", "全程最佳對齊後的 VO 座標與誤差（理論上限）"],
    ["cum_vo_m / cum_gps_m / speed_*", "累積路徑長與每步速度（VO、GPS）"],
], widths=[5, 12])
doc.add_heading("附錄 B　輸出檔案", 1)
for t in ["VO_result_20261129.csv：10 種計算組合的逐張結果", "VO_summary_20261129.csv：統計總表（全部組合）",
          "VO_path_F3_cam0.png、VO_path_F3_cam1.png、VO_path_F3_fused.png：航跡圖", "VO_3D_F3.png：三維航跡圖",
          "VO_compare_20261129.png：方法比較圖",
          "VO_reset_validation_20261129.png / .csv：shot 146 重設後的後半段獨立驗證",
          "VO_anim_F3_cam0 / cam1 / fused（.mp4、.gif）：VO 與 GPS 對照動畫",
          "scripts/：make_mask.py（cam0 遮罩）、vo_pairs.py（特徵比對）、vo_traj.py（航跡 / GPS 比對 / 校正）、plots.py（繪圖）、reset_validate.py（重設驗證）、animate_gps.py（動畫）、make_doc.py（本報告）"]:
    bullet(t)

out = os.path.join(D, "VO_雙鏡頭飛行分析報告_20261129.docx")
doc.save(out); print(out)
