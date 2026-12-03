import json, os
from docx import Document
from docx.shared import Pt, Cm, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.oxml.ns import qn
from docx.oxml import OxmlElement

D = r"C:\Claude-Code\Jetson_drone\gpsless_VO_run1\gpsless_VO_image\flight_analysis_20261121"
S = json.load(open("out/summary.json"))
sm = {s["key"]: s for s in S["summ"]}

doc = Document()
st = doc.styles["Normal"]
st.font.name = "Calibri"; st.font.size = Pt(10.5)
st.element.rPr.rFonts.set(qn("w:eastAsia"), "Microsoft JhengHei")
for name in ["Heading 1", "Heading 2", "Heading 3", "Title"]:
    s = doc.styles[name]
    s.element.get_or_add_rPr().get_or_add_rFonts().set(qn("w:eastAsia"), "Microsoft JhengHei")
    s.font.color.rgb = RGBColor(0x1F, 0x3A, 0x5F)
sec = doc.sections[0]
sec.left_margin = sec.right_margin = Cm(2.0); sec.top_margin = sec.bottom_margin = Cm(2.0)


def shade(cell, hexcolor):
    tcPr = cell._tc.get_or_add_tcPr()
    sh = OxmlElement("w:shd"); sh.set(qn("w:val"), "clear"); sh.set(qn("w:color"), "auto"); sh.set(qn("w:fill"), hexcolor)
    tcPr.append(sh)


def table(headers, rows, widths=None, hl_col=None):
    t = doc.add_table(rows=1, cols=len(headers)); t.style = "Table Grid"; t.alignment = WD_TABLE_ALIGNMENT.CENTER
    for i, h in enumerate(headers):
        c = t.rows[0].cells[i]; c.text = ""; r = c.paragraphs[0].add_run(h); r.bold = True; r.font.size = Pt(9.5)
        r.font.color.rgb = RGBColor(0xFF, 0xFF, 0xFF); shade(c, "1F3A5F")
    for row in rows:
        cells = t.add_row().cells
        for i, v in enumerate(row):
            cells[i].text = ""; r = cells[i].paragraphs[0].add_run(str(v)); r.font.size = Pt(9.5)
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
doc.add_heading("雙鏡頭視覺里程計 (VO) 飛行測試分析報告", 0)
para("測試日期：2026-11-21　｜　機體：F450 + Jetson Orin Nano + Pixhawk　｜　鏡頭：IMX219 ×2 (cam0 166°、cam1 77°)", size=10, color=(0x55, 0x55, 0x55))

doc.add_heading("一、摘要", 1)
for t in [
    "兩趟飛行（50 m、60 m）共 4 組影像序列（每秒 1 張、1280×720），全部完成逐幀 VO 計算，結果輸出為 CSV 及 4 張航跡圖。",
    f"兩趟飛行皆從 Home 起飛並返回 Home 降落，因此「終點與起點的距離」（閉合誤差）可作為無 GPS 真值時的精度指標。",
    f"cam1 (77°) 單獨計算的閉合誤差最小：航班1 {sm['F1_50m_cam1']['closure_err_m']} m（{sm['F1_50m_cam1']['closure_pct']}%）、航班2 {sm['F2_60m_cam1']['closure_err_m']} m（{sm['F2_60m_cam1']['closure_pct']}%）；"
    f"但 cam1 有 {sm['F1_50m_cam1']['fail']} / {sm['F2_60m_cam1']['fail']} 對影像配對失敗（以「原地不動」處理），其中航班1 漏算約 26 m 的位移，閉合數字被「低估」，實際精度應略差。",
    f"cam0 (166°) 配對成功率最高（{sm['F1_50m_cam0']['ok']}/{sm['F1_50m_cam0']['pairs']}、{sm['F2_60m_cam0']['ok']}/{sm['F2_60m_cam0']['pairs']}），但閉合誤差較大：{sm['F1_50m_cam0']['closure_pct']}% / {sm['F2_60m_cam0']['closure_pct']}%，主因是魚眼鏡頭未經棋盤格校正，邊緣幾何誤差累積。",
    "兩顆鏡頭融合試算（cam1 為主、失敗時由 cam0 補位）閉合誤差約 4.4% / 3.7%，這是目前較可信、且不會漏算的精度水準。",
    "最大誤差來源：(1) 機體飛行中的俯仰/滾轉傾斜（影像非正下視）、(2) 高度無感測器只能用影像比例推估、(3) 魚眼鏡頭未校正。建議見第六章。",
]:
    bullet(t)

# ---------------- data ----------------
doc.add_heading("二、測試資料", 1)
table(["項目", "航班1", "航班2"], [
    ["資料夾", "20261121_091510_photo_dualcam_camboth", "20261121_093557_photo_dualcam_camboth"],
    ["巡航高度（使用者提供）", "50 m", "60 m"],
    ["拍攝間隔 / 解析度", "1.0 s / 1280×720 PNG", "1.0 s / 1280×720 PNG"],
    ["保留影像（shot 範圍）", "cam0 139 張、cam1 139 張（46–184）", "cam0 155 張、cam1 154 張（46–200，cam1 少 1 張）"],
    ["飛行日誌", "photo_capture_dualcam_20261121_091507.log", "photo_capture_dualcam_20261121_093554.log"],
    ["曝光設定", "1–3 ms，gain 1–10.6×，TNR 關閉", "同左"],
], widths=[4, 6.5, 6.5])
para("註：飛行日誌僅記錄拍照時間，沒有 GPS / 高度 / 姿態資料，因此本報告的高度與航跡完全由影像推算，無外部真值可比對。", size=9, color=(0x80, 0x40, 0x00))

# ---------------- method ----------------
doc.add_heading("三、計算方法", 1)
for t in [
    "影像前處理：灰階 + CLAHE 對比增強（草地紋理弱，增強後特徵點數明顯提升）；cam0 遮蔽畫面下方兩支起落架（避免「不動的特徵」拉低位移）。",
    "特徵比對：SIFT（每張最多 6000 點、contrastThreshold 0.02）+ RootSIFT 描述子 + Lowe ratio 0.8 + 雙向一致性檢查。",
    "鏡頭模型（重要）：將像素座標轉成「單位高度下的地面座標」再做運算，而非直接用像素。cam1 使用針孔模型 f = 1005 px（由 77° 規格推得）；cam0 使用等距離魚眼模型 r = f·θ，f = 533 px。cam0 的 f 是用同一時刻 cam0/cam1 影像互相比對擬合（3424 組對應點）得到，兩鏡頭位移比例中位數 1.00–1.02，證實兩者尺度一致。",
    "幾何估算：RANSAC 擬合相似轉換（旋轉 + 縮放 + 平移），再以第一次結果預測位置做「引導式再比對」提升內點數，最後再 RANSAC 精修。成功條件：內點 ≥ 20（或 ≥ 12 且內點率 ≥ 30%）且縮放 0.6–1.7。",
    "高度推估：相鄰兩幀縮放比 s = 高度比；鏈結 s 可得相對高度曲線。發現巡航段 s 有系統偏差（cam0 約 0.4–1.0%/幀），故先以巡航段中位數扣除偏差，再以單點異常濾波（5 點中值，偏差 > 10% 視為異常），最後以巡航段中位數對齊使用者提供的 50 / 60 m。",
    "航跡積分：每幀位移 = 平移量 × 該幀高度，依累積航向旋轉到「第一張影像座標系」（X = 影像右方、Y = 影像上方/機頭方向），逐幀累加。配對失敗的幀以「位置不變」處理並在圖上以紅色 × 標示。",
]:
    bullet(t)

# ---------------- results ----------------
doc.add_heading("四、計算結果", 1)
doc.add_heading("4.1 統計總表", 2)
rows = []
for k in ["F1_50m_cam0", "F1_50m_cam1", "F2_60m_cam0", "F2_60m_cam1"]:
    s = sm[k]
    rows.append([("航班1 50m" if "F1" in k else "航班2 60m"), s["camera"] + (" 166°" if s["camera"] == "cam0" else " 77°"),
                 f"{s['ok']}/{s['pairs']}", s["med_inliers"], s["path_len_m"], s["max_range_m"],
                 f"{s['closure_err_m']} ({s['closure_pct']}%)", s["net_yaw_deg"], f"{s['scale_bias_pct_per_frame']}%"])
table(["航班", "鏡頭", "配對成功", "內點中位數", "路徑長(m)", "最遠離家(m)", "閉合誤差 m (%)", "淨航向(°)", "尺度偏差/幀"], rows,
      widths=[1.9, 1.9, 1.7, 1.6, 1.7, 1.8, 2.6, 1.6, 1.8])
table(["融合試算（cam1 為主，失敗由 cam0 補）", "航班1 50m", "航班2 60m"],
      [["cam0 補位次數", "20", "8"], ["路徑長", "502 m", "688 m"], ["閉合誤差", "21.9 m（4.37%）", "25.7 m（3.74%）"]],
      widths=[7, 5, 5])

doc.add_heading("4.2 VO 估算航跡圖（4 張）", 2)
para("每張圖左側為 VO 航跡（顏色代表時間，綠圓 = 起點 Home、橘方塊 = 降落點、紅虛線 = 閉合誤差），右側為推估高度與地速。")
for k, cap in [("F1_50m_cam0", "圖 1　航班1（50 m）— cam0 166° 廣角"), ("F1_50m_cam1", "圖 2　航班1（50 m）— cam1 77°"),
               ("F2_60m_cam0", "圖 3　航班2（60 m）— cam0 166° 廣角"), ("F2_60m_cam1", "圖 4　航班2（60 m）— cam1 77°")]:
    fig(os.path.join(D, f"VO_path_{k}.png"), cap)
fig(os.path.join(D, "VO_compare_cam0_vs_cam1.png"), "圖 5　雙鏡頭航跡疊圖（補充）")

doc.add_heading("4.3 結果解讀", 2)
for t in [
    "航跡形狀：同一航班兩顆鏡頭的航跡輪廓相似（航班2 尤其明顯：先往左上飛約 100 m，再沿右側返回），代表 VO 有正確捕捉主要飛行路線；差異主要在返航段的累積漂移。",
    "鋸齒狀軌跡：逐幀位移在左右/前後來回跳動，兩顆鏡頭在同一幀的跳動方向一致，代表這是真實的機體晃動（50 m 高度時 3° 傾斜 ≈ 2.6 m 視位移），不是演算法雜訊。此類誤差多半會互相抵消，但會讓瞬時速度看起來偏大（圖中地速尖峰 15–20 m/s 即為此效應）。",
    "降落段的「蜘蛛網」：降落前在 Home 上方懸停/下降，高度愈低，同樣的傾斜晃動造成的視位移比例愈大，加上近地草地紋理重複，造成小範圍來回。",
    "高度曲線：起飛初段推得的爬升率約 2.5 m/s，與 ArduPilot 預設爬升速度一致，證明縮放比方法可行；但巡航段曲線仍有 ±15 m 起伏（部分可能是公園土丘地形，部分是縮放估算誤差），因此高度只能當參考。",
    "cam1 閉合較佳的原因：77° 鏡頭畸變小、針孔模型準確；但它在低紋理草地與降落段容易失敗（航班1 22 次），失敗時位置被凍結反而可能「剛好」減少漂移，閉合數字有樂觀偏差。",
    "cam0 誤差較大的原因：魚眼僅用理論等距離模型（未做棋盤格校正），影像邊緣幾何誤差大；實測修正主點位置反而更差，代表需要正式校正才可能改善。cam0 的優點是視野大、幾乎從不失敗，適合當補位/備援。",
]:
    bullet(t)

# ---------------- error sources ----------------
doc.add_heading("五、主要誤差來源", 1)
table(["誤差來源", "影響", "證據"], [
    ["機體傾斜（俯仰/滾轉）", "影像非正下視，產生假位移與縮放偏差", "兩鏡頭同步出現同方向跳動；巡航段縮放偏差 0.06–1.0%/幀"],
    ["無高度感測", "位移 = 像素 × 高度，高度錯 10% 位移就錯 10%", "推估高度巡航段起伏 ±15 m"],
    ["cam0 魚眼未校正", "邊緣幾何誤差，閉合誤差 7–9%", "cam0 閉合誤差約為 cam1 的 2–3 倍"],
    ["cam1 配對失敗", "漏算位移（航班1 約 26 m）", "22 / 14 次失敗多在低紋理草地與降落段"],
    ["近地 / 起降段", "高度低時視差大、紋理重複", "降落段軌跡呈蜘蛛網狀"],
], widths=[3.5, 6.5, 7])

# ---------------- suggestions ----------------
doc.add_heading("六、建議（依優先順序）", 1)
sugg = [
    ("1. 同步記錄 Pixhawk 姿態與高度（最優先）",
     ["拍照時同時從 MAVLink 讀取 ATTITUDE（roll/pitch/yaw）、GLOBAL_POSITION_INT 或 DISTANCE_SENSOR（相對高度），與照片時間戳一起寫入 photo_log.csv。",
      "有了 roll/pitch 可做傾斜補償（把影像點投影回水平地面），預期可消除大部分鋸齒與尺度偏差；有了氣壓計/測距儀高度就不必用影像推高度。",
      "同時記錄 GPS 作為真值，才能真正驗證 VO 精度並用 fit_correction_scales.py 校正比例。"]),
    ("2. 兩顆鏡頭做棋盤格校正",
     ["使用 OpenCV cv2.fisheye.calibrate（cam0）與 cv2.calibrateCamera（cam1）取得真實焦距、主點、畸變係數，取代本報告的規格推估值。",
      "cam0 校正後預期閉合誤差可明顯下降，屆時廣角鏡頭的「不易失敗」優勢才能完全發揮。"]),
    ("3. 採用雙鏡頭融合",
     ["以 cam1 為主（精度高），cam1 失敗或內點不足時由 cam0 補位；試算閉合誤差 ≈ 4%，且不會漏算位移。",
      "進一步可依內點數加權平均兩顆鏡頭位移，或兩者都失敗時用前一幀速度外插。"]),
    ("4. 提高拍攝頻率到 2–3 Hz",
     ["目前 1 Hz 時最大地速約 10 m/s，cam1 相鄰幀重疊率偏低；提高頻率可增加重疊、降低失敗率，並讓傾斜晃動更平滑。",
      "Jetson 端若處理不及，可先只存檔，離線計算。"]),
    ("5. 飛行參數調整",
     ["測試時降低巡航速度（例如 WPNAV_SPEED 5 m/s）與加速度，減少機體傾斜角。",
      "若條件允許，加裝雲台使相機保持正下視，這是消除傾斜誤差最直接的方法。"]),
    ("6. 演算法層面",
     ["以「高度/姿態補償後的相似轉換」或 homography 分解取代純相似轉換；加入關鍵幀（keyframe）機制，與數幀前比對以減少逐幀累積誤差。",
      "Home 點起降可利用起飛第一張與降落最後一張的影像比對做迴圈閉合（loop closure）修正整條航跡。"]),
]
for title, items in sugg:
    doc.add_heading(title, 3)
    for it in items:
        bullet(it)

# ---------------- appendix ----------------
doc.add_heading("附錄 A　CSV 欄位說明（VO_result_20261121.csv）", 1)
table(["欄位", "說明"], [
    ["flight / camera / shot / file / time", "航班、鏡頭、拍攝序號、檔名、拍攝時間"],
    ["dt_s", "與上一張的時間差（秒）"],
    ["status / phase", "OK = 成功；FAIL(hold) = 配對失敗、位置維持；phase = climb / cruise / descent"],
    ["n_matches / n_inliers / inlier_ratio", "比對點數、RANSAC 內點數、內點率"],
    ["scale / yaw_change_deg", "相鄰幀縮放比（>1 表示下降）、航向變化（度）"],
    ["heading_deg / altitude_est_m", "累積航向（相對第一張）、推估高度（m）"],
    ["dx_right_m / dy_forward_m", "本幀位移，機體（影像）座標：右方 / 前方（m）"],
    ["dE_m / dN_m", "本幀位移，起始影像座標系：X 右 / Y 上（m）"],
    ["x_m / y_m / cum_dist_m", "累積位置與累積路徑長（m）"],
    ["speed_mps", "本幀地速（m/s）"],
], widths=[6, 11])
doc.add_heading("附錄 B　輸出檔案", 1)
for t in ["VO_result_20261121.csv：4 組序列逐幀結果（共 587 列）", "VO_summary_20261121.csv：統計總表",
          "VO_path_F1_50m_cam0.png、VO_path_F1_50m_cam1.png、VO_path_F2_60m_cam0.png、VO_path_F2_60m_cam1.png：4 張航跡圖",
          "VO_compare_cam0_vs_cam1.png：雙鏡頭疊圖",
          "scripts/：vo_pairs.py（特徵比對）、vo_traj.py（高度/航跡/CSV/繪圖）、calib.py（雙鏡頭焦距互校）、vo_pairs_raw.json（逐對轉換矩陣）"]:
    bullet(t)

out = os.path.join(D, "VO_雙鏡頭飛行分析報告_20261121.docx")
doc.save(out); print(out)
