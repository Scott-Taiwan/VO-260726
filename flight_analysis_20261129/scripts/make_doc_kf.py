"""Word report: cam1 real-time keyframe VO (analysis of 2026-12-02 evening + parameters for future use)."""
import json, os
from docx import Document
from docx.shared import Pt, Cm, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.oxml.ns import qn
from docx.oxml import OxmlElement

HERE = os.path.dirname(os.path.abspath(__file__)); D = os.path.dirname(HERE)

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


def table(headers, rows, widths=None, hl_rows=(), bad_rows=()):
    t = doc.add_table(rows=1, cols=len(headers)); t.style = "Table Grid"; t.alignment = WD_TABLE_ALIGNMENT.CENTER
    for i, h in enumerate(headers):
        c = t.rows[0].cells[i]; c.text = ""; r = c.paragraphs[0].add_run(h); r.bold = True; r.font.size = Pt(9.5)
        r.font.color.rgb = RGBColor(0xFF, 0xFF, 0xFF); shade(c, "1F3A5F")
    for j, row in enumerate(rows):
        cells = t.add_row().cells
        for i, v in enumerate(row):
            cells[i].text = ""; r = cells[i].paragraphs[0].add_run(str(v)); r.font.size = Pt(9.5)
            if j in hl_rows: shade(cells[i], "E2F0D9"); r.bold = True
            if j in bad_rows: shade(cells[i], "FBE4E4")
    if widths:
        for row in t.rows:
            for i, w in enumerate(widths): row.cells[i].width = Cm(w)
    doc.add_paragraph()


def para(text, bold=False, size=None, color=None):
    p = doc.add_paragraph(); r = p.add_run(text); r.bold = bold
    if size: r.font.size = Pt(size)
    if color: r.font.color.rgb = RGBColor(*color)


def note(text):
    para(text, size=9, color=(0x55, 0x55, 0x55))


def bullet(text, level=0):
    p = doc.add_paragraph(style="List Bullet" if level == 0 else "List Bullet 2")
    if "：" in text and text.index("：") < 30:
        a, b = text.split("：", 1); r = p.add_run(a + "："); r.bold = True; p.add_run(b)
    else:
        p.add_run(text)


def code(lines):
    for ln in lines:
        p = doc.add_paragraph(); p.paragraph_format.space_after = Pt(0); p.paragraph_format.left_indent = Cm(0.8)
        r = p.add_run(ln); r.font.name = "Consolas"; r.font.size = Pt(9); r._element.rPr.rFonts.set(qn("w:eastAsia"), "Microsoft JhengHei")
    doc.add_paragraph()


def fig(path, caption, w=16.5):
    doc.add_picture(path, width=Cm(w)); doc.paragraphs[-1].alignment = WD_ALIGN_PARAGRAPH.CENTER
    p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = p.add_run(caption); r.italic = True; r.font.size = Pt(9); r.font.color.rgb = RGBColor(0x55, 0x55, 0x55)


# ================================================================ cover
doc.add_heading("cam1 即時關鍵幀視覺里程計 (VO) 分析報告", 0)
para("分析日期：2026-12-02　｜　資料：2026-11-29 飛行（cam1 77° 雲台，206 張，巡航 50 m）　｜　機體：F450 + Jetson Orin Nano + Pixhawk",
     size=10, color=(0x55, 0x55, 0x55))

doc.add_heading("一、摘要", 1)
for t in [
    "目的：比較 ChatGPT 與本專案原有的 VO 演算法，採用較好的方法，並改寫成「飛行中每拍一張就能立刻算出位置」的即時版本，作為 GPS 失效時的替代定位。",
    "結論 ①　ChatGPT 的演算法（關鍵幀比對＋三軸姿態求解）優於原本的逐張比對，主要優勢是長距離漂移小；但它的程式從巡航段往回追蹤起飛段，用到了「未來」的相片，不能直接即時使用。",
    "結論 ②　新的即時關鍵幀 VO（kf_vo.py）只使用 cam1，GPS 從起飛就失效、唯一已知位置是起飛點：位置 RMSE 6.6 m、最大誤差 13.9 m、降落點誤差 5.6 m，206 張全部配對成功（原逐張比對 14.6 m、ChatGPT 軌跡 9.4 m）。",
    "結論 ③　cam1 裝有雲台這個資訊是成功的關鍵：照 ChatGPT 原版自由估三軸旋轉，窄視角鏡頭分不清「傾斜」與「平移」，航跡發散（RMSE 108 m）；加上「鏡頭應接近朝下」的雲台先驗（σ = 8°）後才穩定。",
    "結論 ④　cam1 在 1280×720 模式下的實際焦距約 1170 px（規格推算值 1005 px），即實際水平視角約 57°，而非 77°。",
    "主要殘餘誤差來自快速轉彎：3 秒內轉約 115° 時，估計的相機傾斜跳到 9–17°，6 張相片內誤差由 4.8 m 增加到 14 m。下一步最有效的改善是拍照時同步記錄羅盤航向與雲台角度（機身 roll / pitch 作為診斷用）。",
    "送 GPS_INPUT 給 Pixhawk 的部分依指示暫不實作，演算法已提供每張的位置、速度與自估精度（hacc），日後可直接接上。",
]:
    bullet(t)

# ================================================================ ChatGPT comparison
doc.add_heading("二、ChatGPT 分析結果比較", 1)
doc.add_heading("2.1 演算法差異", 2)
table(["項目", "原本方法（本專案）", "ChatGPT 方法"], [
    ["比對對象", "只和前一張比（逐張累加）", "和關鍵幀比：每 10 張存一張參考影像，每張最多用 3 張，優先最舊、仍有重疊者"],
    ["姿態模型", "2D 相似轉換，假設正下視", "cam1：三軸旋轉＋水平位置，以重投影誤差求解；cam0：只估偏航角"],
    ["起點", "從起飛第一張開始", "從巡航高度（shot 63）開始，往前、往後雙向追蹤（非即時）"],
    ["比例 / 對齊", "規格焦距＋前半段 GPS 求比例；方向用前 30 m GPS", "規格焦距；用 shot 65–95 的 GPS 同時擬合平移、旋轉、比例"],
], widths=[2.6, 6.2, 8.2])

doc.add_heading("2.2 同一套指標下的比較", 2)
para("兩邊原本的數字是用不同評估方式算出，且各自在自己的評估方式下都較好，因此改用 VO 學界標準指標統一比較（巡航段 shot 65–204）：")
table(["指標", "GPT cam0", "GPT cam1", "原本 cam0", "原本 cam1", "原本融合"], [
    ["形狀誤差 ATE（全程相似對齊）", "6.8 m", "5.5 m", "14.0 m", "9.6 m", "6.5 m"],
    ["每 10 張位移誤差 RPE", "7.4 m", "7.1 m", "7.7 m", "6.4 m", "4.3 m"],
    ["每 30 張位移誤差 RPE", "9.8 m", "8.6 m", "17.0 m", "10.4 m", "7.1 m"],
    ["GPT 評估法（65–95 對齊）", "17.5 m", "9.6 m", "38.1 m", "14.3 m", "14.3 m"],
    ["同上，改用其他 3 段對齊", "9.4–9.8 m", "9.1–14.1 m", "22–27 m", "15.6–16.3 m", "7.8–11.9 m"],
    ["GPS 中途失效（shot 146 重設）", "15.6 m", "30.7 m", "9.3 m", "11.6 m", "14.0 m"],
    ["降落點誤差", "17.1 m", "1.65 m", "61.2 m", "19.6 m", "20.2 m"],
], widths=[4.8, 2.3, 2.3, 2.4, 2.4, 2.4])
for t in [
    "ChatGPT 方法在整體形狀與長距離漂移明顯較好，且沒有使用 GPS，是真實的演算法優勢。其降落點誤差 1.65 m 推測與返航時比對到舊關鍵幀有關，但未逐張驗證；本報告 5.4 節的實測顯示，降落點誤差受最後低空下降段的隨機性影響很大，不宜單獨作為比較依據。",
    "它報告的「cam1 RMSE 8.0 m」有一部分是對齊段剛好選在表現最好的 shot 65–95；換其他對齊段為 12.7–14.1 m。",
    "ChatGPT 報告自述 cam1 只用相鄰影像時同樣是 8.0 m，因此 cam1 的改善主要來自三軸姿態模型；關鍵幀的效益主要在 cam0（59.7 → 17.4 m）與返航迴圈閉合。",
]:
    bullet(t)

# ================================================================ new algorithm
doc.add_heading("三、新演算法：即時關鍵幀 VO（kf_vo.py）", 1)
doc.add_heading("3.1 每張相片的處理流程", 2)
for t in [
    "特徵：影像縮小為 896×504，SIFT 2500 點（contrastThreshold 0.012）。",
    "挑選參考影像：從已存的關鍵幀中，挑出「地面覆蓋範圍應與預測位置重疊、高度比 0.55–1.8」者，由最舊開始嘗試（最多 6 張），再加上前一張；用到 3 張即停止。",
    "比對：FLANN + Lowe 0.75；把像素轉成單位視線後以單應矩陣 RANSAC（門檻 4.8 px）留下地面一致的點；內點 ≥ 12 且分布面積 ≥ 10000 px² 才採用。",
    "求解姿態：參考影像的特徵點已依當時的 Pixhawk 高度投影到地面；用目前影像的重投影誤差（soft-L1 穩健損失）同時求三軸旋轉與水平位置，並加上雲台傾斜先驗（二次項，σ = 8°）。",
    "更新：位置、速度、自估精度 hacc（繼承所用參考影像中最準者，再加少量成長）；每 10 張成功的相片存為新關鍵幀。",
    "失敗處理：找不到參考影像或位置跳動 > 20 m/s 時，前 3 張以速度外推、之後原地保持，hacc 每張 +3 m。",
]:
    bullet(t)
doc.add_heading("3.2 為了即時使用所做的改寫", 2)
for t in [
    "嚴格因果：從起飛往前追蹤（高度 ≥ 3 m 時以起飛點為原點初始化），每張只用當下與過去的資料；ChatGPT 版本從 shot 63 往回追蹤起飛段，無法即時使用。",
    "計算量有上限：只嘗試預測位置附近的關鍵幀（最多 6 張），而非逐一嘗試全部關鍵幀。",
    "不中斷：配對失敗時外推／保持並放大 hacc，ChatGPT 版本遇到失敗即停止追蹤。",
]:
    bullet(t)
doc.add_heading("3.3 雲台傾斜先驗：為什麼需要、怎麼選", 2)
para("77° 窄視角鏡頭有「傾斜與平移的模糊性」：相機傾斜 θ 與水平移動 h·tanθ 在畫面上幾乎相同（50 m 高度時傾斜 10° ≈ 8.8 m）。測試結果如下（皆為 GPS 從起飛失效）：")
table(["傾斜處理", "RMSE", "前／後半段比例 k", "傾斜中位數 / p95", "判定"], [
    ["自由三軸（ChatGPT 原版）", "108 m（發散）", "—", "51° / 119°", "不可用"],
    ["先驗 σ=3°（穩健損失版）", "66.5 m（發散）", "—", "22° / 96°", "不可用"],
    ["先驗 σ=1°（穩健損失版）", "5.6 m", "0.99 / 0.90", "3.6° / 14°", "σ=2° 即發散，餘裕太小"],
    ["只估偏航（σ=0）", "9.8 m", "1.000 / 0.990", "0° / 0°", "最穩定"],
    ["先驗 σ=1°（二次項）", "9.8 m", "1.025 / 1.016", "0.2° / 0.3°", "穩定"],
    ["先驗 σ=3°（二次項）", "9.2 m", "1.019 / 0.992", "1.3° / 2.5°", "穩定"],
    ["先驗 σ=5°（二次項）", "8.4 m", "1.008 / 0.935", "2.3° / 5.9°", "穩定"],
    ["先驗 σ=8°（二次項）← 採用", "6.6 m", "1.001 / 0.908", "3.6° / 10.3°", "穩定、準確"],
    ["先驗 σ=12°（二次項）", "6.3 m", "0.989 / 0.923", "5.3° / 13.9°", "穩定"],
], widths=[4.6, 2.6, 3.0, 3.0, 3.8], hl_rows=(7,), bad_rows=(0, 1))
for t in [
    "「穩健損失版」把先驗也當成離群值削弱，導致 σ 稍大就發散；改為不受穩健損失影響的二次項後，σ = 1–12° 全部穩定。",
    "σ 越大越準，表示雲台確實有數度的殘餘傾斜（或估計吸收了其他小誤差），應讓模型估出。選 σ = 8° 位於穩定區間中段、保留餘裕。",
    "注意：σ 是在同一趟飛行上選出，有過度擬合風險；但 3–12° 整個區間結果都在 6.3–9.2 m，選擇不敏感。",
]:
    bullet(t)

# ================================================================ validation
doc.add_heading("四、驗證條件", 1)
for t in [
    "GPS 從起飛即失效：唯一已知位置是起飛點（Home），之後沒有任何位置修正。",
    "高度：每張使用檔名中的 Pixhawk 相對高度（飛行中可即時取得）。",
    "起始航向：11/29 未記錄羅盤，以 shot 65–95 的 GPS 航向求出「一個常數角度」（132.3°）代替羅盤，只旋轉、不平移、不縮放。此角度對每張相片都相同，不會產生或修正任何轉彎；轉彎完全由 VO 自行估計（見 6.3）。",
    "焦距：只用前半段（shot 43–145）GPS 求比例，後半段作為檢驗。",
    "逐張重播：scripts/kf_replay.py 依拍攝順序一張一張餵給 KeyframeVO，與實際飛行流程相同。",
]:
    bullet(t)

# ================================================================ results
doc.add_heading("五、結果", 1)
doc.add_heading("5.1 三種方法比較（同一評估條件）", 2)
table(["方法", "RMSE", "巡航段", "後半段", "最大誤差", "降落點", "能即時用"], [
    ["原本：逐張比對", "14.6 m", "14.1 m", "19.1 m", "24.6 m", "16.0 m", "可以"],
    ["ChatGPT cam1 軌跡", "9.4 m", "11.0 m", "9.5 m", "18.4 m", "5.2 m", "不行"],
    ["新：即時關鍵幀", "6.6 m", "7.2 m", "7.2 m", "13.9 m", "5.6 m", "可以"],
], widths=[3.6, 1.9, 1.9, 1.9, 2.1, 1.9, 2.0], hl_rows=(2,))
fig(os.path.join(D, "KF_VO_path_cam1.png"), "圖 1　即時關鍵幀 VO 航跡（GPS 從起飛失效）：左為與 GPS 比對，右為誤差、高度、估計傾斜")
fig(os.path.join(D, "KF_VO_compare_cam1.png"), "圖 2　三種 cam1 VO 方法在同一評估條件下的比較")

doc.add_heading("5.2 其他指標", 2)
table(["項目", "結果"], [
    ["配對成功", "206 / 206（0 次失敗）"],
    ["迴圈閉合", "48 張比對到 40 張以前的關鍵幀，自 shot 179 起；例如 shot 193 比對到第 22、32 張（起飛後不久）。效果與成本見 5.4"],
    ["焦距收斂", "f = 1170 px 時前半段 k = 1.001；後半段 k = 0.908（比例仍有約 9% 不一致）"],
    ["計算時間（本機 PC）", "每張中位數 0.31 s、p95 0.52 s、最大 0.90 s"],
    ["估計的相機傾斜", "中位數 3.6°、p95 10.3°、最大 17.5°（集中在快速轉彎時）"],
], widths=[3.8, 13.2])

doc.add_heading("5.3 羅盤誤差敏感度", 2)
table(["起始航向誤差", "−10°", "−5°", "0°", "+5°", "+10°"], [
    ["RMSE", "6.3 m", "4.9 m", "6.6 m", "9.9 m", "13.7 m"],
    ["最大誤差", "13.3 m", "9.1 m", "14.0 m", "21.3 m", "29.2 m"],
    ["降落點誤差", "5.5 m", "5.6 m", "5.6 m", "5.7 m", "5.8 m"],
], widths=[3.4, 2.7, 2.7, 2.7, 2.7, 2.7])
note("降落點誤差幾乎不受影響，是因為降落點離起飛點僅約 0.7 m，而起始航向誤差相當於繞起飛點整體旋轉，離起飛點越近的位置受影響越小；航程中間（離家 50–100 m）的誤差則對起始航向很敏感。")

doc.add_heading("5.4 迴圈閉合的效果與計算成本（實測）", 2)
para("同一組相片各跑一次：有迴圈閉合（任何年齡的關鍵幀都可用）與關掉迴圈閉合（只准用 40 張以內的關鍵幀，max_ref_age = 40），其餘參數相同。")
table(["航段", "有迴圈閉合", "關掉迴圈閉合"], [
    ["shot 43–178（返航前）", "6.8 m", "6.8 m"],
    ["shot 179–204（返航、接近 Home）", "6.5 m", "9.0 m"],
    ["shot 205–230（下降中）", "5.8 m", "7.1 m"],
    ["shot 231–248（低於約 10 m）", "5.5 m", "4.4 m"],
    ["全程 RMSE", "6.55 m", "7.00 m"],
    ["降落點誤差", "5.6 m", "3.5 m"],
], widths=[6.4, 4.0, 4.0], hl_rows=(1, 2))
for t in [
    "效果：迴圈閉合只在「回到先前飛過的地面」時起作用。本次返航段（shot 179–230）誤差降低約 20–30%（例如 shot 185 由 8.3 m 降到 3.9 m），全程 RMSE 改善約 6%。",
    "降落點誤差與迴圈閉合無關：低於約 10 m 時，50 m 高度拍的舊關鍵幀因高度比超出 0.55–1.8 而不使用，兩組都只與前一張比對；關掉的那組剛好往正確方向飄，終點較準，屬隨機性。",
    "新方法優於原逐張比對（6.6 m vs 14.6 m）的主要原因是關鍵幀比對與三軸姿態模型本身，迴圈閉合是額外加分。",
]:
    bullet(t)
table(["每張用到的參考影像", "0 張", "1 張", "2 張", "3 張"], [
    ["計算時間中位數（本機 PC）", "165 ms", "241 ms", "283 ms", "321 ms"],
], widths=[5.6, 2.6, 2.6, 2.6, 2.6])
for t in [
    "成本：迴圈閉合不增加參考影像的數量（上限固定 3 張），只改變「優先用哪幾張」，因此每張時間中位數 303 ms（關掉時 319 ms），差異在量測雜訊內。",
    "時間結構：固定成本約 165 ms（主要為 SIFT），每多比對一張參考影像約 +40 ms；最壞情況（試滿 6 張皆失敗）約 0.45 s。Jetson 上預估為 2–3 倍，需實測。",
    "記憶體：每張關鍵幀約 1.3 MB；本趟 3.5 分鐘約 20 張，20 分鐘飛行約 120 張、150 MB 左右。因只挑預測位置附近的關鍵幀，計算時間不會隨飛行時間增加。",
    "附帶發現：降落最後一張（shot 248，高度 1.45 m）兩組都估出異常傾斜（148–178°）。離地太近時畫面變化劇烈，建議把著地門檻 ground_alt 由 1 m 提高到約 2 m。",
]:
    bullet(t)

# ================================================================ error analysis
doc.add_heading("六、誤差分析", 1)
doc.add_heading("6.1 北邊轉角的偏差從哪裡來", 2)
para("圖 1 中北邊轉角（約 shot 160–175）VO 比 GPS 偏南約 8–12 m。逐段拆解：")
table(["航段", "GPS 長度", "VO 長度", "長度比", "方向誤差", "本段新增誤差"], [
    ["第一段 Home→西南（66–95）", "54.9 m", "53.7 m", "0.978", "+8.8°", "約 8 m（方向）"],
    ["第二段 西南→西（100–132）", "61.3 m", "65.6 m", "1.070", "+4.2°", "約 4–6 m"],
    ["第三段 西→北轉角（137–168）", "57.4 m", "57.8 m", "1.008", "−2.0°", "約 2 m"],
    ["第四段 北轉角→Home（172–200）", "47.1 m", "42.2 m", "0.895", "+13.7°", "（返航後由迴圈閉合拉回）"],
], widths=[5.0, 2.1, 2.1, 1.8, 2.1, 3.9], hl_rows=(2,))
bullet("第三段本身很準；shot 168 的總偏移（偏南 10.9 m、偏西 3.4 m）中，偏南 9.3 m、偏西 4.7 m 在 shot 137 就已存在，是從第二個大轉彎帶過來的。")

doc.add_heading("6.2 誤差在第二個大轉彎的 6 張內產生", 2)
table(["shot", "位置誤差", "估計傾斜", "配對點數", "說明"], [
    ["133", "4.8 m", "0.9°", "157", "轉彎開始"],
    ["134", "7.7 m", "9.4°", "249", "偏航變化約 −54°"],
    ["135", "8.5 m", "12.5°", "155", "偏航變化約 −62°"],
    ["136", "9.1 m", "17.5°", "375", ""],
    ["139", "14.0 m", "9.7°", "426", "本次最大誤差"],
], widths=[1.6, 2.4, 2.4, 2.4, 8.2], bad_rows=(4,))
for t in [
    "飛機 3 秒內轉約 115°，估計傾斜由 1–6° 跳到 9–17°，配對點數降到 155–250。50 m 高度時傾斜錯 10° ≈ 位置錯 8.8 m，與誤差跳升幅度相符。",
    "此傾斜可能是真實的（快速轉向時雲台跟不上）、也可能是 VO 估錯，因未記錄雲台與機身姿態無法分辨。",
    "轉彎後的相片持續與轉彎時的關鍵幀（第 82、92 張）比對，偏移被繼承；返航（shot 179 起）比對到起飛時的關鍵幀後，誤差降到約 4–7 m（關掉迴圈閉合時為 6–9 m，見 5.4）。",
]:
    bullet(t)

doc.add_heading("6.3 轉彎是 VO 自己算的，不是 GPS", 2)
table(["航段", "VO 估計的偏航變化", "說明"], [
    ["shot 95→105", "−84°", "第一個大轉彎，在航向代用段（65–95）之後"],
    ["shot 128→140", "−114°", "第二個大轉彎"],
    ["shot 165→180", "−3°", "航線轉角，但機頭幾乎沒轉；VO 仍從地面移動方向正確轉向"],
], widths=[3.2, 3.6, 10.2])
note("GPS 在本次驗證只提供兩個常數：起始方向角（實際飛行改用羅盤）與焦距（應改用棋盤格事先校正）。")

# ================================================================ future-use parameters
doc.add_heading("七、未來使用的估計數據與參數", 1)
doc.add_heading("7.1 建議參數（kf_vo.KeyframeVO）", 2)
table(["參數", "建議值", "說明"], [
    ["相機", "cam1（77°，雲台）", "只用 cam1"],
    ["解析度", "1280×720", "焦距與此模式綁定；換模式需重新校正"],
    ["f_px（焦距）", "1170 px", "GPS 校正值；等效水平視角約 57°。各方法估值 1170–1225 px"],
    ["主點 cxy", "畫面中心 (639.5, 359.5)", "尚未校正"],
    ["tilt_sigma_deg", "8", "雲台傾斜先驗；勿設為 None（會發散）"],
    ["work_scale / n_features", "0.7 / 2500", "SIFT 於 896×504 影像"],
    ["kf_every / max_refs / max_tries", "10 / 3 / 6", "關鍵幀間隔、每張最多參考數、最多嘗試數"],
    ["min_inliers / ransac_px", "12 / 4.8 px", "配對門檻"],
    ["start_alt / ground_alt", "3.0 m / 2.0 m（本次測試用 1.0 m）", "起飛 3 m 後初始化；建議低於 2 m 視為著地（見 5.4）"],
    ["max_ref_age", "None（不限）", "允許比對任何年齡的關鍵幀，即開啟迴圈閉合"],
    ["max_speed", "20 m/s", "超過視為錯誤跳動"],
    ["高度輸入", "Pixhawk 相對高度（m）", "每張即時讀取"],
    ["起始航向", "起飛時 Pixhawk 羅盤（真北）＋相機安裝角", "安裝角需另行校正"],
    ["拍照頻率", "1 Hz（轉彎時建議 2–3 Hz）", "巡航地速約 2 m/s"],
], widths=[4.4, 4.6, 8.0])

doc.add_heading("7.2 預估精度（依 11/29 單趟飛行）", 2)
table(["項目", "預估值", "條件"], [
    ["位置 RMSE", "約 6–10 m", "50 m 高度、249 m 航程、約 3.5 分鐘、羅盤誤差 ≤ 5°"],
    ["最大誤差", "約 14 m（羅盤誤差 ±5° 時 9–21 m）", "出現在快速大轉彎之後"],
    ["相對航程", "RMSE 約 2.6%、最大約 5.6% 飛行距離", "同上"],
    ["快速轉彎影響", "每次 100°+ 快速轉向約增加 5–9 m", "3 秒內轉 115° 時"],
    ["返航迴圈閉合", "回到先前飛過的地面時，該段誤差降低約 20–30%", "需有可比對的地面紋理、高度相近；單程直線飛行無此效果"],
    ["每 5° 羅盤誤差", "RMSE 約 ±3 m", "見 5.3"],
    ["自估精度 hacc", "本次 1.5–12 m", "可作為 GPS_INPUT 的 horiz_accuracy"],
    ["計算時間", "PC 0.3 s/張（約 165 ms + 每張參考影像 40 ms）；Jetson 預估 0.6–1.0 s/張（未實測）", "1 Hz 拍照可行，需實測確認"],
    ["記憶體", "每張關鍵幀約 1.3 MB；20 分鐘飛行約 150 MB", "Orin Nano 8 GB 足夠"],
], widths=[3.6, 6.4, 7.0])
note("以上僅依一趟飛行，σ 與焦距亦在同一趟上選出；請以下一趟飛行直接套用本參數做獨立驗證後再確認。")

doc.add_heading("7.3 使用方式", 2)
code([
    "from kf_vo import KeyframeVO, local_to_enu, enu_to_latlon",
    "vo = KeyframeVO(f_px=1170, tilt_sigma_deg=8)",
    "# 每拍一張（依時間順序）：",
    "r = vo.update(gray, rel_alt_m, t_seconds)",
    "# r: status, ok, x, y（起飛點為原點；x=第一張影像右方、y=上方）、vx, vy、",
    "#    yaw_deg, tilt_deg, n_points, refs, oldest_ref_age, hacc, ms",
    "e, n = local_to_enu(r['x'], r['y'], heading_deg)     # heading_deg = 起飛時羅盤 + 安裝角",
    "lat, lon = enu_to_latlon(e, n, home_lat, home_lon)",
])

# ================================================================ next steps
doc.add_heading("八、下一步建議", 1)
for title, items in [
    ("1. 拍照時同步記錄姿態（最優先）", [
        "羅盤航向 yaw：最重要。雲台通常只穩定 roll / pitch，相機的偏航會跟著機頭轉，因此 yaw 對 cam1 仍然直接有用：(a) 取代本次的起始航向代用值；(b) 每張都有絕對航向，可抑制轉彎時的航向估計誤差；(c) 可校正相機與機頭的安裝角。",
        "雲台本身的角度（若雲台可回報，例如 MAVLink MOUNT_STATUS / GIMBAL_DEVICE_ATTITUDE_STATUS）：這才是相機真正的傾斜。已知後可消除「傾斜／平移模糊」，第二個轉彎的約 9 m 誤差可望消失。",
        "機身 roll / pitch（ATTITUDE）：有雲台時不會直接拿來修正相機，但記錄成本很低，用途是診斷：若快速轉彎時機身傾斜很大，而 VO 估出的相機傾斜也同時跳高，就表示雲台跟不上；若機身傾斜不大，則是 VO 估錯。雲台無法回報角度時，也可作為次佳的參考。"]),
    ("2. 下一趟飛行做獨立驗證", [
        "直接套用 f = 1170 px、σ = 8°，不再調整，以確認參數可沿用（GPS 照常記錄作為真值）。"]),
    ("3. 轉彎策略", [
        "限制轉向速率（ATC_RATE_Y_MAX）或採不轉機頭模式（WP_YAW_BEHAVIOR = 0）；轉彎時提高拍照頻率到 2–3 Hz。"]),
    ("4. 焦距正式校正", [
        "在 1280×720 模式下以棋盤格校正 cam1（焦距、主點、畸變），即完全不需 GPS 校正比例。"]),
    ("5. Jetson 實機計算時間", [
        "在 Orin Nano 上量測每張處理時間；若超過 1 s，可減少特徵點（例如 1500）或縮小工作影像。"]),
    ("6. 航線規劃與著地門檻", [
        "長時間無 GPS 飛行時，讓航線每隔一段時間經過 Home 或先前的航點，使迴圈閉合有機會發揮作用。",
        "著地門檻 ground_alt 改為約 2 m，避免最後幾張低空影像送出異常位置。"]),
    ("7. 送入 Pixhawk（日後）", [
        "依指示暫不實作。屆時以 GPS_INPUT 送出 lat/lon、vn/ve 與 hacc（gps_sim.send_gps_input 已有介面）。"]),
]:
    doc.add_heading(title, 3)
    for it in items: bullet(it)

# ================================================================ appendix
doc.add_heading("附錄　輸出檔案", 1)
table(["檔案", "說明"], [
    ["gpsless_VO_image/kf_vo.py", "即時關鍵幀 VO 核心模組（KeyframeVO、local_to_enu、enu_to_latlon）"],
    ["KF_VO_result_cam1_20261129.csv", "逐張結果：VO 位置、GPS、誤差、傾斜、參考影像、hacc、計算時間"],
    ["KF_VO_path_cam1.png", "航跡圖（圖 1）"],
    ["KF_VO_compare_cam1.png", "三方法比較圖（圖 2）"],
    ["KF_VO_anim_cam1.mp4 / .gif", "與 GPS 對照的動畫"],
    ["scripts/kf_replay.py", "逐張重播（模擬即時）"],
    ["scripts/kf_eval.py", "評估（GPS 從起飛失效）"],
    ["scripts/kf_plots.py、animate_kf.py", "繪圖與動畫"],
    ["scripts/kf_*.json / .log", "各參數組合的重播結果（kf_final = 採用設定；kf_nolc = 關掉迴圈閉合）"],
], widths=[6.2, 10.8])

out = os.path.join(D, "VO_cam1即時關鍵幀分析報告_20261202.docx")
doc.save(out); print(out)
