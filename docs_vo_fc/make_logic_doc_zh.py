"""《VO 送入飛控（vo_fc.py）程式流程、邏輯與使用說明》（繁體中文）-> HTML -> PDF（Edge 列印）。
程式行數在產生文件時從 vo_fc.py / vo_cap.py / vo_core.py / run_vo_fc.sh 自動搜尋，程式改了重跑本檔即可更新。"""
import os, re, subprocess

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
SRC = {n: open(os.path.join(ROOT, n), encoding='utf-8').read().splitlines() for n in
       ('vo_fc.py', 'vo_cap.py', 'vo_core.py', 'run_vo_fc.sh', 'sitl_vo_fc.py')}
COMMIT = subprocess.run(['git', 'log', '-1', '--format=%h %cd', '--date=short', '--', 'vo_fc.py'], cwd=ROOT,
                        capture_output=True, text=True).stdout.strip()


def ln(f, pat, after=0):
    """line number (1-based) of the first line after `after` containing `pat` -- must exist"""
    for i, s in enumerate(SRC[f][after:], after + 1):
        if pat in s:
            return i
    raise SystemExit(f"not found in {f}: {pat}")


def L(f, pat, end=None, after=0):
    a = ln(f, pat, after)
    if end is None:
        return f"<span class=src>{f}:{a}</span>"
    b = ln(f, end, a - 1)
    return f"<span class=src>{f}:{a}–{b}</span>"


def fn_end(f, start_pat):
    """last line of the def/class starting at start_pat (next line with the same or smaller indent)"""
    a = ln(f, start_pat)
    ind = len(SRC[f][a - 1]) - len(SRC[f][a - 1].lstrip())
    b = a
    for i in range(a, len(SRC[f])):
        s = SRC[f][i]
        if s.strip() and len(s) - len(s.lstrip()) <= ind and not s.lstrip().startswith(('#', ')', '"""')):
            break
        if s.strip():
            b = i + 1
    return f"<span class=src>{f}:{a}–{b}</span>"


N = {f: len(v) for f, v in SRC.items()}

html = f"""<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><title>VO 送入飛控 程式流程與使用說明</title>
<style>
@page {{ size: A4; margin: 14mm; }}
body {{ font-family: 'Microsoft JhengHei', 'Segoe UI', sans-serif; font-size: 10pt; color: #222; line-height: 1.55; }}
h1 {{ font-size: 18pt; color: #1F3A5F; margin: 0 0 2px 0; }}
h2 {{ page-break-after: avoid; font-size: 13pt; color: #1F3A5F; border-bottom: 2px solid #1F3A5F; padding-bottom: 2px; margin: 16px 0 6px 0; }}
h3 {{ page-break-after: avoid; font-size: 11pt; color: #1F3A5F; margin: 11px 0 4px 0; }}
.sub {{ color: #555; margin-bottom: 8px; }}
table {{ page-break-inside: avoid; border-collapse: collapse; width: 100%; font-size: 9pt; margin: 4px 0 8px 0; }}
th {{ background: #1F3A5F; color: white; padding: 4px 5px; text-align: left; font-weight: 600; }}
td {{ border-bottom: 1px solid #ddd; padding: 3px 5px; vertical-align: top; }}
td.nw, th.nw {{ white-space: nowrap; }}
.box {{ background: #F3F6FA; border-left: 4px solid #1F3A5F; padding: 6px 10px; margin: 6px 0; }}
.warn {{ background: #FDECEA; border-left: 4px solid #C0392B; padding: 6px 10px; margin: 6px 0; }}
.note {{ background: #FFF8E1; border-left: 4px solid #E0A800; padding: 5px 10px; margin: 6px 0; font-size: 9.5pt; }}
code {{ font-family: Consolas, monospace; font-size: 8.8pt; background: #f2f2f2; padding: 0 3px; }}
pre {{ font-family: Consolas, monospace; font-size: 8.6pt; background: #f4f4f4; border: 1px solid #ddd; padding: 6px 8px; margin: 4px 0 8px 0; white-space: pre-wrap; page-break-inside: avoid; }}
.src {{ font-family: Consolas, monospace; font-size: 8.4pt; color: #8A3B12; background: #FBEFE7; padding: 0 3px; white-space: nowrap; }}
ul, ol {{ margin: 3px 0; padding-left: 20px; }} li {{ margin: 3px 0; }}
.pb {{ page-break-before: always; }}
.flow {{ display: flex; flex-direction: column; align-items: center; margin: 6px 0; page-break-inside: avoid; }}
.fb {{ border: 1.5px solid #1F3A5F; border-radius: 5px; background: #F3F6FA; padding: 4px 10px; width: 88%; font-size: 9pt; }}
.fb.dec {{ background: #FFF8E1; border-color: #E0A800; }}
.fb.out {{ background: #E2F0D9; border-color: #4E8A3A; }}
.fb.bad {{ background: #FDECEA; border-color: #C0392B; }}
.ar {{ color: #1F3A5F; font-size: 11pt; line-height: 1.1; }}
.cols {{ display: flex; gap: 8px; }} .cols > div {{ flex: 1; }}
.toc li {{ margin: 1px 0; }}
</style></head><body>

<h1>VO 送入飛控（vo_fc.py）程式流程、邏輯與使用說明</h1>
<div class=sub>適用程式：vo_fc.py / vo_cap.py / vo_core.py / run_vo_fc.sh（最後修改 commit {COMMIT}）・
文中 <span class=src>檔名:行數</span> 為該版本程式中的位置・2026-12-13</div>

<div class=box><b>這套程式做什麼</b>：Jetson 用下視鏡頭每秒拍一張照片，以視覺里程計（VO）算出無人機的位置，
(1) 送到 Mission Planner 畫成紅線（顯示用），(2) <b>新功能 <code>--vo-to-fc</code></b>：同時當成飛控的「第二顆 GPS」送給 Pixhawk，
讓飛控在沒有 GPS 時也能用 VO 定位導航。舊程式 photo_capture_dualcam_GPS_ATT_VO_imghead*.py 保留不變，這套是複製後改短檔名的新版。</div>

<ol class=toc>
<li>檔案組成</li><li>整體架構與資料流</li><li>程式流程與判斷邏輯（含出處行數）</li><li>使用方式</li>
<li>參數說明</li><li>飛控與 Mission Planner 設定</li><li>試飛步驟與預期結果</li><li>問題排除與已知限制</li></ol>

<h2>1. 檔案組成</h2>
<table><tr><th class=nw>檔案</th><th class=nw>行數</th><th>角色</th><th>來源</th></tr>
<tr><td class=nw><code>vo_fc.py</code></td><td>{N['vo_fc.py']}</td><td><b>主程式（入口）</b>。載入 vo_cap.py，加上 Mission Planner 顯示（MpSender）與送給飛控的 GPS（FcGpsSender）</td><td>複製自 photo_capture_..._imghead_MP.py，新增 --vo-to-fc</td></tr>
<tr><td class=nw><code>vo_cap.py</code></td><td>{N['vo_cap.py']}</td><td>相機拍照、讀 Pixhawk 姿態與位置（GpsReader）、即時 VO 執行緒（LiveVO）、照片命名、vo_log.csv</td><td>複製自 photo_capture_dualcam_GPS_ATT_VO_imghead.py</td></tr>
<tr><td class=nw><code>vo_core.py</code></td><td>{N['vo_core.py']}</td><td>VO 演算法：特徵比對、投影到地面、算位移與旋轉、影像航向、失敗時補旋轉／補位移</td><td>複製自 vo_imghead.py</td></tr>
<tr><td class=nw><code>run_vo_fc.sh</code></td><td>{N['run_vo_fc.sh']}</td><td>Jetson 上的啟動腳本：背景執行、log 檔、status / stop</td><td>複製自 run_..._imghead_MP.sh</td></tr>
<tr><td class=nw><code>sitl_vo_fc.py</code></td><td>{N['sitl_vo_fc.py']}</td><td>電腦上的 ArduPilot SITL 模擬測試（見另一份《SITL 驗證報告》）</td><td>新寫</td></tr></table>

<h2>2. 整體架構與資料流</h2>
<div class=flow>
<div class=fb><b>相機 cam0 / cam1</b>（每 <code>--interval</code> 秒一張）　＋　<b>Pixhawk</b>（姿態 20 Hz、位置 10 Hz，經 UART /dev/ttyTHS1）</div><div class=ar>▼</div>
<div class=fb><b>vo_cap.py 主迴圈</b>：拍照，以拍照時刻向 GpsReader 取內插後的姿態與高度，存檔，把灰階影像丟給 LiveVO 佇列　{L('vo_cap.py', 't_grab[sid] = time.time()')}、{L('vo_cap.py', 'vo.submit(sid, shot')}</div><div class=ar>▼</div>
<div class=fb><b>LiveVO 執行緒</b>（vo_cap.py）：呼叫 vo_core 算這一步，起飛時重設原點，換算成 VO 經緯度，寫 vo_log.csv，呼叫 <code>_row()</code>　{fn_end('vo_cap.py', 'def _process(self')}</div><div class=ar>▼</div>
<div class=fb><b>vo_fc.py 的 _row()</b>：決定這張照片的 VO 位置要不要送出　{fn_end('vo_fc.py', 'def _row(self, **kv)')}</div><div class=ar>▼　　　　　　　　　　▼</div>
<div class=cols style="width:92%">
<div class="fb out"><b>MpSender</b>（顯示）{L('vo_fc.py', 'class MpSender')}<br>V2_EXTENSION 48001 → Pixhawk 轉送 → 數傳 → Mission Planner 紅線</div>
<div class="fb out"><b>FcGpsSender</b>（導航，新）{L('vo_fc.py', 'class FcGpsSender')}<br>每秒 5 次 GPS_INPUT（gps_id 1）→ Pixhawk 的 <b>GPS 2</b> → EKF；nav 模式另外切換 GPS_PRIMARY</div></div>
</div>
<table><tr><th>執行緒</th><th>做什麼</th><th>出處</th></tr>
<tr><td>主執行緒</td><td>拍照迴圈、存檔、送照片給 LiveVO</td><td>{L('vo_cap.py', 'def main():')}</td></tr>
<tr><td>mavlink-gps（GpsReader）</td><td>持續讀 Pixhawk 訊息，保存 10 s 姿態／位置歷史；所有收到的訊息也會經過 FcGpsSender 的 hook</td><td>{L('vo_cap.py', 'class GpsReader')}、{L('vo_cap.py', 'def _run(self):')}</td></tr>
<tr><td>LiveVO</td><td>VO 計算（每張約 0.3–1 s），佇列最多 8 張</td><td>{L('vo_cap.py', 'class LiveVO')}</td></tr>
<tr><td>mp-sender</td><td>VO 位置送 Mission Planner，每 0.5 s 重送</td><td>{L('vo_fc.py', 'class MpSender')}</td></tr>
<tr><td>fc-gps（新）</td><td>GPS_INPUT 5 Hz、參數切換與確認</td><td>{L('vo_fc.py', 'class FcGpsSender')}</td></tr></table>
<p>多個執行緒共用同一條序列埠，<code>lock_writes()</code> 讓每個封包完整寫完才換下一個，避免封包交錯　{fn_end('vo_fc.py', 'def lock_writes(conn)')}。</p>

<div class=pb></div>
<h2>3. 程式流程與判斷邏輯</h2>

<h3>3.1 啟動（vo_fc.py main）</h3>
<ol>
<li>解析 vo_fc 自己的參數（<code>--mp-*</code>、<code>--vo-to-fc</code>、<code>--fc-*</code>），其餘交給 vo_cap.py　{fn_end('vo_fc.py', 'def parse():')}</li>
<li>把 vo_cap 的 <code>connect_pixhawk</code> 和 <code>LiveVO</code> 換成加了功能的版本，然後執行 vo_cap 的 main　{L('vo_fc.py', 'P.connect_pixhawk, P.LiveVO = connect, LiveVOtoMP')}</li>
<li>連上 Pixhawk 後（<b>在 GpsReader 啟動前</b>，否則參數回覆會被它讀走）：若 <code>--vo-to-fc</code> 不是 off，讀飛控參數並檢查　{L('vo_fc.py', "state['params0'] = fc_check(conn")}；
檢查內容　{fn_end('vo_fc.py', 'def fc_check(conn, mode)')}：
<ul><li><code>GPS2_TYPE</code>（舊韌體 <code>GPS_TYPE2</code>）≠ 14 → 警告「飛控會忽略 VO GPS」</li>
<li><code>GPS_AUTO_SWITCH</code> = 2（blend）→ 警告「會把 VO 和真 GPS 平均」</li>
<li><code>EK3_SRC1_POSXY</code> 或 <code>VELXY</code> ≠ 3 → 警告「EKF 不用 GPS」</li>
<li>gps2 模式但 <code>GPS_AUTO_SWITCH 0</code> 且 <code>GPS_PRIMARY 0</code> → 提示「VO 永遠不會被用到」</li>
<li>讀到的 GPS_AUTO_SWITCH / GPS_PRIMARY 原值存起來，程式結束時還原</li></ul></li>
<li>建立 LiveVO 時，若 <code>--mp-cam</code> 那顆相機有 VO 且有 Pixhawk，建立並啟動 FcGpsSender，log 寫到 <code>&lt;執行資料夾&gt;/vo_fc_log.csv</code>　{L('vo_fc.py', "state['fc'] = FcGpsSender(")}</li>
</ol>

<h3>3.2 VO 每一步怎麼算（vo_core.py process）</h3>
<p>{fn_end('vo_core.py', 'def process(self, gray')}。每張照片和上一張比對，依序檢查，<b>任何一項不過就判為「這一步失敗」</b>（原因寫在 vo_log.csv 的 reason 欄）：</p>
<table><tr><th>順序</th><th>檢查</th><th>失敗原因（reason）</th><th>出處</th></tr>
<tr><td>1</td><td>是不是第一張</td><td><code>first frame</code></td><td>{L('vo_core.py', "out['reason'] = 'first frame'")}</td></tr>
<tr><td>2</td><td>有沒有相對高度（決定比例尺）</td><td><code>no relative altitude</code></td><td>{L('vo_core.py', "'no relative altitude'")}</td></tr>
<tr><td>3</td><td>有沒有姿態</td><td><code>no attitude</code></td><td>{L('vo_core.py', "'no attitude'")}</td></tr>
<tr><td>4</td><td>兩張都至少 8 個 SIFT 特徵點</td><td><code>too few features</code></td><td>{L('vo_core.py', "'too few features'")}</td></tr>
<tr><td>5</td><td>比對成功數（Lowe 0.75）≥ <code>--vo-min-inliers</code>（20）</td><td><code>only N matches</code></td><td>{L('vo_core.py', "f'only {len(good)} matches'")}</td></tr>
<tr><td>6</td><td>用姿態把特徵投影到地面後，可用點 ≥ 20（太斜的射線丟掉）</td><td><code>only N usable rays</code></td><td>{L('vo_core.py', "usable rays'")}</td></tr>
<tr><td>7</td><td>RANSAC 相似轉換內點 ≥ 20</td><td><code>only N RANSAC inliers</code></td><td>{L('vo_core.py', "RANSAC inliers'")}</td></tr></table>
<p>通過後：由轉換矩陣取出旋轉 <code>rot</code> 與位移，位移轉到固定的影像航向座標，累加到總位移，影像航向 <code>psi</code> 減去 rot　{L('vo_core.py', 'rot = math.degrees(math.atan2(A[1, 0], A[0, 0]))', 'self.psi -= rot')}。</p>

<h3>3.3 影像航向錨定（何時開始不靠羅盤）</h3>
<ul>
<li>在<b>錨定完成前</b>，航向 = 當下羅盤（anchor = 羅盤 − psi）　{fn_end('vo_core.py', 'def anchor(self, compass_now)')}</li>
<li>每一步成功、<b>高度 ≥ <code>--anchor-min-alt</code>（10 m）</b>、<b>速度 ≥ <code>--anchor-min-speed</code>（1 m/s）</b>時，收一個樣本（羅盤 − psi）　{L('vo_core.py', 'if not self.anchor_locked and cur')}</li>
<li>收滿 <code>--anchor-frames</code>（20）個 → 鎖定，anchor = 樣本的圓形平均；之後<b>完全不用羅盤</b>，航向 = psi + anchor</li></ul>

<h3>3.4 VO 失敗時的補救</h3>
<table><tr><th class=nw>補救</th><th>條件</th><th>做法</th><th>出處</th></tr>
<tr><td class=nw>補旋轉</td><td>這步失敗，且錨定視窗已開始（有樣本）</td><td>psi 加上兩張照片之間的<b>羅盤變化量</b>（只用差值，不受羅盤固定偏差影響）。關閉：<code>--no-yaw-bridge</code></td><td>{fn_end('vo_core.py', 'def _bridge_yaw(self, out, att)')}</td></tr>
<tr><td class=nw>補位移</td><td>這步失敗、上一張高度 ≥ 10 m、至少有 2 步成功紀錄、連續補的時間 ≤ <code>--fill-max-s</code>（3 s）</td><td>用最近 3 步成功的<b>平均速度</b> × 這步的時間。超過 3 s 就停在原地等 VO 恢復。關閉：<code>--no-fail-fill</code></td><td>{fn_end('vo_core.py', 'def _fill(self, out)')}</td></tr></table>
<div class=note>補位移不會重複計算：每一張照片都會成為下一步的「上一張」（{L('vo_core.py', 'prev, self.prev = self.prev, cur')}），所以失敗後下一步成功時只量下一個間隔。</div>

<h3>3.5 起飛時重設 VO 原點（vo_cap.py）</h3>
<p>{L('vo_cap.py', 'reset_now = (self.origin_reset_alt > 0')}：每顆相機<b>第一次</b>出現相對高度 ≥ <code>--origin-reset-alt</code>（2 m）的照片，
把累積位移歸零，原點改成這張照片的真 GPS 位置（vo_log.csv 的 origin_reset = 1）。地面上搬動飛機、VO 在草地上失敗等誤差全部丟掉。
在這之前，VO 原點 = 第一張照片的 GPS 位置。VO 經緯度 = 原點 GPS ＋ 累積位移　{L('vo_cap.py', "vo_ll = latlon_from_ne(p0, o['cum_ne'])")}。</p>

<h3>3.6 哪些照片的 VO 位置會送出（vo_fc.py _row）</h3>
<p>{fn_end('vo_fc.py', 'def _row(self, **kv)')}，每張照片處理完呼叫一次。<b>只處理 <code>--mp-cam</code> 那顆相機</b>，且有 VO 經緯度，並符合下列任一條件才送給顯示與飛控：</p>
<table><tr><th>條件</th><th>意義</th><th>給 FcGpsSender 的標記</th></tr>
<tr><td><code>vo_ok</code></td><td>這一步 VO 成功</td><td>good = True（起飛重設那張除外）</td></tr>
<tr><td>first（沒有上一張）</td><td>第一張：VO = 起點 GPS</td><td>reset = True</td></tr>
<tr><td>origin_reset = 1</td><td>起飛重設原點那張（即使它的 VO 失敗）</td><td>reset = True</td></tr>
<tr><td>fill_north_m 有值</td><td>失敗但用平均速度補了位移</td><td>filled = True（不算成功步）</td></tr></table>
<p>失敗而且沒有補位移的照片<b>不送</b>，FcGpsSender 會繼續用上一個位置推算，直到逾時。</p>

<div class=pb></div>
<h3>3.7 FcGpsSender.update()：收到一個新 VO 位置</h3>
<p>{fn_end('vo_fc.py', 'def update(self, lat, lon, alt_msl, t_shot')}</p>
<ul>
<li><b>VO 步速度</b>：和上一個位置比，時間差 0.2–5 s 時，速度 = 位移 ÷ 時間，記下這個速度代表的時刻（兩張照片中間）</li>
<li><b>累積路徑長</b>（用來放大回報的誤差 hacc）</li>
<li><b>reset</b>（第一張或起飛重設）：速度、路徑長、成功步數歸零，並標記「已起飛」</li>
<li>相對高度 ≥ 2 m 也標記「已起飛」</li>
<li><b>成功步數 n_good</b>：成功 +1；補位移的步不加也不歸零；失敗歸零</li>
<li>連續補位移次數 n_fill_row（用來放大 hacc 與速度誤差）</li></ul>

<h3>3.8 FcGpsSender 送出迴圈：每 0.2 s 一次</h3>
<p>迴圈　{L('vo_fc.py', '    def run(self):', 'WARNING: FC: sending failed', after=ln('vo_fc.py', 'class FcGpsSender'))}；每次送出　{fn_end('vo_fc.py', 'def _send(self, now, p, v')}</p>
<div class=flow>
<div class=fb>age = 現在 − 最新 VO 位置的拍照時間</div><div class=ar>▼</div>
<div class="fb dec"><b>判斷 1：VO 是否中斷</b>　age &gt; <code>--fc-timeout-s</code>（2.5 s）？　{L('vo_fc.py', 'lost = age > self.timeout_s')}<br>
是 → fix_type 0（無定位），成功步數歸零　{L('vo_fc.py', 'if lost:                                 # after a loss')}</div><div class=ar>▼</div>
<div class="fb dec"><b>判斷 2（只在 nav 模式）：要不要切換導航來源</b>　{L('vo_fc.py', "if self.mode == 'nav':", after=ln('vo_fc.py', 'def _send(self'))}<br>
・正在用 VO 導航且 VO 中斷 → <b>GPS_PRIMARY 0</b>（退回 GPS 1）<br>
・沒在用 VO、VO 沒中斷、<b>已起飛</b>、<b>成功步數 ≥ <code>--fc-nav-after</code>（5）</b> → <b>GPS_AUTO_SWITCH 0、GPS_PRIMARY 1</b>（改用 VO 導航）</div><div class=ar>▼</div>
<div class=fb><b>延遲補償</b>：位置 = 拍照時的 VO 位置 ＋ 飛控 EKF 從拍照時刻到（現在 − <code>--fc-lag-s</code> 0.2 s）的位移　{L('vo_fc.py', 't_to = now - self.lag_s', 'lon_x = lon + math.degrees')}<br>
（EKF 位置歷史來自 GLOBAL_POSITION_INT，保留 5 s　{fn_end('vo_fc.py', 'def _hook(self, _conn, msg)')}；沒有歷史時才退而用 VO 速度外推）</div><div class=ar>▼</div>
<div class=fb><b>速度</b>（<code>--fc-vel vo</code>）= VO 步速度 ＋ 飛控從那個時刻到現在的速度變化　{L('vo_fc.py', "elif self.vel == 'vo' and v_step is not None:")}</div><div class=ar>▼</div>
<div class=fb><b>精度</b>：hacc = <code>--fc-hacc0</code>（1 m）＋ <code>--fc-hacc-per-m</code>（0.02）× 路徑長 ＋ <code>--fc-hacc-fill</code>（2 m）× 連續補位移次數，上限 99 m；
速度精度 = <code>--fc-sacc</code>（1 m/s）＋ 0.5 × 連續補位移次數　{L('vo_fc.py', 'hacc = min(99.0')}</div><div class=ar>▼</div>
<div class="fb out"><b>送出 GPS_INPUT</b>　{L('vo_fc.py', 'self.mav.gps_input_send(')}，寫一行 vo_fc_log.csv</div></div>
<table><tr><th>GPS_INPUT 欄位</th><th>送的值</th></tr>
<tr><td>gps_id</td><td>1（= 飛控的第二顆 GPS）</td></tr>
<tr><td>fix_type</td><td>3（3D）；VO 中斷時 0</td></tr>
<tr><td>lat / lon</td><td>延遲補償後的 VO 位置</td></tr>
<tr><td>alt</td><td>拍照時飛控的海拔高度（氣壓計），EKF 高度仍用氣壓計（EK3_SRC1_POSZ 1）</td></tr>
<tr><td>vn / ve</td><td>上述速度；vd 不送（ignore flag）</td></tr>
<tr><td>horiz_accuracy / speed_accuracy / hdop</td><td>hacc / sacc / hacc ÷ 2（限制 0.7–9.9）</td></tr>
<tr><td>satellites_visible</td><td>6（比真 GPS 少，所以 GPS_AUTO_SWITCH 1 時飛控優先用真 GPS）　{L('vo_fc.py', 'self.sats = sats if sats is not None else 6')}</td></tr>
<tr><td>time_week / time_week_ms</td><td>由 Jetson 系統時間換算的 GPS 時間　{L('vo_fc.py', 'week, week_ms = ')}</td></tr></table>

<h3>3.9 飛控參數的切換、確認與還原</h3>
<ul>
<li>切換：{fn_end('vo_fc.py', 'def _nav(self, on, why)')}。設參數不在送出迴圈裡等待回覆：放進待確認清單　{fn_end('vo_fc.py', 'def _set_param(self, name, value)')}</li>
<li>每 0.5 s 重送 PARAM_SET，直到收到飛控回覆的 PARAM_VALUE 等於目標值；10 次沒回覆就印警告放棄　{fn_end('vo_fc.py', 'def _params_tick(self, now)')}</li>
<li>回覆在 GpsReader 讀訊息時經由 hook 取得　{fn_end('vo_fc.py', 'def _hook(self, _conn, msg)')}</li>
<li>程式結束（正常結束或 <code>run_vo_fc.sh stop</code>）：若曾切換過，把 GPS_PRIMARY、GPS_AUTO_SWITCH 改回啟動時讀到的值，送 3 次　{L('vo_fc.py', '    def stop(self):', 'self.conn.message_hooks.remove', after=ln('vo_fc.py', 'class FcGpsSender'))}</li></ul>
<div class=warn>如果程式被強制終止（kill -9、斷電、當機），還原不會執行，飛控會留在 GPS_PRIMARY 1。飛完一定要在 Mission Planner 確認（第 6 節）。</div>

<h3>3.10 判斷條件總表</h3>
<table><tr><th>情況</th><th>gps2 模式</th><th>nav 模式</th><th>出處</th></tr>
<tr><td>在地面（第一張照片起）</td><td colspan=2>送 GPS_INPUT（VO ≈ 起點 GPS，fix 3、6 顆衛星）；飛控用 GPS 1</td><td>{L('vo_fc.py', 'first = not kv.get')}</td></tr>
<tr><td>起飛 ≥ 2 m</td><td colspan=2>VO 原點重設到當下 GPS；成功步數歸零</td><td>{L('vo_cap.py', 'reset_now = (self.origin_reset_alt')}</td></tr>
<tr><td>起飛後連續 5 步成功</td><td>無動作（飛控自己選）</td><td>設 GPS_AUTO_SWITCH 0、GPS_PRIMARY 1 → 用 VO 導航</td><td>{L('vo_fc.py', '_nav(True')}</td></tr>
<tr><td>單步失敗、有補位移</td><td colspan=2>照送，hacc +2 m，速度精度 +0.5</td><td>{L('vo_fc.py', 'hacc = min(99.0')}</td></tr>
<tr><td>失敗不補（&lt; 2.5 s）</td><td colspan=2>用上一個位置＋飛控位移繼續送</td><td>{L('vo_fc.py', 't_to = now - self.lag_s')}</td></tr>
<tr><td>2.5 s 沒有新 VO</td><td>fix 0；真 GPS 有 fix 時飛控本來就用它</td><td>fix 0，GPS_PRIMARY 0 → 退回 GPS 1</td><td>{L('vo_fc.py', '_nav(False')}</td></tr>
<tr><td>VO 恢復</td><td>fix 3</td><td>重新累積 5 步成功才切回 VO</td><td>{L('vo_fc.py', 'self.n_good = 0', after=ln('vo_fc.py', 'def _send(self'))}</td></tr>
<tr><td>真 GPS 失效</td><td>GPS_AUTO_SWITCH 1 → 飛控自動改用 GPS 2（VO）</td><td>已在用 VO，不受影響</td><td>（飛控行為）</td></tr>
<tr><td>真 GPS 與 VO 都沒有</td><td colspan=2>飛控 EKF failsafe → FS_EKF_ACTION（1 = LAND）。SITL 實測約 9.7 s</td><td>（飛控行為）</td></tr>
<tr><td>程式結束</td><td>無</td><td>還原 GPS_PRIMARY、GPS_AUTO_SWITCH</td><td>{L('vo_fc.py', "if self.mode == 'nav' and self.n_switch:")}</td></tr></table>

<div class=pb></div>
<h2>4. 使用方式</h2>
<h3>4.1 在 Jetson 上用啟動腳本（建議）</h3>
<pre>cd ~/gpsless_VO_image
git pull                                  # 取得最新程式
./run_vo_fc.sh                            # 只顯示在 Mission Planner（同舊程式）
./run_vo_fc.sh --vo-to-fc gps2            # ＋ VO 當飛控備援 GPS
./run_vo_fc.sh --vo-to-fc nav             # ＋ 起飛後用 VO 導航
./run_vo_fc.sh status                     # 是否在執行、log 位置、最後幾行 VO / FC 訊息
./run_vo_fc.sh stop                       # 停止（會還原飛控參數）
./run_vo_fc.sh help                       # 列出所有參數
./run_vo_fc.sh mptest 60                  # 地面測試 Mission Planner 顯示（不拍照）</pre>
<p>腳本預設參數　{L('run_vo_fc.sh', 'DEFAULT_ARGS=(')}：<code>--port /dev/ttyTHS1 --baud 57600 --cam both --calib1 calib_cam1.json --exposure-ms 1 5 --shots 300 --interval 1 --self-check</code>，
後面加的參數會覆蓋同名預設。程式在背景執行，輸出只寫到 <code>logs/vo_fc_&lt;時間&gt;.log</code>，終端機只是用 tail 跟著看（Ctrl+C 只停止觀看，程式繼續跑）。
SSH 斷線不影響程式。</p>
<h3>4.2 輸出檔案</h3>
<table><tr><th>檔案</th><th>內容</th></tr>
<tr><td><code>photo_obtained/&lt;時間&gt;_vo_cam1/</code></td><td>照片（檔名含 GPS、姿態、VO 位置與誤差）、photo_log.csv、vo_log.csv</td></tr>
<tr><td><code>…/vo_fc_log.csv</code></td><td><b>每次送給飛控的 GPS_INPUT</b>：t、lat、lon、alt、fix、hacc_m、vn、ve、age_s（VO 延遲）、path_m、nav_on（1 = 在用 VO 導航）、comp_n_m / comp_e_m（延遲補償量）</td></tr>
<tr><td><code>logs/vo_fc_&lt;時間&gt;.log</code></td><td>程式輸出；FC: 開頭的行是送飛控相關訊息</td></tr></table>
<h3>4.3 log 中要注意的訊息</h3>
<table><tr><th>訊息</th><th>意思</th></tr>
<tr><td><code>FC: Pixhawk GPS2_TYPE 14, GPS_AUTO_SWITCH 1, ...</code></td><td>啟動時讀到的飛控設定</td></tr>
<tr><td><code>WARNING: FC: GPS2_TYPE ... is not 14</code></td><td>飛控沒設好，VO 不會被使用</td></tr>
<tr><td><code>FC: VO of CAM1 -&gt; Pixhawk GPS 2 ... mode nav</code></td><td>開始送</td></tr>
<tr><td><code>VO cam1: take-off at shot N ... VO origin reset</code></td><td>起飛，原點重設</td></tr>
<tr><td><code>FC: NAVIGATING ON VO (GPS_PRIMARY 1)</code>、<code>FC: GPS_PRIMARY = 1 confirmed</code></td><td>已切換並經飛控確認</td></tr>
<tr><td><code>FC: VO LOST: no new position for 2.5 s</code></td><td>VO 中斷，送 no fix</td></tr>
<tr><td><code>FC: back to GPS 1 (GPS_PRIMARY 0)</code></td><td>退回真 GPS</td></tr>
<tr><td><code>FC: GPS_INPUT #N fix 3 hacc 1.4 m age 0.9 s v 1.5 m/s [NAV ON VO]</code></td><td>每 10 s 的狀態</td></tr>
<tr><td><code>FC: sent GPS_PRIMARY 0, GPS_AUTO_SWITCH 1 (old values)</code></td><td>結束時已還原</td></tr></table>

<h2>5. 參數說明</h2>
<h3>5.1 vo_fc.py 自己的參數</h3>
<table><tr><th class=nw>參數</th><th class=nw>預設</th><th>說明</th></tr>
<tr><td class=nw><code>--vo-to-fc</code></td><td>off</td><td>off：只顯示；gps2：VO 當備援 GPS 2；nav：起飛後用 VO 導航</td></tr>
<tr><td class=nw><code>--mp-cam</code></td><td>1</td><td>用哪顆相機的 VO 顯示和送飛控（需有該相機的 --calib）</td></tr>
<tr><td class=nw><code>--fc-rate</code></td><td>5</td><td>GPS_INPUT 每秒次數（1–20）</td></tr>
<tr><td class=nw><code>--fc-lag-s</code></td><td>0.2</td><td>送出的位置是「現在減幾秒」，對應飛控 GPS2_DELAY_MS（0 = 預設 0.2 s）</td></tr>
<tr><td class=nw><code>--fc-timeout-s</code></td><td>2.5</td><td>多久沒有新 VO 就送 no fix（nav 模式同時退回 GPS 1）</td></tr>
<tr><td class=nw><code>--fc-nav-after</code></td><td>5</td><td>nav：起飛後幾步成功才切到 VO</td></tr>
<tr><td class=nw><code>--fc-vel</code></td><td>vo</td><td>vo：VO 步速度＋飛控速度變化（建議）；none：不送速度（飛控須設 EK3_SRC1_VELXY 0）；ekf：只供測試，SITL 證實會漂</td></tr>
<tr><td class=nw><code>--fc-hacc0</code> / <code>--fc-hacc-per-m</code> / <code>--fc-hacc-fill</code></td><td>1.0 / 0.02 / 2.0</td><td>回報精度：起點、每公尺路徑增加、每次連續補位移增加（m）</td></tr>
<tr><td class=nw><code>--fc-sacc</code></td><td>1.0</td><td>回報的速度精度（m/s）</td></tr>
<tr><td class=nw><code>--fc-sats</code></td><td>6</td><td>回報衛星數；要比真 GPS 少</td></tr>
<tr><td class=nw><code>--mp-gcs</code> / <code>--mp-period-s</code> / <code>--mp-hold-s</code></td><td>255 / 0.5 / 10</td><td>Mission Planner 顯示：目標系統、重送週期、多久沒新位置就停止顯示</td></tr>
<tr><td class=nw><code>--mp-test S</code></td><td>0</td><td>不拍照，S 秒內送「飛控位置往北 5 m」測試顯示</td></tr></table>
<p>出處：{L('vo_fc.py', "ap.add_argument('--mp-cam'", "ap.add_argument('--fc-sacc'")}</p>
<h3>5.2 vo_cap.py 的主要參數（與舊程式相同）</h3>
<table><tr><th class=nw>參數</th><th class=nw>預設（腳本）</th><th>說明</th></tr>
<tr><td class=nw><code>--interval</code> / <code>--shots</code></td><td>1 / 300</td><td>拍照間隔（秒）、張數（300 張 = 5 分鐘）。間隔要讓相鄰照片有足夠重疊</td></tr>
<tr><td class=nw><code>--cam</code></td><td>both</td><td>0、1 或 both</td></tr>
<tr><td class=nw><code>--calib1</code> / <code>--calib0</code></td><td>calib_cam1.json / 無</td><td>相機校正檔；有校正檔的相機才算 VO</td></tr>
<tr><td class=nw><code>--port</code> / <code>--baud</code></td><td>/dev/ttyTHS1 / 57600</td><td>Pixhawk 序列埠</td></tr>
<tr><td class=nw><code>--mount-yaw1</code> / <code>--mount-yaw0</code></td><td>−7 / −7</td><td>相機影像上方相對機頭的角度（度）</td></tr>
<tr><td class=nw><code>--origin-reset-alt</code></td><td>2</td><td>起飛重設 VO 原點的高度（m）；0 = 不重設</td></tr>
<tr><td class=nw><code>--anchor-frames</code> / <code>--anchor-min-alt</code> / <code>--anchor-min-speed</code></td><td>20 / 10 / 1</td><td>航向錨定：樣本數、最低高度（m）、最低速度（m/s）</td></tr>
<tr><td class=nw><code>--fill-max-s</code>、<code>--no-fail-fill</code>、<code>--no-yaw-bridge</code></td><td>3 / 開 / 開</td><td>失敗補位移的最長時間、關閉補位移、關閉補旋轉</td></tr>
<tr><td class=nw><code>--vo-min-inliers</code></td><td>20</td><td>VO 一步成功所需的最少比對數／內點數</td></tr>
<tr><td class=nw><code>--heading</code></td><td>image</td><td>image：影像航向（建議）；compass：每步用羅盤（舊做法）</td></tr></table>
<p>出處：{L('vo_cap.py', "add_argument('--interval'", "add_argument('--allow-nogps'")}</p>

<div class=pb></div>
<h2>6. 飛控與 Mission Planner 設定</h2>
<h3>6.1 飛控參數（Mission Planner →「設定」→「全部參數表」→ 修改 →「寫入參數」→ 重開飛控）</h3>
<table><tr><th class=nw>參數</th><th class=nw>設定值</th><th>說明</th></tr>
<tr><td class=nw><b><code>GPS2_TYPE</code></b></td><td><b>14</b>（MAV）</td><td><b>必改，改完重開機。</b>韌體 4.5 以前叫 <code>GPS_TYPE2</code></td></tr>
<tr><td class=nw><code>GPS_AUTO_SWITCH</code></td><td>1（預設）</td><td>選較好的 GPS。<b>不可設 2</b>（blend 會把 VO 和真 GPS 平均）。nav 模式由程式自動改 0 再還原</td></tr>
<tr><td class=nw><code>GPS_PRIMARY</code></td><td>0（預設）</td><td>nav 模式由程式自動改 1 再還原</td></tr>
<tr><td class=nw><code>EK3_SRC1_POSXY</code> / <code>EK3_SRC1_VELXY</code></td><td>3 / 3（預設）</td><td>EKF 水平位置、速度用 GPS</td></tr>
<tr><td class=nw><code>EK3_SRC1_POSZ</code></td><td>1（預設）</td><td>高度用氣壓計（VO 不提供高度）</td></tr>
<tr><td class=nw><code>FS_EKF_ACTION</code></td><td>1</td><td>EKF 失效時降落</td></tr>
<tr><td class=nw><code>GPS2_DELAY_MS</code></td><td>0（預設）</td><td>對應 <code>--fc-lag-s 0.2</code>，不要改</td></tr></table>
<p>連接 Jetson 的那個 SERIAL 埠維持原本的 MAVLink 設定（Protocol 2、57600），不需要改。</p>
<h3>6.2 Mission Planner 畫面</h3>
<ul>
<li><b>DualPosition 外掛</b>：不用改，紅線照舊（顯示用，和送飛控無關）。</li>
<li><b>「快速」頁加欄位</b>（在數值上點兩下選取）：<code>gpsstatus2</code>（VO 定位狀態，3 = 正常、0 = VO 中斷）、<code>satcount2</code>（應為 6）、
<code>gpshdop2</code>（= VO 回報精度 ÷ 2，起飛約 0.7，之後隨飛行距離漸增）、<code>gpsstatus</code> / <code>satcount</code>（真 GPS，對照用）。</li>
<li><b>Messages 頁</b>：開機後應看到 <code>GPS 2: specified as MAV</code>，程式開始送後看到 <code>GPS 2: detected MAV</code>。
不應出現 <code>GPS Glitch</code>、<code>EKF variance</code>；出現就照第 7 節的中止方式處理。</li>
<li><b>遙控器</b>：飛行模式開關要有一段是 <b>AltHold 或 Stabilize</b>（不需要 GPS 的模式）作為緊急接管。</li></ul>
<h3>6.3 飛完要檢查</h3>
<p>用過 nav 模式後，在全部參數表按「重新整理參數」，確認 <code>GPS_PRIMARY = 0</code>、<code>GPS_AUTO_SWITCH = 1</code>。若不是（程式被強制終止），手動改回。</p>

<div class=pb></div>
<h2>7. 試飛步驟與預期結果</h2>
<div class=warn><b>每一階段都要：</b>在空曠、無人的場地；低速（≤ 2 m/s，和 VO 驗證過的 13A 相同）；高度 30–50 m；有地面紋理的區域（避免整片草地、水面）；
遙控手隨時準備切 AltHold。<b>上一階段全部通過才進下一階段。</b></div>

<h3>階段 0：地面測試（螺旋槳拆下）</h3>
<table><tr><th>步驟</th><th>預期結果</th></tr>
<tr><td>1. 飛控設 GPS2_TYPE 14，重開機</td><td>Messages：<code>GPS 2: specified as MAV</code>；解鎖前檢查可能出現 GPS 2 相關訊息（還沒收到 VO）</td></tr>
<tr><td>2. 等真 GPS 定位，執行 <code>./run_vo_fc.sh --vo-to-fc gps2</code></td><td>log：<code>FC: Pixhawk GPS2_TYPE 14 …</code>，沒有 WARNING；<code>FC: VO of CAM1 -&gt; Pixhawk GPS 2</code></td></tr>
<tr><td>3. 看 Mission Planner</td><td>Messages：<code>GPS 2: detected MAV</code>；gpsstatus2 = 3、satcount2 = 6；飛控仍用 GPS 1</td></tr>
<tr><td>4. 解鎖再上鎖</td><td>可以解鎖</td></tr>
<tr><td>5. <code>./run_vo_fc.sh stop</code></td><td>不再送 GPS_INPUT，數秒後飛控判 GPS 2 消失（gpsstatus2 變 0）；log 結尾印出送出筆數</td></tr></table>

<h3>階段 1：gps2 模式飛行（真 GPS 正常）</h3>
<table><tr><th>步驟</th><th>預期結果</th></tr>
<tr><td>1. 啟動 <code>--vo-to-fc gps2</code>，確認 GPS 2 detected 後解鎖，Loiter 起飛到 50 m</td><td>2 m 時 log 出現 origin reset；GPS_PRIMARY 一直是 0，飛控用 GPS 1</td></tr>
<tr><td>2. 依 13A 航線用 Loiter / Auto 低速飛 3–5 分鐘，回起飛點降落</td><td>飛行行為與平常相同（VO 只是備援）</td></tr>
<tr><td>3. 飛完比對 <code>vo_fc_log.csv</code> 與 photo_log.csv 的 GPS</td><td><b>通過標準：</b>VO 送出位置與真 GPS 差 RMS ≲ 2 m、最大 ≲ 4 m；fix 0 的時間很少；age_s 多在 0.5–1.5 s</td></tr></table>

<h3>階段 2：nav 模式飛行（真 GPS 正常，當退路）</h3>
<table><tr><th>步驟</th><th>預期結果</th></tr>
<tr><td>1. 啟動 <code>--vo-to-fc nav</code>，解鎖，Loiter 起飛</td><td>起飛後約 5–10 s（約 10 m 以上）log：<code>NAVIGATING ON VO</code>、<code>GPS_PRIMARY = 1 confirmed</code>；
Mission Planner 上飛機位置可能跳 1–2 m（從 GPS 換成 VO）</td></tr>
<tr><td>2. Loiter 懸停 30 s</td><td>飛機穩定懸停，不會來回擺動；地面看實際位置慢慢偏移 ≤ 2–3 m</td></tr>
<tr><td>3. 低速飛 13A 航線（Loiter 手動或 Auto）</td><td>軌跡跟平常相近；Mission Planner 的 GPS 1 軌跡（真實）與飛機位置（VO）差 ≲ 3 m；無 GPS Glitch、無 EKF variance 警告</td></tr>
<tr><td>4. 回起飛點，Loiter 懸停後降落</td><td>實際落點離起飛點 ≲ 3 m（SITL：1.5 m）</td></tr>
<tr><td>5. 程式結束</td><td>log：<code>sent GPS_PRIMARY 0, GPS_AUTO_SWITCH 1</code>；參數表確認已還原</td></tr></table>
<p><b>中止方式（任一即可）：</b>(a) 遙控器切 AltHold，手動飛回；(b) 在 Jetson 執行 <code>./run_vo_fc.sh stop</code>，約 3 s 內把 GPS_PRIMARY 改回 0、退回 GPS 1（拍照停止後 VO 逾時，或程式結束時還原，以先發生者為準）；
(c) Mission Planner 把 GPS_PRIMARY 改 0。</p>

<h3>階段 3：nav 模式中途斷 VO（真 GPS 正常）</h3>
<table><tr><th>步驟</th><th>預期結果</th></tr>
<tr><td>1. 同階段 2，確認已在用 VO 導航並懸停</td><td>—</td></tr>
<tr><td>2. 在 Jetson 執行 <code>./run_vo_fc.sh stop</code>（模擬程式中斷）</td><td>約 3 s 內 GPS_PRIMARY 改回 0（log：<code>back to GPS 1</code> 或 <code>sent GPS_PRIMARY 0</code>），飛控回到 GPS 1，位置可能跳 1–2 m 後穩定懸停；數秒後 gpsstatus2 變 0</td></tr>
<tr><td>3.（選做）低空懸停時讓 VO 連續失敗，例如飛到無紋理的水泥地或水面上方</td><td>2.5 s 沒有新 VO → log <code>VO LOST</code>、<code>back to GPS 1</code>，約 2.7 s 退回 GPS 1（SITL：2.7 s）；回到有紋理處後 5 步再切回 VO</td></tr></table>

<h3>階段 4：真正無 GPS（最後才做）</h3>
<p>拔除或遮蔽 GPS 1 天線（或在階段 2 的條件下多次成功後再考慮）。預期與 SITL 相同：只靠 VO 飛，誤差 ≈ VO 誤差；VO 中斷時飛控沒有位置來源，約 10 s 後 EKF failsafe 降落（落點會漂）。
<b>這階段只能在非常空曠的場地、低高度、短距離進行。</b></p>

<h2>8. 問題排除與已知限制</h2>
<table><tr><th>現象</th><th>可能原因與處理</th></tr>
<tr><td>無法解鎖，PreArm 出現 GPS 2</td><td>程式還沒開始送 → 等開始拍照、出現 <code>GPS 2: detected MAV</code> 再解鎖</td></tr>
<tr><td>gpsstatus2 一直是 0 或沒有欄位</td><td>GPS2_TYPE 不是 14 或沒重開機；log 有 WARNING；或 cam1 沒有校正檔（--calib1）</td></tr>
<tr><td>起飛後沒有切到 VO（nav）</td><td>VO 一直失敗（看 vo_log.csv reason）；高度不到 2 m；log 有 <code>no confirmation for GPS_PRIMARY</code> → 數傳鏈路問題</td></tr>
<tr><td>VO 導航時飛機來回擺動</td><td>立刻切 AltHold。檢查 <code>--fc-vel</code> 是否為 vo；把 vo_fc_log.csv 與 log 帶回分析</td></tr>
<tr><td>飛完 GPS_PRIMARY 還是 1</td><td>程式被強制終止 → 手動改回 0、GPS_AUTO_SWITCH 改回 1</td></tr></table>
<ul>
<li>VO 誤差會隨飛行距離累積（13A 約 270 m 後 1.4 m），長距離、快速、急轉彎時較大。</li>
<li>VO 需要地面紋理與照片重疊；整片草地、水面、陰影或飛太快會連續失敗，超過 2.5 s 就會退回 GPS 1（無 GPS 時降落）。</li>
<li>SITL 驗證用的是 13A 的重播誤差，沒有涵蓋 VO 算錯但沒判為失敗的情況，詳見《SITL 驗證報告》第 6 節。</li></ul>
</body></html>"""

hp = os.path.join(HERE, "vo_fc_程式流程與使用說明.html")
open(hp, "w", encoding="utf-8").write(html)
pdf = os.path.join(HERE, "VO送入飛控_程式流程與使用說明.pdf")
edge = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
tmp = os.path.join(HERE, "_tmp.pdf")
subprocess.run([edge, "--headless", "--disable-gpu", "--user-data-dir=" + os.path.join(os.environ.get("TEMP", HERE), "edge_pdf_profile"),
                "--no-pdf-header-footer", f"--print-to-pdf={tmp}", "file:///" + hp.replace("\\", "/")], check=True, timeout=120)
os.replace(tmp, pdf)
print("wrote", pdf, os.path.getsize(pdf))
