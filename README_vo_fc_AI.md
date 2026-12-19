# vo_fc_AI 使用說明（審查 20261219b 修正版）

> 這是 Claude 依 `review_1219/Claude_VO_review_20261219.md` 修改的版本。
> **原本的 `run_vo_fc.sh`、`vo_fc.py`、`vo_cap.py`、`vo_core.py` 都沒有改**，兩套可以並存、交替測試。
> 本版只通過離線測試和 SITL 測試，**不代表已經可以實飛**。

## 1. 檔案

| 新檔 | 對應舊檔 | 內容 |
|---|---|---|
| `run_vo_fc_AI.sh` | `run_vo_fc.sh` | 啟動器：執行 `vo_fc_AI.py`。log 寫到 `logs/vo_fc_AI_*.log`，PID 檔是 `vo_fc_AI.pid`，`replay` 子命令改用新路徑 |
| `vo_fc_AI.py` | `vo_fc.py` | 入口，含 Mission Planner 顯示、GPS_INPUT 發送、導航切換 |
| `vo_cap_AI.py` | `vo_cap.py` | 相機、Pixhawk、即時 VO。只改了一行：import `vo_core_AI` |
| `vo_core_AI.py` | `vo_core.py` | VO 數學。新增步進閘門掛勾 `step_check` |
| `vo_failsafe.lua` | （新） | **裝在 Pixhawk 上**的失效保護腳本：Jetson 斷線或 VO 無定位時，飛控自己切回 GPS1 |
| `replay_vo_fc_AI.py` | （新） | 用新程式路徑離線重播一次飛行（照片加 Pixhawk BIN），不改照片檔名 |
| `sitl_vo_fc_AI.py` | `sitl_vo_fc.py` | SITL 閉迴路測試，新增審查要求的故障情境 |

呼叫鏈：`run_vo_fc_AI.sh → vo_fc_AI.py → vo_cap_AI.py → vo_core_AI.py`

## 2. Jetson 上的用法（和舊版相同，只換腳本名）

```bash
./run_vo_fc_AI.sh                      # 只顯示（和舊程式相同）
./run_vo_fc_AI.sh --vo-to-fc gps2      # VO 當備援 GPS2
./run_vo_fc_AI.sh --vo-to-fc nav       # 起飛後導航切到 VO（審查指定的入口）
./run_vo_fc_AI.sh status | stop
./run_vo_fc_AI.sh help                 # 列出所有參數
./run_vo_fc_AI.sh replay photo_obtained/<run> --bin <該次飛行的 .BIN>   # 用新路徑離線重播
```

**請在解鎖（ARM）前啟動程式。** 舊版的 `vo_fc.pid` 還在執行時，新版會拒絕啟動，避免兩支程式搶同一顆相機。

### 新參數（其餘參數同舊版）

| 參數 | 預設 | 意義 |
|---|---|---|
| `--vo-step-gate V` | 3.0 | VO 步進速度與參考速度相差超過 V + K·\|v\| m/s 時拒收 |
| `--vo-step-gate-rel K` | 0.3 | 同上的 K；步進速度超過 20 m/s 一律拒收 |
| `--fc-drift-m M` | 5 | VO 與可信 GPS1 的差距上限 = M + P% × VO 路徑長 |
| `--fc-drift-pct P` | 3 | 同上的 P |
| `--fc-drift-n N` | 3 | 連續 N 張超過上限才判定 |
| `--fc-sacc` | 1.0（同舊版） | 回報給 EKF 的速度精度。0.9 只是**實驗值**，見下方「sacc」 |

## 3. Pixhawk 設定

和舊版相同：`GPS2_TYPE 14`（改完要重開機）、`EK3_SRC1_POSXY 3`、`EK3_SRC1_VELXY 3`、`EK3_SRC1_POSZ 1`，`FS_EKF_ACTION` 保持 1（降落）。

新版在 nav 模式啟動時會檢查以下項目，任何一項不符合或讀不到，就**拒絕 nav**，該次飛行不送任何東西給飛控（拍照、VO、地圖顯示照常）：

- `GPS2_TYPE` 必須是 14
- `EK3_SRC1_POSXY` 必須是 3
- `EK3_SRC1_VELXY` 必須正確
- 上述三項加上 `GPS_PRIMARY`、`GPS_AUTO_SWITCH` 都必須讀得到

### vo_failsafe.lua（建議安裝）

只有飛控自己能處理「Jetson 當機、斷電、線鬆」這類狀況。觸發條件：

- `GPS_PRIMARY` 是 1（正在用 VO），**而且**
- GPS2 沒有 3D 定位，或超過 1.5 秒沒有資料，**而且**
- GPS1 有 3D 定位、至少 6 顆衛星

這時腳本把 `GPS_PRIMARY` 設回 0，並送出訊息 `VOFS: ...`。它也每 200 ms 回報飛控實際使用中的 GPS（`NAMED_VALUE_FLOAT GPSPRI`），vo_fc_AI 用這個值確認回切是否真的完成。

#### 在真的 Pixhawk 上安裝與測試

`vo_failsafe.lua` 目前只在 SITL 測過。以下每一步都通過，才進行下一步。

**1. 確認板子能跑 Lua**
- Mission Planner：**Config → Full Parameter List** 搜尋 `SCR_ENABLE`。搜不到就表示韌體沒有 Lua scripting（1 MB flash 的 `fmuv2` 韌體沒有），不能使用這個腳本。有些 Pixhawk 2.4.8 副廠板只能用 1 MB，以實際查到的為準。
- 記下目前的 `GPS_PRIMARY`、`GPS_AUTO_SWITCH`，測完要還原。

**2. 安裝**
1. 設定 `SCR_ENABLE 1`，重開機。
2. 把 `vo_failsafe.lua` 放到 SD 卡的 `APM/scripts/`（Mission Planner **Config → MAVFTP**，或拔 SD 卡用讀卡機）。
3. 重開機，**Messages** 應該出現 `VOFS: vo_failsafe.lua running`。如果出現 `out of memory` 或 `Scripting:` 錯誤，把 `SCR_HEAP_SIZE` 調大（例如 1.5 倍）再重開機。
4. **Data → Quick** 雙擊空格選 `GPSPRI`，應該顯示 0（GPS1）。

**3. 地面測試**（拆螺旋槳、戶外、GPS1 有 3D fix 和至少 6 顆衛星）

| 測試 | 做法 | 預期 |
|---|---|---|
| A. GPS2 沒資料 | Jetson 不開；手動設 `GPS_AUTO_SWITCH 0`、`GPS_PRIMARY 1` | 1.5 秒內 `VOFS: GPS2 timeout -> GPS_PRIMARY 0 (GPS1 N sats)`，參數讀回 0 |
| B1. GPS2 正常 | Jetson 跑 `./run_vo_fc_AI.sh --vo-to-fc gps2`（只送 GPS2，不改 `GPS_PRIMARY`）；GPS2 有 3D fix 後手動設 `GPS_AUTO_SWITCH 0`、`GPS_PRIMARY 1` | 腳本不動作，`GPSPRI` 變 1 |
| B2. Jetson 停止 | 接 B1，分別用 Ctrl+C、`kill -9 <pid>`、拔 TELEM 線各測一次 | 每次約 1.5 秒出現 `VOFS: GPS2 timeout -> GPS_PRIMARY 0`，`GPSPRI` 回 0 |
| C. GPS1 也不能用 | 室內或拔掉 GPS1，重做 A | 只出現一次 `VOFS: GPS2 lost, GPS1 not usable: no switch (EKF failsafe)`，`GPS_PRIMARY` 維持 1 |

測完把 `GPS_PRIMARY`、`GPS_AUTO_SWITCH` 還原，重開機後再讀一次。腳本用 `param:set`，只改記憶體不寫入 EEPROM；vo_fc_AI 用 PARAM_SET 寫的值一般會存進 EEPROM，所以重開機後 `GPS_PRIMARY` 可能又變回 1。vo_fc_AI 啟動時會改正這個殘留值，但手動測試要自己確認。

**4. 空中測試**（比照 SITL 的 `ai_kill_lua`：1.5 秒切回，GUIDED 飛完航線）
1. 開闊場地、GPS1 良好；遙控器準備切 **AltHold** 接手（AltHold 不需要 GPS）。
2. `./run_vo_fc_AI.sh --vo-to-fc nav` 正常起飛，等 console 出現 `NAV ON` 和 `GPS_PRIMARY = 1 confirmed`。
3. GUIDED 或 AUTO 穩定飛行時，從 ssh 對 vo_fc_AI 下 `kill -9`（程式來不及自己回切，模擬 Jetson 當機）。
4. 預期：約 1.5 秒出現 `VOFS: ... -> GPS_PRIMARY 0`；飛行模式不變、**沒有 EKF failsafe 降落**、位置沒有明顯跳動。
5. 3 秒內沒有 VOFS 訊息或飛機開始漂移：立刻切 AltHold 手動降落。
6. 第二次可改成空中拔 TELEM 線（先確認拔得到而且安全）。

**5. 檢查紀錄**
- Pixhawk BIN：MSG 的 VOFS 訊息、PARM 的 `GPS_PRIMARY` 變化、GPS/GPA 的 instance 切換時間、XKF4 有沒有異常旗標。
- Jetson 的 `vo_fc_log.csv`：`fc_actual` 欄有數值，才表示 vo_fc_AI 收到了腳本的 `GPSPRI` 回報；空白的話，回切確認只靠參數讀回。

全部通過後，`review_1219/Claude_修改及驗證結果_20261219b.md` §10 的「真實 Pixhawk 上的 Lua」才算驗證過。

**限制**：GPS1 也不能用時，腳本不會切換，只剩 EKF failsafe（降落）可以保護。

## 4. 新版行為重點

- **跳點、離群值**：每一個 VO 步進在寫進軌跡**之前**就先驗證。被拒收的步進當作失敗步：航向用陀螺儀橋接，位置用平均速度補位。VO 的累積位置不會吃進錯誤位移，下一張正常的照片也不會沿用錯的座標。拒收原因記在 `vo_log.csv` 的 `reason`（`rejected: ...`）。
- **漂移**：只拿**可信的 GPS1** 來比對，絕不用正在融合 VO 的 EKF。
  - GPS1 可信的條件：3D 定位、至少 6 顆衛星、hacc ≤ 5 m、沒有相對自身 Doppler 的跳動（≥ 5 m 判為跳動，降到 3 m 以下才恢復）、失去定位後已恢復 10 秒以上。
  - 接管前超過上限 → 不接管。接管後超過上限 → 回切 GPS1。
  - GPS1 不可信或沒有定位 → 不依差距做任何判斷。
- **回切確認**：要求、參數讀回、飛控實際使用的來源（Lua 回報）分開記錄。
  - 回切還沒確認之前，GPS2 一律送 fix=0，VO 恢復也一樣。
  - 回切後整趟飛行不再送 fix 給 GPS2，除非加 `--fc-renav`。
  - GPS_INPUT 連續送不出去 → 回切。
  - 飛控自己回到 GPS1（Lua 或外部修改）→ 程式跟隨，不會搶回 VO。
- **啟動與結束**：第一次寫參數之前就開始追蹤。以下任何一種結束方式都會把參數還原並讀回確認：GPS 等待逾時、相機失敗、例外、SIGTERM/SIGHUP、正常結束。
- **位置補償檢查**（mailbox 002）：補償用的 Pixhawk 位置歷史必須連續，位移也要和速度相符；EKF 重設或 glitch 時改用 VO 速度。送出前再做最終連續性檢查：不合理就送 fix=0，超過 `--fc-timeout-s` 就回切，並從目前位置重新開始。
- **接管要求的時機**（mailbox 002）：本包 GPS_INPUT 成功、而且已經連續成功 5 包之後才要求 `GPS_PRIMARY 1`。GPS_INPUT 從來沒成功過，就不會接管。
- **起飛原點**（mailbox 003）：起飛照片（高度 ≥ 2 m）當下 GPS1 可信，原點才算「可信 GPS1 原點」，才允許接管。不可信時（衛星少、hacc 大、剛跳動、剛恢復、衛星數未知）原點改用 EKF 位置、禁止接管。GPS1 恢復可信、而且還沒接管時，自動重取原點。已經有可信原點之後 GPS1 中斷，不影響接管。console 會印出 `position reference = real GPS 1 (trusted)` / `EKF (...)`，以及 `take-off origin made while GPS 1 was NOT trusted`。
- **GPS1 被一致欺騙**（位置和 Doppler 一起偏）：程式**無法識別**。漂移監測會相信 GPS1，把 VO 判為錯誤而回切。
- **sacc**：預設維持 1.0。SITL 裡一次拒收或補位（sacc +0.5）會讓 EKF「GPS glitch」旗標在 1.0 時一直亮到回切，0.9 時會自己清掉。不過 0.9 也改變了 VO 速度的權重；實測速度誤差（13A 正常步 RMS 0.35 m/s；1219 正常步 1.45 m/s、補位步 3.5 m/s）不支持再調低，所以只列為實驗值 `--fc-sacc 0.9`。

## 5. 紀錄檔

`photo_obtained/<run>/vo_fc_log.csv` 新增的欄位：

- `fc_actual`：Lua 回報的實際 GPS
- `src_inferred`：由位置推斷 EKF 跟的是 GPS1 還是 VO
- `gps1_state`：GPS1 的可信狀態
- `drift_m` / `drift_lim_m`：VO 與 GPS1 的差距及當時的上限
- `n_reject` / `last_reject`：拒收次數及最後一次的原因
- console 中的 `position compensation NOT from the Pixhawk (...)`、`sent position would jump ...`：002 新增的兩道檢查

## 6. 測試（Windows 加 Mission Planner 內建的 SITL）

```bash
python sitl_vo_fc_AI.py --track sitl_vo_fc_20261213/track_20261213A_cam1.csv --out <dir> [情境參數]
```

離線測試（不需要 SITL）：

```bash
python -B review_1219/claude_tests_20261219b/check_review2b.py .        # 28/28
python -B review_1219/claude_tests_20261219b/check_review1.py .         # 16/16
python -B review_1219/claude_tests_20261219b/check_review2c.py .        # 10/10 位置補償、接管時機
python -B review_1219/claude_tests_20261219b/check_review3_origin.py "$(pwd -W)"   # 9/9 起飛原點（用 20261219 照片，約 15 分鐘）
```

情境參數、結果和重跑命令都在 `sitl_vo_fc_review1219b/README.md` 和 `review_1219/Claude_修改及驗證結果_20261219b.md`。
