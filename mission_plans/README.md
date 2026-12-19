# 錨定用 AUTO 任務（`--vo-to-fc nav` 試飛）

![航線](vo_anchor_mission_zh.png)

## 檔案

| 檔案 | 內容 |
|---|---|
| `vo_anchor_1loop.waypoints` | **建議先飛這個。** 第 1 圈用 GPS 1 錨定，錨定完成後程式自動切到 VO，第 2 圈全程 VO 導航。水平 521 m，空中約 6.2 分鐘 |
| `vo_anchor_2loop.waypoints` | 同上，VO 再多飛一圈。水平 769 m，空中約 8.4 分鐘（請先確認電池夠） |
| `make_anchor_mission.py` | 產生上面兩個檔案和航線圖；要改高度、速度、懸停時間，改檔案開頭的常數後重跑 |

航點 WP1–WP4 就是 12/19 實際上傳的任務（從 Pixhawk log 讀出），和 12/13A 是同一條航線，VO 在這條航線上已經驗證過（12/13A 機上 RMSE 約 1 m）。航線離西邊的樹林（12/19 VO 連續失敗的地方）至少 30 m。

## 任務內容（1loop 版）

| # | 指令 | 說明 |
|---|---|---|
| 0 | HOME | 上傳後由飛控換成實際 Home |
| 1 | TAKEOFF 50 m | 垂直爬升（約 20 s）。爬升時水平速度太小，幾乎不收錨定樣本 |
| 2 | DO_CHANGE_SPEED 2 m/s | 和 12/19 的 WPNAV_SPEED 200 相同；錨定需要 ≥ 1 m/s |
| 3–6 | WP1 → WP2 → WP3 → WP4 | **第 1 圈**：前 68 m（起飛點 → WP1，約 34 s）是錨定段；預計進入這段約 20–25 s（離起飛點約 44 m）錨定鎖定，程式隨即把 Pixhawk 切到 VO。AUTO 是垂直爬升，爬升時收不到樣本，所以要加速約 2 s + 20 張 × 1 s ≈ 22 s（12/19 手動爬升時已先收了 8 張，所以開始平飛 13 s 就鎖定） |
| 7–10 | WP1 → WP2 → WP3 → WP4 | **第 2 圈**：VO 導航 |
| 11 | LOITER_TIME 30 s | 回到起飛點上空 50 m 懸停（見下方「降落前切回 GPS 1」） |
| 12 | LAND | 原地降落 |

## 飛前

1. Mission Planner →「飛行計劃」→「載入 WP 檔」選 `vo_anchor_1loop.waypoints` →「寫入航點」，再「讀取航點」確認 13 項。
   若當天起飛點和 12/19 差很多，把第 11 項（懸停點）拖到實際起飛點。
2. 參數確認（全部參數表）：`GPS_PRIMARY 0`、`GPS_AUTO_SWITCH 1`、`GPS2_TYPE 14`、`FS_EKF_ACTION 1`、`WP_YAW_BEHAVIOR 0`、`WPNAV_SPEED 200`。
3. Jetson（新版 3df1775）：拍照張數要比預設 300 多（地面等待也會用掉張數，12/19 起飛前就用掉 94 張）：

   ```
   ./run_vo_fc.sh --vo-to-fc nav --shots 480      # 1loop 版（8 分鐘）
   ./run_vo_fc.sh --vo-to-fc nav --shots 600      # 2loop 版（10 分鐘）
   ```

   啟動後 log 要看到 `position reference = real GPS 1`。程式開始後盡快起飛。

## 飛行步驟與預期

| 步驟 | 預期 |
|---|---|
| LOITER 解鎖，手動起飛到 3–5 m | log：`VO origin = GPS 1 position`（起飛原點重設）；**地面不會切到 VO** |
| 切 **AUTO** | 爬升到 50 m；log：`VO ready, navigation waits for the heading anchor lock` |
| 飛往 WP1 途中（約 20–25 s）| log：`heading anchor LOCKED at shot N` → `NAVIGATING ON VO (GPS_PRIMARY 1)` → `GPS_PRIMARY = 1 confirmed`。Mission Planner 上的飛機位置可能小跳 ≲ 1–2 m。VO 有失敗張數時會延後，可能到 WP1 之後才鎖定，這沒有關係：錨定樣本與飛行方向無關，轉彎減速（< 1 m/s）的那幾秒只是不計入 |
| 第 1 圈剩下的部分與第 2 圈 | 已在 VO 上。航線形狀應和 GPS 1 軌跡一致，偏差 ≲ 5 m；Messages 頁不應出現 `GPS Glitch`、`EKF variance` |
| 回起飛點懸停 30 s | 見下一節 |
| LAND | 低於約 5 m 時 VO 會失敗，2.5 s 後程式自動退回 GPS 1（之後整趟留在 GPS 1） |

如果一直沒有切到 VO（VO 失敗太多、錨定沒完成），程式整趟留在 GPS 1，任務照常飛完，這是安全的；飛完再看 vo_log.csv 的 `anchor_n` 和 `reason`。

## 降落前切回 GPS 1（建議）

VO 在低空會失敗，若等到降落途中才退回 GPS 1，EKF 位置會在離地幾公尺時跳一下（跳的量 = 當時 VO 的累積誤差）。比較好的做法是在 **50 m 懸停的 30 s 內** 切回 GPS 1，讓跳動發生在高空：

- Mission Planner 全部參數表把 `GPS_PRIMARY` 改 **0** →「寫入參數」，或
- 在 Jetson 執行 `./run_vo_fc.sh stop`（會停止拍照並把 GPS_PRIMARY、GPS_AUTO_SWITCH 還原）。

懸停時看位置是否穩定後再讓任務繼續 LAND。不切也可以，就是降落時會有上述跳動。

## 中止

- **切 ALT_HOLD**（不需要定位），手動飛回。**不要切 LOITER 或 RTL**：nav 狀態下它們還是用 VO 定位。
- 要讓飛控回到真 GPS：Mission Planner 把 `GPS_PRIMARY` 改 0，或 Jetson `./run_vo_fc.sh stop`。
- 出現 `EKF Failsafe: changed to LAND Mode` 時：切 ALT_HOLD 接手（12/19 第 2 次 LAND 時，failsafe 1 s 後就解除了，但模式會一直停在 LAND）。

## 飛完

1. 全部參數表「重新整理參數」，確認 `GPS_PRIMARY 0`、`GPS_AUTO_SWITCH 1`。
2. 帶回 Jetson 的 `photo_obtained/<時間>_vo_camboth/`（vo_log.csv、vo_fc_log.csv、照片）與 Pixhawk log。
   vo_log.csv 的誤差欄現在是和真實 GPS 1 比，可直接看；vo_fc_log.csv 的 `vlim` 欄顯示速度上限有沒有觸發。
