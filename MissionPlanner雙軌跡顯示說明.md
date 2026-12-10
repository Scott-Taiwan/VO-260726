# Mission Planner 同時顯示真實 GPS 與 VO 路線

飛行時，在 Mission Planner 地圖上同時看到兩條路線：**真實 GPS** 和 **VO（視覺里程計）算出的位置**。

程式：`run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh`
（拍照、VO 和紀錄檔都與 `run_photo_capture_dualcam_GPS_ATT_VO_imghead.sh` 相同，只多了傳送到 Mission Planner。）

## 1. 地圖上的顯示

| 顯示 | 意思 |
|---|---|
| Mission Planner 原本的飛行軌跡 | 真實 GPS 路線 |
| **紅線** | VO 算出的路線 |
| **紅點** | VO 目前位置，旁邊顯示與 GPS 的水平距離（公尺） |
| 藍點 | 目前的真實 GPS 位置 |

**只供顯示，不影響飛行。** Pixhawk 只負責轉送，VO 位置不會進入 EKF、GPS 或任何飛行控制。

## 2. 資料怎麼走

```
相機照片 → Jetson 算出 VO 經緯度 → Pixhawk（只轉送）→ 數傳電台 → Mission Planner ＋ DualPosition 外掛
```

## 3. 安裝外掛（Windows 電腦，只需做一次）

1. 關閉 Mission Planner。
2. 把 `DualPosition.dll` 複製到 `C:\Program Files (x86)\Mission Planner\plugins`。
   **不要**把 `DualPosition.cs` 放進去，否則外掛會被載入兩次。
3. 開啟 Mission Planner，到 DATA 畫面，在地圖上按右鍵。看到「**雙座標監看**」就是安裝成功。

想先看效果，可以勾選「雙座標監看 → 離線測試（向北 5 m）」，不需要連飛機。看完**記得取消勾選**，否則看不到真正的資料。

外掛的詳細說明在 DualPosition-1.0 資料夾的《雙座標監看使用手冊》。

## 4. 地面測試（每次更動接線或設定後先做）

1. 接上 Pixhawk，Mission Planner 用數傳連線，等到有 GPS 定位。
2. 在 Jetson 執行：
   ```bash
   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh mptest 60
   ```
3. Mission Planner 應出現紅點，在飛機**北方約 5 公尺**，持續 60 秒。把地圖放大，否則紅點和藍點會疊在一起。

這個測試不開相機，也不能和正式程式同時執行。

## 5. 正式飛行

1. 飛機放在**地面**，等 GPS 定位完成。VO 從第一張照片的 GPS 位置開始算，所以要在起飛前啟動。
2. 啟動：
   ```bash
   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh --shots 600
   ```
   預設只拍 300 張（每秒 1 張，約 5 分鐘），飛得較久要用 `--shots` 加大。
3. 確認 Mission Planner 出現紅點後再起飛。
4. 降落後**先截圖**，再停止程式：
   ```bash
   ./run_photo_capture_dualcam_GPS_ATT_VO_imghead_MP.sh stop
   ```

| 指令 | 用途 |
|---|---|
| `status` | 是否在執行、最近的 VO 結果 |
| `stop` | 提早停止 |
| `help` | 列出所有參數 |
| `mptest 60` | 地面測試 60 秒 |

## 6. 參數

| 參數 | 預設 | 說明 |
|---|---|---|
| `--mp-cam` | 1 | 顯示哪一顆相機的 VO。選 0 時要另外加 `--calib0 calib_cam0.json` |
| `--mp-gcs` | 255 | Mission Planner 的 system ID；0 表示傳給全部 |
| `--mp-period-s` | 0.5 | 重複傳送的間隔（秒） |
| `--mp-hold-s` | 10 | VO 超過這麼久沒有新位置就停止傳送（秒） |

其他參數（`--shots`、`--interval`、`--mount-yaw1` 等）與原本的程式相同。

## 7. 飛行時請注意

- **程式一停，紅線約 3 秒後就消失**，這是外掛的設計。照片和 `vo_log.csv` 仍會保留，之後可用 `plot <資料夾>` 重畫路線。
- **紅線最多保留最近 600 點**，每秒 1 張時約 10 分鐘。
- **起飛初期紅線方向可能偏一個角度**：VO 要先以每秒 1 公尺以上水平飛行約 20 張，方向才會固定。
- **VO 失敗時**：紅點停在最後位置，超過 10 秒仍沒有新位置，紅線就會消失；恢復後會重新開始畫。

## 8. 看不到紅線時

| 狀況 | 檢查 |
|---|---|
| 右鍵沒有「雙座標監看」 | DLL 是否放在正在使用的 Mission Planner 的 `plugins` 資料夾 |
| 只有藍點、沒有紅點 | 用 `status` 看程式是否在執行；Mission Planner 的 system ID 若不是 255，用 `--mp-gcs` 指定 |
| 紅點和藍點都沒有 | 是否有 GPS 3D 定位；是否選對飛機；地圖是否移到飛行地點 |
| 仍看不到紅點 | 在 Mission Planner 的 MAVLink Inspector 看元件 191 有沒有 `V2_EXTENSION`。沒有：資料沒傳到電腦，檢查 Jetson 與 Pixhawk 的接線和數傳；有：檢查外掛 |
| 程式顯示 `Pixhawk not answering` | Jetson 與 Pixhawk 的接線、Pixhawk 電源、鮑率 57600 |

## 9. 測試狀況（2026-12-10）

- 已通過：模擬 Pixhawk 接收測試。用 12/9 B 趟照片重播，227 個 VO 位置全部正確收到，終點與 GPS 差 2.17 m；真相機拍 12 組也正常。
- **尚未測試**：真正的 Pixhawk 轉送、數傳和 Mission Planner 畫面。第一次飛行前請先做第 4 節的地面測試。
