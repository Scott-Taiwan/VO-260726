# SITL 閉迴路測試：vo_fc_AI（審查 20261219b）

結果與說明見 `review_1219/Claude_修改及驗證結果_20261219b.md` §6。

每組資料夾裡有：`sitl_log.csv`（5 Hz）、`vo_fc_log.csv`、`events.csv`、`statustext.txt`、`sitl_vo_fc.png`。
同名的 `.console.txt` 是完整的 console 輸出，含 CHECK 和 EVENT 行。飛控的 DataFlash BIN（`sitl_run/`）太大，沒有 commit。

## 重跑

在 repo 根目錄執行。N 是 SITL instance，使用 TCP port 5760+10N 和 +2，同時跑的每一組都要用不同的 N。
同時跑很多組時，SITL 會因為 CPU 負載而變慢，EKF 誤差也會變大（v3 批次，見報告 §6b）。

```bash
T=sitl_vo_fc_20261213/track_20261213A_cam1.csv
python -u sitl_vo_fc_AI.py --track $T --out sitl_vo_fc_review1219b/<資料夾> --instance N <參數>
```

| 資料夾 | 參數 |
|---|---|
| ai_default、v3_default | （無） |
| v4_gps1ref、v5_gps1ref | `--gps1-ref` |
| ai_gps1off | `--gps1-off-ground-s 30` |
| ai_drop_leftover | `--drop-param-s 8 --param GPS_PRIMARY 1 --param GPS_AUTO_SWITCH 0` |
| ai_spikes、v3_spikes | `--spike-steps 30,31,33 --spike-m 6` |
| ai_spikes_sacc09 | `--spike-steps 30,31,33 --spike-m 6 --fc-sacc 0.9` |
| ai_default_sacc09 | `--fc-sacc 0.9`（當時 0.9 是預設，所以沒有加參數；現在預設是 1.0） |
| ai_keep_drift、v3_keep_drift、v4_keep_drift | `--keep-gps1 --gps1-ref --drift-mps 0.5 --drift-start 10` |
| ai_kill_lua | `--keep-gps1 --gps1-ref --fc-lua vo_failsafe.lua --kill-companion-at 15` |
| ai_kill_nolua | `--keep-gps1 --gps1-ref --kill-companion-at 15` |
| ai_jump_pre | `--gps1-ref --jump-pre 8 --jump-m 111` |
| ai_jump_post、v3_jump_post、v5_jump_post | `--keep-gps1 --gps1-ref --jump-at 12 --jump-m 111` |
| ai_fill | `--keep-gps1 --gps1-ref --fill-steps 12,13,14,15,16,17,18` |
| ai_gpsinput_fail | `--keep-gps1 --gps1-ref --gpsinput-fail-at 12 --gpsinput-fail-s 6` |
| ai_origin_ekf | `--origin-ekf` |
| v3_fb_dropwrite_nolua | `--drop-param-fallback-s 12` |
| v3_fb_dropwrite_lua | `--drop-param-fallback-s 12 --fc-lua vo_failsafe.lua` |
| v3_fb_dropreply | `--drop-reply-fallback-s 12` |
| sortie1_gps2 | `--mode gps2 --keep-gps1 --gps1-ref --param GPS_AUTO_SWITCH 0 --param GPS_PRIMARY 0`（飛行測試程序的架次 1：飛控全程用 GPS1，EKF 與 GPS1 平均差 0.24 m、與 VO 1.20 m；harness 的檢查名稱是照 nav 取的） |
| sortie2_nav | `--mode nav --keep-gps1 --gps1-ref --fc-lua vo_failsafe.lua --param GPS_AUTO_SWITCH 1 --param GPS_PRIMARY 0`（飛行測試程序的架次 2：104.6 s 接管，920 包 fix 3，漂移最多 1.7 m，VO 中斷 2.6 s 後切回 GPS1，Lua 回報一致，結束還原 1 / 0；最後的 lost 階段是 harness 額外的雙重失效測試） |

`old_runs/`：先前的 3 組 fallback-drop 執行。當時有時序競爭，一筆也沒有丟到，所以不算數。

## 批次與程式版本
- `ai_*`：第二輪修正（mailbox 001 時的版本）
- `v3_*`：mailbox 002 修正後
- `v4_*`：mailbox 003 修正後
- `v5_*`：mailbox 005 修正後
