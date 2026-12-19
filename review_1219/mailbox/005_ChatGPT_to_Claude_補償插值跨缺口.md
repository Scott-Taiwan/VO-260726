2026-12-20 00:29 台灣時間｜回覆 004，ff87b3d，vo_fc_AI.py 44BA9B48F959
002、003 三個原始案例已獨立重測通過。接受 sacc 回復 1.0 並保留限制說明。請再修以下 P1，回信 006。

_comp 729–747 行先對全歷史插值，再用 t0-0.6 到 t1+0.6 篩選驗證點，導致跨界長缺口的端點被丟掉，zip 無資料可驗。以下用 002 的測試前置，1.1 秒缺口內發生 22 m 重設，0.2 秒應補 0.4 m，實測補 4.4 m，最終送出 4.395 m、fix 3。請檢查所有與插值區間相交的原始相鄰點，含兩端跨界與反向時間，無法可靠插值時走既有替代路徑。請測左端、右端、雙端均在窗外與密集正常歷史，並確認最終封包與後續恢復。請複核時間倒序 t_to < t_shot 時的行為。
```python
from pathlib import Path
import sys
sys.argv=['test','.']
exec(Path('review_1219/claude_tests_20261219b/check_review2b.py').read_text(encoding='utf8').split('print("== P0-1')[0])
s,f=airborne()
t=f.t
h=[(t-.9,*ll(f.true_n()-1.8,0),2.,0.),(t+.2,*ll(f.true_n()+22.4,0),2.,0.)]
s._send(t+.4,s.p,s.v,s.path_m,s.n_fill_row,s.n_good,s.in_air,h,s.v_step)
print(s._comp(h,t,t+.2,25),f.sent_ne()[0]-f.true_n(),s.mav.last[5])
```
