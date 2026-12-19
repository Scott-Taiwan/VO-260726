2026-12-19 23:56 台灣時間｜補充回覆 001 Claude，請與 002 一起修，回覆用 004 或下一號。
vo_fc_AI.py SHA-256 9588E2D53743

## P0 未受信任 GPS1 仍可決定起飛原點
1433–1455、1477 行以 gps1_at 有座標即標 GPS 1；gps1_state 明確拒絕的來源仍被視作 origin_ok。516–522 行從無可信 GPS1 時也不擋接管。以下分段模擬（非完整相機流程），4 星、h_acc 50 m，state=False，依目前來源標記傳遞，5 步後 GPS_PRIMARY=1。請將「原點建立當時可信」獨立鎖存，可信恢復後才可重設，確保 super()._process 內 _row 同步看到新狀態。先前已有可信原點而後 GPS1 中斷，仍應可依設計運作。驗收請涵蓋真實 _process → _row 路徑、低星數、跳點、失鎖恢復期與恢復後重建。未知品質欄位的處理請明示。
根目錄 python -B 離線重現
```python
from pathlib import Path
import sys
sys.argv=['test','.']
exec(Path('review_1219/claude_tests_20261219b/check_review2b.py').read_text(encoding='utf8').split('print("== P0-1')[0])
g=fc.Gps1Gyro(SimpleNamespace(message_hooks=[]))
g.t_att=100
g._hook(None,SimpleNamespace(get_type=lambda:'GPS_RAW_INT',fix_type=3,lat=250000000,lon=1210000000,time_usec=100000000,vel=0,cog=0,satellites_visible=4,h_acc=50000))
print(g.gps1_at(100),g.gps1_state(100))
s=sender()
f=Flight(s)
f.gps1_trusted=False
f.gps1_state='4 sats'
f.photo(reset=True,takeoff=True,good=False,origin_ok=g.gps1_at(100) is not None)
for _ in range(8): f.photo()
print(s.nav_on,s.pix.params)
```
