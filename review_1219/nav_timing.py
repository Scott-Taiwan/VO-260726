import replay, csv, contextlib, io
from types import SimpleNamespace
from vo_fc import FcGpsSender
root=replay.root
def read(path):
    with next(root.glob(path)).open(encoding='utf-8-sig') as f: return list(csv.DictReader(f))
photos=[r for r in read('2026*/photo_log.csv') if r['cam']=='1']
rows=read('review_1219/vo_log.csv')
ref=read('flight*/replay*.csv')
assert len(rows)==len(ref)==len(photos)==300
for key in ('vo_ok','anchor_locked','yaw_bridge_deg','cum_err_m','vo_lat','vo_lon'):
    print(key,sum(x[key]!=y[key] for x,y in zip(rows,ref)),'differences')
epoch=1797643412.67
times=[epoch+int(r['shot_time_boot_ms'])/1000 for r in photos]
for lag in (.3,.6,.9):
    conn=SimpleNamespace(mav=SimpleNamespace(srcSystem=1),write=lambda b:None,message_hooks=[])
    s=FcGpsSender(conn,'nav')
    i=0
    events=[]
    with contextlib.redirect_stdout(io.StringIO()):
        for tick in range(int((times[-1]-times[0]+1)*5)):
            t=times[0]+tick/5
            while i<len(rows) and times[i]+lag<=t:
                r=rows[i]
                ok=r['vo_ok']=='1'
                reset=r['origin_reset']=='1'
                fill=bool(r['fill_north_m'])
                if ok or reset or fill or not i:
                    s.update(float(r['vo_lat']),float(r['vo_lon']),float(photos[i]['alt_msl_m']),times[i],float(r['h_m']),ok and not reset,fill,reset or not i,reset,int(r['anchor_locked']))
                i+=1
            if not s.p:continue
            prev=s.nav_on
            s._send(t,s.p,s.v,s.path_m,s.n_fill_row,s.n_good,s.in_air,[],s.v_step)
            if prev!=s.nav_on:events.append((round(t-epoch,2),i,s.nav_on))
    print('lag',lag,'(boot seconds, latest processed shot, nav request)',events)

