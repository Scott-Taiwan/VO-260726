import csv,glob
from pymavlink import mavutil
m=mavutil.mavlink_connection(glob.glob('flight*/*.bin')[0])
while True:
    x=m.recv_match(type=['PARM','MSG'],blocking=False)
    if x is None: break
    if x.get_type()=='PARM' and x.Name in ('GPS_PRIMARY','GPS_AUTO_SWITCH','GPS2_TYPE','EK3_SRC1_POSXY','EK3_SRC1_VELXY'):print(x)
    if x.get_type()=='MSG' and ('yaw reset' in x.Message or 'Failsafe' in x.Message):print(x)
def rows(path):
    with open(glob.glob(path)[0],encoding='utf-8-sig') as f:return list(csv.DictReader(f))
p=rows('2026*/photo_log.csv')
print('cam0/1 photos in log',sum(r['cam']=='0' for r in p),sum(r['cam']=='1' for r in p))
f=rows('2026*/vo_fc_log.csv')
print('nav toggles',[(round(float(r['t'])-1797643412.67,1),r['nav_on']) for a,r in zip(f,f[1:]) if a['nav_on']!=r['nav_on']])
a=rows('flight*/VO_vs*.csv')
for path in ['flight*/replay*.csv','review_1219/vo_log.csv']:
    b=rows(path)
    print(path,len(b))
    print('anchor',next((r['shot'] for r in b if r['anchor_locked']=='1'),None))
    for i in [105,130,147,159,230,252,253,254,255,256,257,258,268,300]:
        if i<=len(b):
            r=b[i-1];print(i,r['cum_err_m'],r['yaw_bridge_deg'],r['vo_ok'],r['fill_north_m'])
    for l,h in [(105,252),(130,252),(253,300)]:
        if len(b)<h:continue
        print(l,h,'max old',max((float(r['err_vo_g0']),r['shot']) for r in a if l<=int(r['shot'])<=h),'new',max((float(r['cum_err_m']),r['shot']) for r in b[l-1:h] if r['cum_err_m']))
