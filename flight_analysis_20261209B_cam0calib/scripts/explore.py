import sys; from common import *
fl=lens.FLIGHT
def run(pairs,frames,tag,cam=0):
    f=Flight(frames,cam); M=f.M; R={}
    xy,dh,fail=V.chain_A(pairs,f.h,cam); R['A']=f.score(tag+'A',xy,fail)
    mB,xy,fail=f.cal_mount(pairs,M,0.,np.zeros(2),cam); f.score(tag+'B',xy,fail)
    def b2(mt,t0=None):
        m,t=mB,np.zeros(2)
        for _ in range(2): t=f.cal_tilt(pairs,mt,m,t,cam); m,xy,fail=f.cal_mount(pairs,mt,m,t,cam)
        return m,t,xy,fail
    m,t,xy,fail=b2(M); f.score(tag+'B2',xy,fail,tilt=t)
    mt=[dict(x,yaw=M[0]['yaw']+dh[k]) for k,x in enumerate(M)]; mh,th,xy,fail=b2(mt); f.score(tag+'H',xy,fail,tilt=th)
    hd=image_heading(pairs,M,f.h,th,mh,cam); mt=[dict(x,yaw=M[0]['yaw']+hd[k]) for k,x in enumerate(M)]
    mh,th,xy,fail=b2(mt); f.score(tag+'H2',xy,fail,tilt=th)
    m0,xy,fail=f.cal_mount(pairs,mt,mB,np.zeros(2),cam); f.score(tag+'H2notilt',xy,fail)
    y=np.array([x['yaw'] for x in M]);print('head dh-H, H2 vs compass',np.round([(dh+y[0]-y)[[f.k0,f.ka,-1]],(hd+y[0]-y)[[f.k0,f.ka,-1]]],1))
    return f
O=old_pairs(fl); lens.MODE='old'; run(O['cam0']['pairs'],O['cam0']['frames'],'old0-')
lens.MODE='new'; N=pickle.load(open(f'{HERE}/pairs_{fl}.pkl','rb'))
run(O['cam0']['pairs'],O['cam0']['frames'],'oldpairs-new0-')
f=run(N['cam0']['pairs'],N['cam0']['frames'],'new0-'); print(f.k0,f.ka,f.legs)
if 'cam1' in N: run(N['cam1']['pairs'],N['cam1']['frames'],'cam1-',1)
