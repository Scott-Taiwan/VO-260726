from pathlib import Path
import cv2 as cv
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import csv




root=Path(__file__).resolve().parent
cv.setNumThreads(3)
def metadata(p):
    _,ts,num,cam,lat,lon,h=p.stem.split('_')
    return int(num),ts,float(lat),float(lon),float(h[:-1])

def rays(p,c):
    q=(p-np.array([639.5,359.5]))
    radius=np.linalg.norm(q,axis=1)
    if c==0:
        theta=radius/(640/np.deg2rad(83))
        q=q*(np.tan(theta)/np.maximum(radius,1e-9))[:,None]
    else:
        q=q/(640/np.tan(np.deg2rad(38.5)))
    return np.column_stack((q,np.ones(len(q))))

def keyframe_track(paths,h,c=0):
    cv.setRNGSeed(0)
    # Use fixed reference images wherever their ground footprint still overlaps.
    anchor=int(np.flatnonzero(h>47)[0])
    pos=np.full((len(h),2),np.nan)
    pos[anchor]=0
    counts=np.zeros(len(h),int)
    sift=cv.SIFT_create(2500,contrastThreshold=.012)
    for direction in [1,-1]:
        refs=[]
        last=None
        for j in range(anchor,len(paths) if direction==1 else -1,direction):
            if h[j]<1:break
            im=cv.resize(cv.imread(str(paths[j]),0),(896,504),interpolation=cv.INTER_AREA)
            mask=np.zeros_like(im)
            mask[12:480,275:684]=255
            mask[8:95,68:830]=255
            if c==1:
                mask[4:480,32:845]=255
            kp,ds=sift.detectAndCompute(im,mask)
            points=np.float32([k.pt for k in kp])/0.7
            if j==anchor:
                R=np.eye(3)
            else:
                candidates=[]
                for ref in refs+([last] if last is not None and last[0]!=refs[-1][0] else []):
                    i,flt,old,ground=ref
                    matches=[a for a,b in flt.knnMatch(ds,k=2) if a.distance<.75*b.distance]
                    if len(matches)<12:continue
                    idx=[m.trainIdx for m in matches]
                    q=[m.queryIdx for m in matches]
                    u,v=rays(old[idx],c),rays(points[q],c)
                    H,m=cv.findHomography(u[:,:2],v[:,:2],cv.RANSAC,.006)
                    if H is None:continue
                    ok=m.ravel().astype(bool)
                    if sum(ok)<12:continue
                    hull=cv.contourArea(cv.convexHull(points[np.array(q)[ok]]))
                    if hull<10000:continue
                    candidates.append((ground[idx][ok],v[ok]))
                    if len(candidates)==3:break
                if not candidates:break
                g=np.concatenate([item[0] for item in candidates])
                v=np.concatenate([item[1] for item in candidates])
                def residual(x):
                    rot=Rotation.from_rotvec(x[:3]).as_matrix()@R
                    xyz=np.column_stack((g-x[3:],np.full(len(g),h[j])))@rot
                    return (xyz[:,:2]/xyz[:,2,None]-v[:,:2]).ravel()
                if c==0:
                    # Estimate the ground footprint, using a level-camera approximation.
                    def expand(z):return np.r_[0.,0.,z]
                    z=least_squares(lambda z:residual(expand(z)),np.r_[0.,pos[j-direction]],loss='soft_l1',f_scale=.003).x
                    x=expand(z)
                else:
                    x=least_squares(residual,np.r_[0.,0.,0.,pos[j-direction]],loss='soft_l1',f_scale=.003).x
                R=Rotation.from_rotvec(x[:3]).as_matrix()@R
                pos[j]=x[3:]
                counts[j]=len(g)
            world=rays(points,c)@R.T
            ground=world[:,:2]/world[:,2,None]*h[j]+pos[j]
            flt=cv.FlannBasedMatcher(dict(algorithm=1,trees=3),dict(checks=40))
            flt.add([ds])
            flt.train()
            last=(j,flt,points,ground)
            if (j-anchor)%10==0:refs.append(last)
    return pos[:,0]-1j*pos[:,1],counts

def main():
    paths=[sorted((root/f'cam{c}').glob('*.png')) for c in range(2)]
    data=[metadata(p) for p in paths[0]]
    assert data==[metadata(p) for p in paths[1]]
    nums=np.array([d[0] for d in data])
    h=np.array([d[4] for d in data])
    lat,lon=np.array([d[2:4] for d in data]).T
    phi=np.deg2rad(lat[0])
    den=1-.00669437999*np.sin(phi)**2
    gps=6378137*np.cos(phi)/np.sqrt(den)*np.deg2rad(lon-lon[0])+1j*6378137*(1-.00669437999)/den**1.5*np.deg2rad(lat-lat[0])
    fig,axes=plt.subplots(1,2,figsize=(12,5.8),sharex=True,sharey=True)
    ferr,axerr=plt.subplots(figsize=(10,3.8))
    rows=[list(d)+[z.real,z.imag] for d,z in zip(data,gps)]
    for c,ax in enumerate(axes):
        vo,n=keyframe_track(paths[c],h,c)
        cal=(nums>=65)&(nums<=95)&np.isfinite(vo)
        mean=lambda x:x[cal].mean()
        v=vo-mean(vo)
        k=np.vdot(v[cal],(gps-mean(gps))[cal])/np.vdot(v[cal],v[cal])
        aligned=mean(gps)+k*v
        err=abs(aligned-gps)
        print(c,'coverage',nums[np.isfinite(vo)][[0,-1]],'inliers',np.percentile(n[n>0],[0,50,100]),'scale',abs(k),flush=True)
        for mask in [cal,nums>95,nums>=0]:
            idx=mask&np.isfinite(vo)
            e=err[idx]
            print('subset',sum(idx),'rmse med p95 max last',np.sqrt(np.mean(e**2)),np.median(e),np.percentile(e,95),max(e),e[-1],flush=True)
        for i,row in enumerate(rows):
            row.extend([vo[i].real,vo[i].imag,aligned[i].real,aligned[i].imag,err[i],n[i]])
        color=['#bd522e','#187b78'][c]
        ax.plot(gps.real,gps.imag,color='#263746',lw=2.6,label='Pixhawk GPS')
        ax.plot(aligned.real,aligned.imag,color=color,lw=1.8,label='Aligned visual odometry')
        for num in [95,140,170,202]:
            i=np.where(nums==num)[0][0]
            ax.plot([gps[i].real,aligned[i].real],[gps[i].imag,aligned[i].imag],':',color='0.45')
            ax.scatter(gps[i].real,gps[i].imag,s=14,color='#263746')
            ax.annotate(str(num),(gps[i].real,gps[i].imag),xytext=(2,5),textcoords='offset points',fontsize=8)
        ax.set(title=f'cam{c}  |  '+['166° fixed','77° gimbal'][c],xlabel='East from first GPS fix (m)',aspect='equal')
        ax.grid(alpha=.22)
        ax.legend(fontsize=8,loc='lower left')
        axerr.plot(nums,err,label=f'cam{c}',color=color)
    axes[0].set_ylabel('North from first GPS fix (m)')
    fig.suptitle('Horizontal flight path  |  Dotted lines join simultaneous positions')
    fig.tight_layout(rect=(0,0,1,.95))
    fig.savefig(root/'flight_paths.png',dpi=165)
    axerr.axvspan(65,95,color='0.85',label='GPS alignment interval')
    axerr.set(xlabel='Photo sequence number',ylabel='Horizontal difference (m)')
    axerr.grid(alpha=.25)
    axerr.legend()
    ferr.tight_layout()
    ferr.savefig(root/'horizontal_difference.png',dpi=160)
    with (root/'trajectory.csv').open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.writer(f)
        writer.writerow(['frame','timestamp','latitude','longitude','relative_height_m','gps_e_m','gps_n_m']+[f'cam{c}_{v}' for c in range(2) for v in ['local_x_m','local_y_m','aligned_e_m','aligned_n_m','difference_m','matched_inliers']])
        writer.writerows(rows)
if __name__=='__main__':main()







