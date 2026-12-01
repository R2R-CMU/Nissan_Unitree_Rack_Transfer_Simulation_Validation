"""Analyse walker identification runs: achieved body-frame velocity and pelvis lean for each scripted request."""
import sys,glob,os,math
import numpy as np
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
steps=[(.2,.15,-.31),(.2,.15,.31),(.2,-.15,-.31),(.2,-.15,.31),(-.2,.15,-.31),(-.2,-.15,.31),(.3,.25,-.1),(.3,-.25,.1),(.1,.1,-.31),(0,-.2,-.31),(0,.2,.31)]
for co in sys.argv[1:]:
    runs=[f for f in sorted(glob.glob(R+f'stock-{co}-walkid-*')) if os.path.exists(f+'/trajectory.npz')]
    print('==',co,'runs',len(runs))
    acc={k:[] for k in range(len(steps))}
    for f in runs:
        tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; t=tr['time']
        w,x,y,z=q[:,3],q[:,4],q[:,5],q[:,6]; yaw=np.unwrap(np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z)))
        bx=np.stack([1-2*(y*y+z*z),2*(x*y+w*z)],1); bx/=np.linalg.norm(bx,axis=1)[:,None]; by=np.stack([-bx[:,1],bx[:,0]],1)
        bz=np.stack([2*(x*z+w*y),2*(y*z-w*x)],1); lean=np.degrees(np.arcsin(np.clip(-(bz*bx).sum(1),-1,1)))
        for k,s in enumerate(steps):
            a,b=3+9*k+2.5,3+9*k+6.   # last 2.5 s of each 4 s step
            i=np.flatnonzero((t>=a)&(t<b))
            if len(i)<20: continue
            dp=q[i[-1],:2]-q[i[0],:2]; dt=t[i[-1]]-t[i[0]]; mid=i[len(i)//2]
            acc[k].append((dp@bx[mid]/dt,dp@by[mid]/dt,(yaw[i[-1]]-yaw[i[0]])/dt,lean[i].mean(),q[i,2].min()))
    print('   request (fwd, left, yaw)      achieved fwd   left    yaw   | pelvis back-lean | min height | n')
    for k,s in enumerate(steps):
        if not acc[k]: continue
        a=np.array(acc[k]); m=a.mean(0); sd=a.std(0)
        print('   (%5.2f %5.2f %5.2f)          %5.2f±%.2f %5.2f±%.2f %5.2f±%.2f | %5.1f° | %.2f | %d'%(*s,m[0],sd[0],m[1],sd[1],m[2],sd[2],m[3],a[:,4].min(),len(a)))
