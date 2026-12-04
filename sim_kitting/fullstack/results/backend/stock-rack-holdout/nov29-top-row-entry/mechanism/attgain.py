"""Offline: run the attitude filter of onboard_state.Odometry on recorded gyro and accelerometer samples with
different accelerometer gains, and compare with the true pelvis attitude from the trajectory (scorer-side)."""
import sys,json,glob
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
runs=sorted(glob.glob(R+'stock-opentop-fi-[0-9]*-shipment'))[:4]
def rot(qt):
    M=np.empty(9); mujoco.mju_quat2Mat(M,qt); return M.reshape(3,3)
res={}
for f in runs:
    bus=np.load(f+'/robot-bus.npz',allow_pickle=True); tr=np.load(f+'/trajectory.npz',allow_pickle=True)
    t=bus['time']; gy=bus['gyro']; ac=bus['acceleration']; tt=tr['time']; q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']])
    for gain in (.30,.15,.08,.04,.02,0.):
        qt=np.array([1.,0,0,0]); last=None; errs=[]; dock=[]
        for i in range(len(t)):
            dt=0 if last is None else t[i]-last; last=t[i]; g=gy[i].copy(); Rm=rot(qt); mag=np.linalg.norm(ac[i])
            if gain and 8.7<mag<10.9: g=g+gain*np.cross(ac[i]/mag,Rm[2])
            if dt>0: mujoco.mju_quatIntegrate(qt,g,dt)
            if i%10==0:
                j=min(len(tt)-1,int(np.searchsorted(tt,t[i]))); Rt=rot(q[j,3:7].copy()); ze=Rt.T@rot(qt)[:,2]
                e=np.degrees(np.hypot(np.arctan2(-ze[1],ze[2]),np.arctan2(ze[0],ze[2]))); errs.append(e)
                if ph[j] in ('insert','lower','open'): dock.append(e)
        res.setdefault(gain,[[],[]]); res[gain][0]+=errs; res[gain][1]+=dock
for gain,(a,b) in res.items():
    a=np.array(a); b=np.array(b); print('accelerometer gain %.2f | tilt error over whole orders: median %.2f deg, 90th %.2f, max %.2f | during insert/lower/open: median %.2f, 90th %.2f, max %.2f'%(gain,np.median(a),np.percentile(a,90),a.max(),np.median(b),np.percentile(b,90),b.max()))
