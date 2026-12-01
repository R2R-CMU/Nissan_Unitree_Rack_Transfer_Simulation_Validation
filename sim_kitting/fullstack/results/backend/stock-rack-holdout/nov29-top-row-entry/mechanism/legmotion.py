"""Replay a run: per 0.2 s, the request given to the walker and the robot's true body-frame velocity, lean and pose."""
import sys
from pathlib import Path
import numpy as np
from sim_kitting.fullstack import onboard_replay as R, onboard_recovery
f=Path(sys.argv[1]); t0,t1=float(sys.argv[2]),float(sys.argv[3]); tr=np.load(f/'trajectory.npz',allow_pickle=True); T=tr['time']; q=tr['qpos']
w,x,y,z=q[:,3],q[:,4],q[:,5],q[:,6]; yaw=np.unwrap(np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))); v=np.gradient(q[:,:2],T,axis=0); c,s=np.cos(yaw),np.sin(yaw)
vf=v[:,0]*c+v[:,1]*s; vl=-v[:,0]*s+v[:,1]*c; wz=np.gradient(yaw,T); tilt=np.degrees(np.arccos(np.clip(1-2*(x*x+y*y),-1,1)))
rows=[]; upd=onboard_recovery.InspectionPolicy.update
def patched(self,sample,frames):
    out=upd(self,sample,frames)
    if t0<=sample.time<=t1 and int(round(sample.time*50))%10==0:
        i=min(int(np.searchsorted(T,sample.time)),len(T)-1); j=slice(max(0,i-5),i+5)
        rows.append('LM t %.1f %-15s request (%5.2f %5.2f %5.2f) true velocity (%5.2f %5.2f %5.2f) tilt %2.0f° pos (%5.2f %5.2f) yaw %4.0f° heading_err %s turning %s'%(sample.time,self.phase[:15],*self.cmd,vf[j].mean(),vl[j].mean(),wz[j].mean(),tilt[i],q[i,0],q[i,1],np.degrees(yaw[i]),None if getattr(self,'heading_error',None) is None else round(float(self.heading_error),2),getattr(self,'envelope_turning',None)))
    return out
onboard_recovery.InspectionPolicy.update=patched
R.dark_camera_check=lambda *a,**k:{}
try: R.replay(f)
except Exception as e: print('LM replay error',e)
print('\n'.join(rows))
