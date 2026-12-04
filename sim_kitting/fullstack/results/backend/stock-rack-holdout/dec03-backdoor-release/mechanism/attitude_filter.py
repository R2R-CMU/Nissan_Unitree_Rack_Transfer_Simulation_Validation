"""Offline attitude-filter variants on recorded pelvis IMU data (robot-bus.npz, 50 Hz), compared with the recorded
true pelvis attitude (scorer-side). Tilt error = angle between estimated and true world-up in the body frame, split
into roll/pitch components. Variants: as built; lever-arm compensated accelerometer; no magnitude gate + gain 0.1."""
import sys, glob, numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
r_imu=np.array([.04525,0.,-.08339])
def rot(q): m=np.empty(9); mujoco.mju_quat2Mat(m,q); return m.reshape(3,3)
def run(gyro,acc,t,q0,lever=False,gate=True,gain=.30):
    q=q0.copy(); out=np.empty((len(t),3)); prev=None
    for i in range(len(t)):
        dt=t[i]-t[i-1] if i else 0.
        g=gyro[i].copy(); a=acc[i].copy()
        if lever:
            al=(g-prev)/dt if (prev is not None and dt>0) else np.zeros(3)
            a=a-(np.cross(al,r_imu)+np.cross(g,np.cross(g,r_imu)))
        prev=gyro[i]
        Rm=rot(q); mag=np.linalg.norm(a)
        if (not gate) or 8.7<mag<10.9: g=g+gain*np.cross(a/mag,Rm[2])
        if dt>0: mujoco.mju_quatIntegrate(q,g,dt)
        out[i]=rot(q)[2]
    return out
def err(up_est,Q):
    E=[]
    for u,q in zip(up_est,Q):
        ut=rot(q)[2]; E.append(np.degrees([np.arcsin(np.clip(u[1]-ut[1],-1,1)),np.arcsin(np.clip(ut[0]-u[0],-1,1))]))
    return np.array(E)
runs=sorted(glob.glob(R+'stock-posture3-gh-*-head-wrist-rgbd-shipment'))[:int(sys.argv[1]) if len(sys.argv)>1 else 4]
for f in runs:
    b=np.load(f+'/robot-bus.npz',allow_pickle=True); tr=np.load(f+'/trajectory.npz',allow_pickle=True)
    t=b['time']; Q=tr['qpos'][:,3:7]; n=min(len(t),len(Q),15000)
    res=[]
    for name,kw in (('as built',{}),('lever arm',dict(lever=True)),('no gate g0.1',dict(gate=False,gain=.1)),('both',dict(lever=True,gate=False,gain=.1))):
        E=err(run(b['gyro'][:n],b['acceleration'][:n],t[:n],Q[0],**kw),Q[:n])[500:]
        res.append('%s: roll %+.2f/%.2f pitch %+.2f/%.2f'%(name,E[:,0].mean(),E[:,0].std(),E[:,1].mean(),E[:,1].std()))
    print(f.split('/')[-1][18:28],' | '.join(res))
