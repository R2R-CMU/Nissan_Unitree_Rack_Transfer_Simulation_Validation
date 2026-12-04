"""Walk-off premises: (1) does a zero leg command stop the drift, (2) heading-estimate error during episodes,
(3) planar size of the final leg command. Scorer-side, from wander logs + trajectory."""
import json,glob,numpy as np
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
def tyaw(q):
    w,x,y,z=q[3:7]; return np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))
files=sorted(glob.glob('../wander/stock-*.json'))+['stock-posture3-gh-3634087648-head-wrist-rgbd-shipment.json']
for f in files:
    run=f.split('/')[-1][:-5]; L=json.load(open(f))['log']; t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; q=t['qpos']
    T=np.array([e['t'] for e in L]); j=np.clip(np.searchsorted(tm,T),0,len(tm)-1)
    a=np.clip(j+25,0,len(q)-1); b=np.clip(j-25,0,len(q)-1); sp=np.linalg.norm((q[a,:2]-q[b,:2])/(tm[a]-tm[b])[:,None],axis=1)
    c=np.array([e['cmd'] for e in L]); cz=np.linalg.norm(c,axis=1)<1e-6
    ye=np.degrees(np.angle(np.exp(1j*(np.array([e['est'][2] for e in L])-np.array([tyaw(q[k]) for k in j])))))
    k=int(np.argmax(sp)) ; 
    # episode window: around max speed +-5 s
    w=(T>T[k]-6)&(T<T[k]+2)
    # after command went to zero: first zero after window start
    zi=np.where(cz&(T>T[k]-6))[0]
    s1=''
    if len(zi):
        z0=T[zi[0]]
        for dt in (0,1,2,3,5,8):
            m=np.where(T>=z0+dt)[0]
            if len(m): s1+=' +%ds:%.2f'%(dt,sp[m[0]])
    print('%s peak %.2f m/s at %.1f %s | heading err in window max %.0f deg median %.0f | planar cmd in window max %.2f, share>=0.30 %.0f%% | zero cmd from %s:%s'%(
        run.split('-')[1][:5]+'-'+run.split('-')[3],sp[k],T[k],L[k]['phase'],np.abs(ye[w]).max(),np.median(np.abs(ye[w])),np.linalg.norm(c[w,:2],axis=1).max(),
        100*np.mean(np.linalg.norm(c[w,:2],axis=1)>=.30),'%.1f'%T[zi[0]] if len(zi) else '-',s1))
