"""How often does the walking policy move against its own command? Episodes: actual ground speed >0.15 m/s pointing
more than 90 degrees from the commanded direction, lasting >=1 s. Scorer-side (truth from trajectory.npz)."""
import json,glob,sys,collections,numpy as np
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
eps=collections.Counter(); secs=collections.Counter(); tot=collections.Counter(); out=[]
for f in sorted(glob.glob(sys.argv[1] if len(sys.argv)>1 else '*.json')):
    run=f.split('/')[-1][:-5]; L=json.load(open(f))['log']; t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; q=t['qpos']
    T=np.array([e['t'] for e in L]); j=np.clip(np.searchsorted(tm,T),0,len(tm)-1)
    a=np.clip(j+25,0,len(q)-1); b=np.clip(j-25,0,len(q)-1); v=(q[a,:2]-q[b,:2])/(tm[a]-tm[b])[:,None]
    yaw=np.array([e['est'][2] for e in L]); c=np.array([e['cmd'][:2] for e in L])
    cw=np.stack([np.cos(yaw)*c[:,0]-np.sin(yaw)*c[:,1],np.sin(yaw)*c[:,0]+np.cos(yaw)*c[:,1]],1)
    sp=np.linalg.norm(v,axis=1); cn=np.linalg.norm(cw,axis=1)
    against=(sp>.15)&(((cw*v).sum(1))<0)
    ph=np.array([e['phase'] for e in L]); dt=np.r_[np.diff(T),0.02]
    for p in set(ph): tot[p]+=dt[ph==p].sum()
    i=0
    while i<len(L):
        if against[i]:
            k=i
            while k<len(L) and against[k]: k+=1
            if T[k-1]-T[i]>=1.0:
                p=collections.Counter(ph[i:k]).most_common(1)[0][0]; eps[p]+=1; secs[p]+=T[k-1]-T[i]
                out.append((run.split('-')[3],round(T[i],1),round(T[k-1]-T[i],1),p,round(float(sp[i:k].max()),2)))
            i=k
        else: i+=1
print('episodes (>=1 s moving >0.15 m/s against the command) by phase: count, seconds, share of time in that phase')
for p,n in eps.most_common(): print('  %-16s %3d  %5.1f s  %.1f%%'%(p,n,secs[p],100*secs[p]/tot[p]))
print('orders',len(glob.glob(sys.argv[1] if len(sys.argv)>1 else '*.json')),'longest episodes:',sorted(out,key=lambda x:-x[2])[:8])
