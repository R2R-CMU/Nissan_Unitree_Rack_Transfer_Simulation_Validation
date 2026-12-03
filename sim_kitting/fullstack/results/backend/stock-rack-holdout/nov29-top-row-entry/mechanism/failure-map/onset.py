"""Order of events: first saturated planar leg command (>=0.43) v first true speed >0.3 m/s, around each fast episode;
and saturation base rate in ordinary orders."""
import json,glob,numpy as np
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
for f in sorted(glob.glob('../wander/stock-*.json'))+sorted(glob.glob('stock-*.json')):
    run=f.split('/')[-1][:-5]; L=json.load(open(f))['log']; t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; q=t['qpos']
    T=np.array([e['t'] for e in L]); j=np.clip(np.searchsorted(tm,T),0,len(tm)-1)
    a=np.clip(j+25,0,len(q)-1); b=np.clip(j-25,0,len(q)-1); sp=np.linalg.norm((q[a,:2]-q[b,:2])/(tm[a]-tm[b])[:,None],axis=1)
    c=np.linalg.norm(np.array([e['cmd'][:2] for e in L]),axis=1); sat=c>=.43
    ph=np.array([e['phase'] for e in L])
    fast=np.where(sp>.3)[0]; out=[]
    i=0
    while i<len(fast):
        s=fast[i]; k=i
        while k+1<len(fast) and fast[k+1]-fast[k]<10: k+=1
        e=fast[k]; w=np.where((T>=T[s]-3)&(T<=T[s]))[0]
        satpre=np.where(sat[w])[0]
        out.append('%.0f(%s,%.1fs,sat %s)'%(T[s],ph[s],T[e]-T[s],'%.1fs before'%(T[s]-T[w[satpre[0]]]) if len(satpre) else 'no'))
        i=k+1
    walk=np.isin(ph,('walk_to_source','return_to_aisle','carry'))
    print(run.split('-')[1][:5]+'-'+run.split('-')[3],'saturated share of walking ticks %.0f%%'%(100*sat[walk].mean()),'| fast episodes:',' '.join(out[:6]))
