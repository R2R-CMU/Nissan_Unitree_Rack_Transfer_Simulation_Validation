import json,glob,collections,numpy as np,os
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
S='/home/r2r/.claude/jobs/8bea872a/tmp/'
G=collections.defaultdict(list); nz=[]
for f in sorted(glob.glob(S+'lowcmd/*.cmd.json')):
    D=json.load(open(f)); run=D['run']; L=D['log']
    kind='lane' if 'bdpilot' in run else 'order'
    sf=S+('lanes/' if kind=='lane' else 'stall/')+run+'.json'
    if not os.path.exists(sf): print('no stall',run); continue
    SL=json.load(open(sf))['log']; sc=json.load(open(R+run+'/onboard-score.json'))
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']
    ords=sorted({e['order'] for e in SL})
    for n in ords:
        o=sc['by_order'][n]
        if o['family']!='back_door_finisher' or o['destination']>5: continue
        E=[e for e in SL if e['order']==n]; lo=[e for e in E if e['phase']=='lower']; op=[e for e in E if e['phase']=='open']
        if not lo or not op: continue
        for win,(ta,tb) in (('lo+op',(lo[0]['t'],op[-1]['t'])),('lo->open0',(lo[0]['t'],op[0]['t']))):
            C_=[e for e in L if ta-1e-6<=e['t']<=tb+1e-6 and e['phase'] in ('lower','open')]
            if not C_: continue
            side=np.mean([abs(e['speed'][1]) for e in C_]); fwd=np.mean([abs(e['speed'][0]) for e in C_]); req=np.mean([abs(e['request'][1]) for e in C_])
            if win=='lo+op': nz.append(np.mean([any(e['speed']) for e in C_]))
            i0=int(np.argmin(abs(tm-ta))); i1=int(np.argmin(abs(tm-tb)))
            lat=C.local('target',Q[i0:i1+1,:3])[:,1]; path=np.abs(np.diff(lat)).sum()*1000
            d=o['destination']; grp='D1,3' if d in (1,3) else ('D5' if d==5 else 'D2,4')
            G[(win,kind,grp,bool(o['accepted']))].append((side,fwd,req,path,tb-ta))
for k in sorted(G):
    a=np.array(G[k]); print(k,'n=%2d side %.3f fwd %.3f req %.3f path %.0f dur %.2f'%(len(a),*np.median(a,0)))
print('nonzero share min',min(nz))
