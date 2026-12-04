"""Post hoc, S01 guard lanes gh v gq (sensor replays with cmdlog). At the y 1.10 crossing in carry, at carry end and at
the start of insert: robot's own estimate v truth (target-rack local, mm), integral trim (x,y)."""
import json,glob,numpy as np
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
for f in sorted(glob.glob('*.cmd.json')):
    D=json.load(open(f)); L=D['log']; t=np.load(R+D['run']+'/trajectory.npz',allow_pickle=True); q=t['qpos']; tm=t['time']
    lt=np.array([e['t'] for e in L]); ph=[e['phase'] for e in L]
    def at(k,lab):
        e=L[k]; i=min(np.searchsorted(tm,e['t']),len(tm)-1)
        tr=C.local('target',q[i,:3]); es=C.local('target',[*e['est'][:2],0.])
        return '%s est-true x%+4.0f y%+4.0f trim %+.3f %+.3f'%(lab,1000*(es-tr)[0],1000*(es-tr)[1],*e['trim'][:2])
    ca=[k for k,p in enumerate(ph) if p=='carry']; ins=[k for k,p in enumerate(ph) if p=='insert']
    cross=[k for k in ca if L[k]['est'][1]>=1.10]
    sc=json.load(open(R+D['run']+'/onboard-score.json'))['by_order'][0]
    print(D['run'][6:30],'ok ' if sc['accepted'] else 'LOST','|',at(cross[0],'y1.10') if cross else '-','|',at(ca[-1],'carry-end'),'|',at(ins[0],'insert') if ins else '-')
