"""True v sensed hand lateral (rack frame) minus the goal during insertion end, lowering and hand-open, D1/D3/D5,
seated v lost. Scorer-side. 'place' and the logged sensed hand are rack-local (compact_cell.local('target'))."""
import json,glob,sys,collections,numpy as np,mujoco
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
for pat,lab in (('stock-posture3-gh-[0-9]*.json','orders'),('../lanes/stock-posture3-gh-bdpilot-*.json','lanes')):
    G=collections.defaultdict(list)
    for f in sorted(glob.glob(pat)):
        D=json.load(open(f)); L=D['log']; run=D['run']; sc=json.load(open(R+run+'/onboard-score.json'))
        t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']
        m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
        for n in sorted({e['order'] for e in L}):
            o=sc['by_order'][n]
            if o['family']!='back_door_finisher' or o['destination'] not in (1,3,5): continue
            E=[e for e in L if e['order']==n]; ins=[e for e in E if e['phase']=='insert']; lo=[e for e in E if e['phase']=='lower']; op=[e for e in E if e['phase']=='open']
            if not (ins and lo and op): continue
            row=[]
            for e in (ins[-1],lo[0],lo[len(lo)//2],op[0]):
                i=int(np.argmin(abs(tm-e['simtime']))); d.qpos[:]=Q[i]; mujoco.mj_kinematics(m,d)
                row+= [(C.local('target',d.site_xpos[sid])[1]-e['place'][1])*1000,C.local('target',Q[i,:3])[1]*1000]
            G[('D%d'%o['destination'],'seated' if o['accepted'] else 'lost')].append(row)
    for k in sorted(G):
        a=np.array(G[k]); dh=a[:,6]-a[:,2]; dp=a[:,7]-a[:,3]
        print(lab,k,'n=%2d per placement, lowering start -> hand-open: hand lateral change median %+.1f (|.| p75 %.1f), pelvis lateral change median %+.1f (|.| p75 %.1f) mm'%(len(a),np.median(dh),np.percentile(abs(dh),75),np.median(dp),np.percentile(abs(dp),75)))
        continue
        print(lab,k,'n=%2d lateral hand-goal TRUE hand-goal / pelvis lateral (abs): end insert %+.1f/%+.1f, start lower %+.1f/%+.1f, mid lower %+.1f/%+.1f, open %+.1f/%+.1f'%(len(G[k]),*a))
