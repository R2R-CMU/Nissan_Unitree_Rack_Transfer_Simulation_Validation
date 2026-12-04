import json,glob,sys,collections,numpy as np,mujoco
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
fs=sorted(glob.glob('/home/r2r/.claude/jobs/8bea872a/tmp/stall/stock-posture3-gh-[0-9]*.json'))[:2]+sorted(glob.glob('/home/r2r/.claude/jobs/8bea872a/tmp/lanes/stock-posture3-gh-bdpilot-s1-30[12]*.json'))
for f in fs:
    D=json.load(open(f)); L=D['log']; run=D['run']
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']
    print(run[-40:], 'dt traj', np.diff(tm[:5]), 'nlog',len(L), 't-simtime max', max(abs(e['t']-e['simtime']) for e in L))
    m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
    dif=[];dift=[];dtt=[]
    places=collections.defaultdict(set)
    for e in L[::7]:
        i=int(np.argmin(abs(tm-e['simtime']))); dtt.append(abs(tm[i]-e['simtime']))
        q=Q[i].copy(); q[:7]=e['base']; d.qpos[:]=q; mujoco.mj_kinematics(m,d); hs=C.local('target',d.site_xpos[sid])
        d.qpos[:]=Q[i]; mujoco.mj_kinematics(m,d); ht=C.local('target',d.site_xpos[sid])
        dif.append(np.array(e['hand'])-hs); dift.append(np.array(e['hand'])-ht)
    for e in L: places[(e['order'])].add(tuple(np.round(e['place'],4)))
    dif=np.abs(dif)*1000; dift=np.abs(dift)*1000
    print('  |logged hand - FK(est base, true joints)| mm max/med',dif.max(0).round(2),np.median(dif,0).round(2),' vs true hand med',np.median(dift,0).round(1),' max tick mismatch',max(dtt))
    print('  orders with >1 distinct place:',{k:len(v) for k,v in places.items() if len(v)>1})
