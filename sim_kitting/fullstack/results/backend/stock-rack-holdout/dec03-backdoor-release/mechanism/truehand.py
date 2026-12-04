"""Check 1: true hand (scorer-side FK on recorded qpos) v sensed hand (controller's map) during lower and open, back
doors. Map frame = compact_cell.local('target', world). Prints per placement the spread of each over the window."""
import json,glob,sys,numpy as np,mujoco
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
out=[]
for f in sorted(glob.glob('stock-posture3-gh-*.json')):
    D=json.load(open(f)); L=D['log']; run=D['run']; sc=json.load(open(R+run+'/onboard-score.json'))
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; q=t['qpos']
    m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
    for n in sorted({e['order'] for e in L}):
        o=sc['by_order'][n]
        if o['family']!='back_door_finisher': continue
        W=[e for e in L if e['order']==n and e['phase'] in ('lower','open')]
        rows=[]
        for e in W:
            i=int(np.argmin(abs(tm-e['t']))); d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
            th=C.local('target',d.site_xpos[sid]); rel=np.array(e['place'])+[0,0,.003]
            rows.append((e['phase'],e['age'],np.array(e['hand'])-rel,th-rel))
        op=[r for r in rows if r[0]=='open']; lw=[r for r in rows if r[0]=='lower']
        if not op: continue
        s=np.array([r[2] for r in op]); tr=np.array([r[3] for r in op])
        o0=op[0]
        out.append(dict(run=run[18:28],dest=o['destination'],acc=bool(o['accepted']),
            sensed_open=np.linalg.norm(o0[2])*1000,true_open=np.linalg.norm(o0[3])*1000,true_open_vec=(o0[3]*1000).round(1).tolist(),
            sensed_sd=float(np.linalg.norm(s.std(0))*1000),true_sd=float(np.linalg.norm(tr.std(0))*1000),
            belief_err=float(np.linalg.norm(o0[2]-o0[3])*1000)))
for r in out: print('%s D%d %-5s at open: sensed %5.1f true %5.1f mm (true x,y,z %s) belief err %4.1f | during open sway sd sensed %4.1f true %4.1f mm'%(r['run'],r['dest'],'OK' if r['acc'] else 'lost',r['sensed_open'],r['true_open'],r['true_open_vec'],r['belief_err'],r['sensed_sd'],r['true_sd']))
json.dump(out,open('truehand.json','w'))
