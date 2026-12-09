"""Score views/v_*.json (from view_log.py) per caller: calls, found rate, robot-relative error v recorded truth
(estimated part pose in the policy's pelvis frame v true part pose in the true pelvis frame), and which camera
gave the fix. Usage: score_views.py [runs_dir]"""
import sys, json, glob, collections, numpy as np, mujoco
R0=sys.argv[1] if len(sys.argv)>1 else '/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
def qmat(q): R=np.zeros(9); mujoco.mju_quat2Mat(R,np.asarray(q,float)); return R.reshape(3,3)
def ang(R): return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1))))
rows=[]; stops=collections.Counter()
for f in sorted(glob.glob('views/v_*.json')):
    J=json.load(open(f)); run=f'{R0}/{J["run"]}'; stops[J['replay']['terminal_phase']]+=1
    m=mujoco.MjModel.from_xml_path(run+'/scene.xml'); tr=np.load(run+'/trajectory.npz',allow_pickle=True); t=tr['time']; q=tr['qpos']
    for e in J['views']:
        r=dict(caller=e['caller'],phase=e['phase'],found=e['found'],fix=','.join(e['fix']) or '-',rack=e['rack_referenced'])
        if e['found']:
            i=int(np.argmin(np.abs(t-e['t']))); ap=tr['active_part'][i]; part=ap if str(ap).startswith('part_') else f'part_{int(ap)+1:02d}'
            a=m.joint(part+'_free').qposadr.item(); pt,Rt=q[i,a:a+3],qmat(q[i,a+3:a+7])
            Pt,RPt=q[i,:3],qmat(q[i,3:7]); Pe,RPe=np.array(e['pelvis_pos']),qmat(e['pelvis_quat'])
            pe,Re=np.array(e['pos']),np.array(e['R'])
            r.update(rel_mm=float(np.linalg.norm(RPe.T@(pe-Pe)-RPt.T@(pt-Pt))*1000),rel_deg=ang((RPe.T@Re).T@(RPt.T@Rt)),dt=float(t[i]-e['t']))
        rows.append(r)
def s(x): x=np.array(x); return '%5.1f /%5.1f /%6.1f'%(np.median(x),np.percentile(x,90),x.max()) if len(x) else '   -'
print('orders',sum(stops.values()),'terminal phases',dict(stops))
for c in sorted(set(r['caller'] for r in rows)):
    C=[r for r in rows if r['caller']==c]; F=[r for r in C if r['found']]
    print('%-22s calls %5d found %4d (%4.1f%%) | mm %s | deg %s | fixes %s'%(c,len(C),len(F),100*len(F)/len(C),s([r['rel_mm'] for r in F]),s([r['rel_deg'] for r in F]),
          dict(collections.Counter(r['fix'] for r in F).most_common(3))))
    for ph,n in collections.Counter(r['phase'] for r in C).most_common(4):
        P=[r for r in C if r['phase']==ph]; print('   phase %-26s calls %5d found %4.1f%%'%(ph,n,100*sum(r['found'] for r in P)/n))
json.dump(rows,open('views_scored.json','w'))
