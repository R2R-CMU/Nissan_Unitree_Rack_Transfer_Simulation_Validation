"""Where do placements go wrong? For each order of the gh cohort stopped placement_unverified_by_camera (and, for
comparison, each accepted one), the part's position / angle error to its goal (onboard_score.target_point) at the
end of every phase from carry on, plus the finger/hand contact state. Usage (PYTHONPATH=gh tree): phases.py"""
import json, glob, math, collections, numpy as np, mujoco
from sim_kitting.fullstack.onboard_score import target_point
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
PH=('carry','preinsert','insert','lower','open','withdraw','verify_placement')
out=[]
for f in sorted(glob.glob(R+'/stock-posture3-gh-*-head-wrist-rgbd-shipment*/onboard-score.json')):
    run=f.rsplit('/',1)[0]; S=json.load(open(f)); m=mujoco.MjModel.from_xml_path(run+'/scene.xml')
    tr=np.load(run+'/trajectory.npz',allow_pickle=True); ph,oi,q=tr['phase'],tr['order_index'],tr['qpos']
    for k,o in enumerate(S['by_order']):
        if not o.get('attempted'): continue
        cls='accepted' if o['accepted'] else o.get('stop')
        if cls not in ('accepted','placement_unverified_by_camera'): continue
        w=np.where(oi==k)[0]
        if not len(w): continue
        ap=tr['active_part'][w[0]]; part=ap if str(ap).startswith('part_') else f'part_{int(ap)+1:02d}'
        body=m.body(part).id; goal,desired=target_point(m,body,o['destination'],o['family'])
        a=m.joint(part+'_free').qposadr.item(); row=dict(run=run.rsplit('/',1)[1],k=k,family=o['family'],cls=cls,phases={})
        for p in PH:
            ii=w[ph[w]==p]
            if not len(ii): continue
            i=ii[-1]; R_=np.zeros(9); mujoco.mju_quat2Mat(R_,q[i,a+3:a+7]); R_=R_.reshape(3,3)
            e=(q[i,a:a+3]-goal)*1000; deg=math.degrees(math.acos(np.clip((np.trace(desired.T@R_)-1)/2,-1,1)))
            row['phases'][p]=dict(err_mm=round(float(np.linalg.norm(e)),1),dxyz=e.round(0).tolist(),deg=round(deg,1),ticks=int(len(ii)))
        out.append(row)
json.dump(out,open('phases.json','w'),indent=0)
for fam in sorted(set(r['family'] for r in out)):
    for cls in ('accepted','placement_unverified_by_camera'):
        rr=[r for r in out if r['family']==fam and r['cls']==cls]
        if not rr: continue
        line=[]
        for p in PH:
            E=[r['phases'][p] for r in rr if p in r['phases']]
            if E: line.append('%s %d: %3.0fmm %3.0fdeg'%(p[:7],len(E),np.median([e['err_mm'] for e in E]),np.median([e['deg'] for e in E])))
        print('%-22s %-9s n %3d | %s'%(fam,cls[:9],len(rr),' | '.join(line)))
