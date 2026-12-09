"""Score logged part-pose estimates against the recorded truth. Robot-relative error: the estimated part pose in the
policy's estimated pelvis frame v the true part pose in the true pelvis frame (what the grasp depends on); also the
plain world error. Usage: score_estimates.py <run_dir> <est.json> [more pairs...]"""
import sys, json, numpy as np, mujoco, collections
FAM={'lh_upper_b_pillar':'pillar','upper_hatch_finisher':'hatch','back_door_finisher':'backdoor'}
def qmat(q): R=np.zeros(9); mujoco.mju_quat2Mat(R,np.asarray(q,float)); return R.reshape(3,3)
def ang(R): return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1))))
rows=[]
args=sys.argv[1:]
for run,est in zip(args[::2],args[1::2]):
    m=mujoco.MjModel.from_xml_path(run+'/scene.xml'); tr=np.load(run+'/trajectory.npz',allow_pickle=True); t=tr['time']; q=tr['qpos']; oi=tr['order_index']
    E=json.load(open(est))['estimates']
    for e in E:
        if not e['found']: rows.append(dict(fam=FAM[e['part_type']],slot=e['slot'],found=False)); continue
        i=int(np.argmin(np.abs(t-e['t']))); k=int(oi[i])
        ap=tr['active_part'][i]; part=ap if str(ap).startswith('part_') else f'part_{int(ap)+1:02d}'
        a=m.joint(part+'_free').qposadr.item(); pt,Rt=q[i,a:a+3],qmat(q[i,a+3:a+7])
        Pt,RPt=q[i,:3],qmat(q[i,3:7]); Pe,RPe=np.array(e['pelvis_pos']),qmat(e['pelvis_quat'])
        pe,Re=np.array(e['pos']),np.array(e['R'])
        rel_t=RPt.T@(pt-Pt); rel_e=RPe.T@(pe-Pe)
        rows.append(dict(fam=FAM[e['part_type']],slot=e['slot'],found=True,phase=e['phase'],dt=float(t[i]-e['t']),
                         rel_mm=float(np.linalg.norm(rel_e-rel_t)*1000),rel_xyz_mm=((rel_e-rel_t)*1000).round(1).tolist(),
                         rel_deg=ang((RPe.T@Re).T@(RPt.T@Rt)),world_mm=float(np.linalg.norm(pe-pt)*1000),world_deg=ang(Re.T@Rt),
                         loc_mm=float(np.linalg.norm(Pe-Pt)*1000)))
F=[r for r in rows if r['found']]
print('estimates',len(rows),'found',len(F),'max |dt| s %.3f'%max(abs(r['dt']) for r in F))
def s(x): x=np.array(x); return '%5.1f / %5.1f / %6.1f'%(np.median(x),np.percentile(x,90),x.max())
for g in ['all','pillar','hatch','backdoor','top','middle','bottom']:
    R=[r for r in F if g=='all' or r['fam']==g or ['top','middle','bottom'][r['slot']//5]==g]
    if R: print('%-8s n %3d | robot-relative mm %s | deg %s | world mm %s | pelvis loc mm %s'%(g,len(R),s([r['rel_mm'] for r in R]),s([r['rel_deg'] for r in R]),s([r['world_mm'] for r in R]),s([r['loc_mm'] for r in R])))
json.dump(rows,open('scored.json','w'),indent=1)
