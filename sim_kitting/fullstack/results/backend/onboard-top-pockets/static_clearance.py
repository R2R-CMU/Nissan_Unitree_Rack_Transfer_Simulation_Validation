from pathlib import Path
import mujoco,numpy as np,json,sys
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
def scan(folder):
 m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m);tr=np.load(folder/'trajectory.npz');o=json.loads((folder/'work-order.json').read_text())['orders'][0];bid=m.body(o['serial']).id;origin,desired=target_point(m,bid,o['target'],o['family'])
 ghand=[g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith(('right_hand_','right_wrist_')) and m.geom_contype[g]!=0]
 rack=[m.geom('target_cell03_'+n).id for n in ['shelf','dunnage0','dunnage1','roof']]
 parts=[g for g in range(m.ngeom) if m.geom_bodyid[g]==bid and m.geom_contype[g]!=0]
 results=[]
 for phase in ('preinsert','lower'):
  idx=np.flatnonzero(tr['phase']==phase)[0];d.qpos[:]=tr['qpos'][idx];mujoco.mj_forward(m,d);R=desired@d.xmat[bid].reshape(3,3).T;ctr=d.xpos[bid].copy();xyz=d.geom_xpos.copy();Rp=d.geom_xmat.reshape(-1,3,3).copy()
  for side in (0.,-.02,.02):
   for q in range(0,-91,-5):
    translate=origin + rz(YAW['target'])@np.array([q/1000.,side,.003])
    for g in ghand+parts:
     d.geom_xpos[g]=translate+R@(xyz[g]-ctr)
     d.geom_xmat[g]=(R@Rp[g]).ravel()
    hand=min((mujoco.mj_geomDistance(m,d,g,h,.2,None),g,h) for g in ghand for h in rack)
    intersections=[[m.body(m.geom_bodyid[g]).name,m.geom(h).name,round(v*1000,1)] for g in ghand for h in rack if (v:=mujoco.mj_geomDistance(m,d,g,h,.2,None))<.001]
    support=min(mujoco.mj_geomDistance(m,d,g,h,.2,None) for g in parts for h in rack)
    results.append(dict(phase=phase,depth_offset_mm=q,side_mm=int(1000*side),worst_hand_clearance_mm=round(hand[0]*1000,1),hand_contact=intersections,nearest_part_support_mm=round(1000*support,1)))
 return dict(run=folder.name,rows=results)
root=Path('sim_kitting/fullstack/results/onboard');out=Path(sys.argv[1]); res=[scan(root/s) for s in sys.argv[2:]];out.write_text(json.dumps(res,indent=2)+'\n')
for d in res:
 print(d['run'])
 for r in d['rows']:
  if r['side_mm']==0 and r['phase']=='preinsert' and r['depth_offset_mm']%10==0: print(r['depth_offset_mm'],r['worst_hand_clearance_mm'],r['nearest_part_support_mm'],r['hand_contact'][:1])
