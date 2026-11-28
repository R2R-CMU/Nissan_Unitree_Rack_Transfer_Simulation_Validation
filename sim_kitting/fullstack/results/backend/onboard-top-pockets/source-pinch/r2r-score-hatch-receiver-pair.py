"""Independently assess the joined original prefix and physical counterfactual terminal. It is still a branch, not an independently ordered transfer."""
import argparse,json
from pathlib import Path
import numpy as np,mujoco
from sim_kitting.fullstack.onboard_score import score_trace
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
register_nissan_parts()
base=Path('sim_kitting/fullstack/results/onboard/hatch-withdraw-aj-1059548187-head-rgbd-s03');score=json.loads((base/'onboard-score.json').read_text());summary=json.loads((base/'summary.json').read_text())
for folder in map(Path,__import__('sys').argv[1:]):
 s=json.loads(folder.with_suffix('.json').read_text());old=np.load(base/'trajectory.npz');new=np.load(folder/'trajectory.npz');i=s['restored_tick']
 assert old['time'][i]<new['time'][0] <old['time'][i]+.03
 tr={k:np.concatenate([old[k][:i+1],new[k]]) for k in ('time','qpos','qvel','phase')};tr['order_index']=np.zeros(len(tr['time']),int)
 m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m);u='part_03';b=m.body(u).id;floor=m.geom('floor').id;nf=0
 for q in tr['qpos']:
  d.qpos[:]=q;mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d);pairs=d.contact.geom[:d.ncon];relevant=np.any(m.geom_bodyid[pairs]==b,axis=1)&np.any(pairs==floor,axis=1)&(d.contact.dist[:d.ncon]<.0005);nf+=int(np.any(relevant))
 r=score_trace(m,tr,summary['orders'],score['initial_pose'],s['phase'],{'physical_contact_audit':{'per_workpiece_samples':{u:{'floor':nf}}}},s['decisions'])
 result=dict(scope='Joined original prefix and contact-dynamic restored branch; do not count as a fresh source order.',source_rack=base.name,fixture=s['fixture'],prefix_ticks=i+1,branch_ticks=len(new['time']),result=r[0])
 (folder/'independent-score.json').write_text(json.dumps(result,indent=2)+'\n');print(folder,r[0])
