from pathlib import Path
import argparse,json,mujoco,numpy as np
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import local
from sim_kitting.fullstack.free_wrist_turn import rotation_error
def inspect(f):
 m=mujoco.MjModel.from_xml_path(str(f/'scene.xml'));d=mujoco.MjData(m);tr=np.load(f/'trajectory.npz');bus=np.load(f/'robot-bus.npz');o=json.loads((f/'work-order.json').read_text())['orders'][0];bid=m.body(o['serial']).id;goal,rot=target_point(m,bid,o['target'],o['family'])
 ix=np.flatnonzero(tr['phase']=='open')[0];targets=[]
 for dt in [-4.5,-1.5,-1.,-.75,-.5,-.30,-.16,-.04,0,.12,.26,.5,.8,1.]:
  i=ix+round(dt/.02);d.qpos[:]=tr['qpos'][i];mujoco.mj_forward(m,d);tcp=d.site('grasp_center');R=d.xmat[bid].reshape(3,3);rel=R.T@(d.xpos[bid]-tcp.xpos);expected=goal-rot@rel;contacts=[];geom=d.contact.geom[:d.ncon]
  for j,(g,h) in enumerate(geom):
   if d.contact.dist[j]>.0005: continue
   A,B=m.geom(g).name,m.geom(h).name
   right=next((z for z in (m.body(m.geom_bodyid[g]).name,m.body(m.geom_bodyid[h]).name) if z.startswith('right') and z!='right_ankle_roll_link'),None)
   if right and ('target_' in A or 'target_' in B):contacts.append((right,A if 'target_' in A else B))
  joints=[]
  for a in range(m.nu):
   name=m.actuator(a).name
   if name.startswith(('right_shoulder','right_elbow','waist','right_wrist')):
    adr=m.jnt_qposadr[m.actuator_trnid[a,0]];q=d.qpos[adr];v0,v1=m.jnt_range[m.actuator_trnid[a,0]]
    joints.append((name,round(q,3),round(bus['command'][i,a],3),round(min(q-v0,v1-q),3)))
  targets.append(dict(t=round(float(tr['time'][i]),3),dt=dt,phase=str(tr['phase'][i]),part_error_rack_mm=np.round((local('target',d.xpos[bid])-local('target',goal))*1000,1).tolist(),ideal_wrist_error_rack_mm=np.round((local('target',tcp.xpos)-local('target',expected))*1000,1).tolist(),pelvis_xyz=d.xpos[m.body('pelvis').id].round(3).tolist(),wrist_xyz=tcp.xpos.round(3).tolist(),arm_joint_state=joints,touching=sorted(set(contacts))))
 return dict(run=f.name,goal=goal.tolist(),rows=targets)
import sys
p=Path('sim_kitting/fullstack/results/onboard');out=Path(sys.argv[1]);results=[inspect(p/n) for n in sys.argv[2:]]
out.write_text(json.dumps(results,indent=2)+'\n')
for s in results:
 print(s['run'])
 for r in s['rows']:
  if r['dt']<=0 or r['dt']==.26:print(r['dt'],r['part_error_rack_mm'],r['ideal_wrist_error_rack_mm'],r['touching'][:5],[(t[0],t[3]) for t in r['arm_joint_state'] if t[3]<.035])
