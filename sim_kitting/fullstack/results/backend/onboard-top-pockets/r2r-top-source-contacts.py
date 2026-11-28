from pathlib import Path
import json,numpy as np,mujoco,sys
for root in map(Path,sys.argv[1:]):
 t=np.load(root/'trajectory.npz');ord=json.load(open(root/'summary.json'))['orders'][0];m=mujoco.MjModel.from_xml_path(str(root/'scene.xml'));d=mujoco.MjData(m);bi=m.body(ord['unit']).id;first=np.flatnonzero(t['phase']=='close')
 if not len(first):continue
 out=[]
 for i in range(first[0],len(t['time']),3):
  if t['phase'][i] not in ('close','lift','extract','inspect_load','load_observation_missing'):continue
  d.qpos[:]=t['qpos'][i];mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
  g=d.contact.geom[:d.ncon];other=np.where(m.geom_bodyid[g[:,0]]==bi,g[:,1],g[:,0]);sel=np.any(m.geom_bodyid[g]==bi,axis=1)&(d.contact.dist[:d.ncon]<.0005); names=[(m.body(m.geom_bodyid[z]).name,m.geom(z).name) for z in other[sel]]
  coord=d.xmat[bi].reshape(3,3).T@(d.site('grasp_center').xpos-d.xpos[bi]);R=d.xmat[bi].reshape(3,3)
  out.append(dict(time=float(t['time'][i]),phase=str(t['phase'][i]),palm_relative_mm=(1000*coord).round(1).tolist(),part_xyz=d.xpos[bi].round(4).tolist(),rotation=R.round(3).tolist(),digits=sorted({b for b,n in names if b.startswith('right_hand')}),support=sorted(set(n for b,n in names if n.startswith('source_cell') or n=='floor'))))
 name='/tmp/'+root.name+'-source-contact.json';Path(name).write_text(json.dumps(out))
 for phase in ('close','lift','extract','inspect_load'):
  rows=[r for r in out if r['phase']==phase]
  if rows:
   print(root.name,phase,'first',rows[0]['part_xyz'],rows[0]['palm_relative_mm'],rows[0]['digits'],'last',rows[-1]['part_xyz'],rows[-1]['palm_relative_mm'],rows[-1]['digits'])
