from pathlib import Path
import sys,numpy as np,mujoco
for run in sys.argv[1:]:
 folder=Path('sim_kitting/fullstack/results/onboard')/run;t=np.load(folder/'trajectory.npz');m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m);inds=np.flatnonzero(t['phase']=='extract')
 if not len(inds):continue
 print(run)
 for i in range(inds[0]-15,inds[-1],10):
  d.qpos[:]=t['qpos'][i];mujoco.mj_forward(m,d);o=d.body('part_03');tcp=d.site('grasp_center');p=d.body('pelvis');R=o.xmat.reshape(3,3);hold=[];wall=[]
  for c in d.contact:
   g,h=c.geom
   if m.body('part_03').id not in m.geom_bodyid[[g,h]]:continue
   other=h if m.geom_bodyid[g]==m.body('part_03').id else g
   if c.dist<.001:
    name=m.geom(other).name;link=m.body(m.geom_bodyid[other]).name
    if 'source_' in name:wall.append(name)
    elif 'hand' in link:hold.append(link.replace('right_hand_','').replace('_link',''))
  print(f"{t['time'][i]:.2f}",np.round(o.xpos,3),np.round(tcp.xpos,3),np.round(p.xpos,3),round(np.rad2deg(np.arctan2(R[1,0],R[0,0])),1),','.join(sorted(set(hold))),','.join(sorted(set(wall))))
