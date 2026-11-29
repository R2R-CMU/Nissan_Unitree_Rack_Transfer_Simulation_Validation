"""Offline collision-envelope estimate on two archived hatch entries; no controller imports this file."""
from itertools import product
from pathlib import Path
import json
import sys

import mujoco
import numpy as np
import cv2

angles=np.radians(list(product(range(0,360,15),range(-90,91,15))))
directions=np.stack([np.cos(angles[:,0])*np.cos(angles[:,1]),np.sin(angles[:,0])*np.cos(angles[:,1]),np.sin(angles[:,1])],axis=1)
from sim_kitting.fullstack.compact_job import FLANGE_FINGERS
from sim_kitting.fullstack.physics import HAND_ANGLES

study=Path(__file__).resolve().parent
runs=Path(sys.argv[1])
options=[('stock',0,0,0),('height_only',0,-.033,0),
         ('level_open',1,-.012,0),('level_folded',1,-.012,.35),('level_folded_mid',1,0,.35),
         ('half_level_folded',.5,-.012,.35),('three_quarter_folded',.75,-.012,.35)]
scores={name:[] for name,*_ in options}
for seed in (4196986951,3420235617):
 folder=runs/f'stock-tags94-ba-{seed}-head-rgbd-shipment'
 m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m)
 fingers=[m.jnt_qposadr[m.joint('right_hand_'+key+'_joint').id] for key in HAND_ANGLES]
 local=[]
 for g in range(m.ngeom):
  link=m.body(m.geom_bodyid[g]).name
  if not m.geom_contype[g] or not link.startswith(('right_wrist','right_hand')):continue
  typ=m.geom_type[g];s=m.geom_size[g]
  if typ==mujoco.mjtGeom.mjGEOM_MESH:
   mesh=m.geom_dataid[g];first=m.mesh_vertadr[mesh]
   vertices=m.mesh_vert[first:first+m.mesh_vertnum[mesh]]
   vertices=vertices[np.unique(np.argmax(vertices@directions.T,axis=0))]
  elif typ==mujoco.mjtGeom.mjGEOM_BOX: vertices=np.array(list(product((-1,1),repeat=3)))*s
  elif typ==mujoco.mjtGeom.mjGEOM_SPHERE:
   vertices=directions*s[0]
  else:raise ValueError(typ)
  local.append((g,vertices))
 with np.load(folder/'trajectory.npz') as trace:
  ids=np.flatnonzero((trace['order_index']==1)&(trace['phase']=='enter'))[::100]
  poses=trace['qpos'][ids]
 for pose in poses:
  d.qpos[:]=pose;mujoco.mj_forward(m,d);top=m.geom('source_cell04_shelf');bottom=m.geom('source_cell09_shelf')
  lo=d.geom_xpos[bottom.id,2]+m.geom_size[bottom.id,2];hi=d.geom_xpos[top.id,2]-m.geom_size[top.id,2]
  front=d.geom_xpos[bottom.id,0]-m.geom_size[bottom.id,0]
  y=d.geom_xpos[bottom.id,1];half=m.geom_size[bottom.id,1]-.003
  tcp=d.site('grasp_center').xpos.copy();original=d.site('grasp_center').xmat.reshape(3,3).copy()
  for name,level,dz,fold in options:
   d.qpos[:]=pose
   if fold:d.qpos[fingers]=FLANGE_FINGERS*fold
   mujoco.mj_forward(m,d)
   target=cv2.Rodrigues((1-level)*cv2.Rodrigues(original)[0])[0]
   points=np.concatenate([vertices@d.geom_xmat[g].reshape(3,3).T+d.geom_xpos[g] for g,vertices in local])
   points=(points-tcp)@original@target.T+tcp+[.035,0,dz]
   inward=points[points[:,0]>=front]
   if len(inward):
    slack=np.min(np.stack([inward[:,2]-lo,hi-inward[:,2],half-np.abs(inward[:,1]-y)]))
    scores[name].append(float(slack))
out={}
for name,vals in scores.items():
 out[name]={'sampled_poses':len(vals),'clear_fraction':sum(x>0 for x in vals)/len(vals),'median_margin_mm':round(np.median(vals)*1000,2),'p10_margin_mm':round(np.percentile(vals,10)*1000,2)}
(study/'entry-envelope.json').write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps(out))
