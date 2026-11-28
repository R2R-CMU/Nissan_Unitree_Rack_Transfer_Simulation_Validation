"""Scoring-only stock/gripper geometry at matching lift stages during archived physical runs."""
import json,sys
from pathlib import Path
import numpy as np,mujoco
def read(path):
 m=mujoco.MjModel.from_xml_path(str(path/'scene.xml')); d=mujoco.MjData(m); tr=np.load(path/'trajectory.npz'); b=m.body('part_03').id
 def short(v):return np.round(v,2).tolist()
 out={}; old=False; initial=None
 for phase,fractions in [('close',[.05,.4,.7,.98]),('lift',[.05,.3,.55,.9]),('extract',[.05,.4,.75,.98])]:
  inds=np.flatnonzero(tr['phase']==phase)
  if not len(inds):continue
  for f in fractions:
   i=inds[min(len(inds)-1,int(len(inds)*f))]; d.qpos[:]=tr['qpos'][i];mujoco.mj_forward(m,d);stock=d.body('part_03'); R=stock.xmat.reshape(3,3); palm=d.site('grasp_center'); palmR=palm.xmat.reshape(3,3); delta=palm.xpos-stock.xpos
   if initial is None:initial=palmR.copy()
   hand={}; touch=[];digit={}
   for name in ('thumb','index','middle'):
    g=d.geom('pad_'+name); digit[name]=short(1000*(R.T@(g.xpos-stock.xpos)))
   for c in d.contact:
    a,z=c.geom
    if b not in m.geom_bodyid[[a,z]] or c.dist>.001:continue
    part,other=(a,z) if m.geom_bodyid[a]==b else (z,a)
    name=m.geom(other).name
    if m.body(m.geom_bodyid[other]).name.startswith('right_'):
     hand.setdefault(m.body(m.geom_bodyid[other]).name.replace('right_hand_',''),set()).add(m.geom(part).name.replace('part_03_',''))
    elif name[:6]=='source':touch.append(name)
   out[phase+'_'+str(f)]={'time':round(float(tr['time'][i]),3),'palm_in_part_mm':short(1000*R.T@delta),'d_ang':round(float(np.rad2deg(np.arccos(np.clip((np.trace(initial.T@palmR)-1)/2,-1,1)))),1),'digits_in_part_mm':digit,'fingers':{k:list(v) for k,v in hand.items()},'rack':list(set(touch))}
 return out
base=Path('sim_kitting/fullstack/results/onboard');cases=['receiver-l-1059548187-head-rgb-s03','top-combined-ag-1059548187-head-rgbd-s03','top-row-l-control-1939906775-head-rgb-s03','top-combined-ag-1939906775-head-rgbd-s03']
record={name:read(base/name) for name in cases}
Path('/tmp/r2r-hatch-source-contacts.json').write_text(json.dumps(record,indent=2)+'\n')
for name,s in record.items():
 print(name)
 for k in ['close_0.4','close_0.98','lift_0.3','lift_0.9','extract_0.4']:
  a=s[k];print(k,a['palm_in_part_mm'],a['digits_in_part_mm'],list(a['fingers']),a['rack'],a['d_ang'])
