"""Independent contact reconstruction from the saved free-body poses; never used in control."""
from collections import defaultdict
from pathlib import Path
import json,sys
import mujoco,numpy as np
folder=Path(sys.argv[1])
m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m);trace=np.load(folder/'trajectory.npz')
body_by_geom=m.geom_bodyid
body=[m.body(i).name for i in range(m.nbody)];geom=[m.geom(i).name for i in range(m.ngeom)]
def robot(b):
 n=m.body_rootid[b]
 return body[n]=='pelvis'
contacts={}
def add(key,t,phase,za,zb,dist):
 x=contacts.setdefault(key,dict(first_s=t,last_s=t,states=set(),materials=set(),phases=set(),max_penetration_mm=0.))
 x['last_s']=t;x['states'].add(t);x['phases'].add(phase);x['materials'].add((za,zb));x['max_penetration_mm']=max(x['max_penetration_mm'],-1000*float(dist))
units={name for name in body if name.startswith('part_') and len(name)==7}
others=[name for name in sorted(units) if name!='part_03'];around={k:[] for k in others}
for i,q in enumerate(trace['qpos']):
 t=round(float(trace['time'][i]),3);phase=str(trace['phase'][i]);d.qpos[:]=q;mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
 if t>=2.0:
  for n in others:
   v=d.body(n);around[n].append((v.xpos.copy(),v.xmat.copy().reshape(3,3)))
 for j in range(d.ncon):
  c=d.contact[j];g,h=c.geom;ag,bg=int(body_by_geom[g]),int(body_by_geom[h])
  if c.dist>=0:continue
  for gi,gb,hi,hb in ((g,ag,h,bg),(h,bg,g,ag)):
   a,b=body[gb],body[hb];z=geom[hi]
   if robot(gb):
    if z.startswith(('source_','target_')):
     add('robot_touched_'+('source' if z.startswith('source') else 'destination'),t,phase,a,z,c.dist)
    elif b in others:
     add('robot_touched_other_stock',t,phase,a,b,c.dist)
   if a=='part_03':
    if b in others:add('ordered_part_touched_other_stock',t,phase,a,b,c.dist)
    if z.startswith(('source_','target_')):
     pocket='source_cell03_' if z.startswith('source_') else 'target_cell03_'
     if z.startswith(pocket):k='in_own_'+('source' if z.startswith('source') else 'destination')
     else:k='ordered_part_touched_other_fixture'
     add(k,t,phase,geom[gi],z,c.dist)
collisions={}
for name,s in contacts.items():
 s['states']=len(s['states']);s['materials']=sorted(s['materials']);s['phases']=sorted(s['phases']);s['max_penetration_mm']=round(s['max_penetration_mm'],2);collisions[name]=s
metrics={}
for k,vals in around.items():
 x0,R0=vals[0]
 pos=[np.linalg.norm(x-x0) for x,_ in vals]
 angles=[np.rad2deg(np.arccos(np.clip((np.trace(R0.T@R)-1)/2,-1,1))) for _,R in vals]
 metrics[k]=dict(max_displacement_mm=round(1000*max(pos),2),max_attitude_change_deg=round(max(angles),2))
report=dict(run=folder.name,rate_hz=50,scope='Scorer-only contacts at stored 50 Hz generalized coordinates. Penetration is a distance, not a motor or contact force. Passive settling of the other stock is compared after 2 seconds.',contacts=collisions,other_stock_after_2s=metrics)
Path('/tmp/r2r-hatch-win-contacts.json').write_text(json.dumps(report,indent=2)+'\n')
print({k:(v['states'],v['max_penetration_mm']) for k,v in collisions.items()})
print('other_stock_top',sorted(metrics.items(),key=lambda x:-x[1]['max_displacement_mm'])[:3])
