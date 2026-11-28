"""Offline setup and support experiment. No score state is sent to the controller."""
import argparse,copy,json,math,xml.etree.ElementTree as ET
from pathlib import Path
import mujoco,numpy as np

from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import YAW
from sim_kitting.fullstack.physics import rz
from sim_kitting.fullstack.free_wrist_turn import rotation_error
base=Path('sim_kitting/fullstack/results/onboard'); folder=base/'receiver-l-1059548187-head-rgb-s03'
m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m); name='part_03'; bid=m.body(name).id
goal,Rstar=target_point(m,bid,2,'upper_hatch_finisher'); rackR=rz(YAW['target'])
parts=np.flatnonzero((m.geom_bodyid==bid)&(m.geom_contype!=0)); fingers=[g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith(('right_hand','right_wrist')) and m.geom_contype[g]]
rack=[i for i in range(m.ngeom) if m.geom(i).name.startswith(('target_cell03_','target_cell04_divider')) and m.geom_contype[i]]
pairs=[(g,h) for h in rack for g in fingers]; ppairs=[(g,h) for h in rack for g in parts]
source=ET.parse(folder/'scene.xml').getroot();root=ET.Element('mujoco');ET.SubElement(root,'compiler',angle='radian');root.append(copy.deepcopy(source.find('option')));wb=ET.SubElement(root,'worldbody');cart=copy.deepcopy(source.find(".//body[@name='target_cart']"));part=copy.deepcopy(source.find(".//body[@name='part_03']"));wb.extend([cart,part])
for e in list(cart):
 if e.tag!='geom' or e.get('contype')!='8':cart.remove(e)
for e in list(part):
 if e.tag not in ('geom','freejoint','inertial') or (e.tag=='geom' and e.get('contype')!='2'):part.remove(e)
sm=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));sd=mujoco.MjData(sm)
initial=[]
for episode in ('receiver-l-1059548187-head-rgb-s03','insertion-e-3833379582-head-rgb-s03'):
 ar=np.load(base/episode/'trajectory.npz')
 for ph in ('preinsert','lower'):
  d.qpos[:]=ar['qpos'][np.flatnonzero(ar['phase']==ph)[0]];mujoco.mj_forward(m,d)
  ids=np.r_[parts,fingers];rot=d.xmat[bid].reshape(3,3).T;xyz=(d.geom_xpos[ids]-d.xpos[bid])@rot.T;ang=rot[None,:,:]@d.geom_xmat[ids].reshape(-1,3,3)
  initial.append((xyz,ang))
def lowpoint(rot):
 geo=parts;orient=np.array([rot@quat_to_mat(m.geom_quat[g]) for g in geo])
 return np.min((m.geom_pos[geo]@rot.T)[:,2]-np.sum(np.abs(orient[:,2,:])*m.geom_size[geo],axis=1))
def quat_to_mat(q):
 x=np.empty(9);mujoco.mju_quat2Mat(x,q);return x.reshape(3,3)
def rot_xyz(roll,tilt,yaw):
 r,p,y=np.radians([roll,tilt,yaw]); cr,sr=np.cos(r),np.sin(r); cp,sp=np.cos(p),np.sin(p)
 return np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])@np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])@rz(y)

floor_height=goal[2]+lowpoint(Rstar); out=[];clear=[]
for yaw in (0,-6,6,-12,12):
 for tilt in (0,5,-5,10,-10):
  for roll in (0,-6,6):
   if math.hypot(tilt,roll)>11:continue
   rot=rackR@rot_xyz(roll,tilt,yaw)@rackR.T@Rstar
   z=floor_height-lowpoint(rot)+.0010
   for setback in (0,10,20,25,30,35,40,45,48):
    for y in (0,-10,10,-20,20,-30,30):
     pos=goal+rackR@np.array([-setback*.001,y*.001,z-goal[2]])
     if np.linalg.norm(pos-goal)>.0495:continue
     # SKU geometry is identical in all observed grasps.
     xyz,ang=initial[0];d.geom_xpos[parts]=pos+(xyz[:len(parts)]@rot.T);d.geom_xmat[parts]=(rot[None]@ang[:len(parts)]).reshape(-1,9)
     pmin=min(mujoco.mj_geomDistance(m,d,g,h,.018,None) for g,h in ppairs)
     if pmin<-.0005:continue
     gaps=[]
     for xyz,ang in initial:
      d.geom_xpos[fingers]=pos+(xyz[len(parts):]@rot.T);d.geom_xmat[fingers]=(rot[None]@ang[len(parts):]).reshape(-1,9)
      gaps.append(min(mujoco.mj_geomDistance(m,d,g,h,.03,None) for g,h in pairs))
     if min(gaps)<-.0005:continue
     q=np.empty(4);mujoco.mju_mat2Quat(q,rot.ravel());vals=[]
     for dz in (0.001,0.004):
      mujoco.mj_resetData(sm,sd);sd.qpos[:]=np.r_[pos+[0,0,dz],q];mujoco.mj_step(sm,sd,nstep=round(.90/sm.opt.timestep));mujoco.mj_forward(sm,sd)
      b=sd.body(name);end=b.xpos;R=b.xmat.reshape(3,3)
      err=np.linalg.norm(end-goal);de=np.linalg.norm(rotation_error(R,Rstar));v=np.linalg.norm(sd.qvel[:3]);om=np.linalg.norm(sd.qvel[3:]);til=np.abs(np.degrees(np.arcsin(np.clip((rackR.T@R)[2,2],-1,1))))
      vals.append(dict(mm=round(float(err*1000),2),deg=round(float(np.degrees(de)),2),tilt=round(float(til),2),speed=round(float(v),4),omega=round(float(om),4),ok=bool(err<.050 and np.degrees(de)<=20 and til<=15 and v<.025 and om<.15)))
     clear.append(dict(setback=setback,y=y,yaw=yaw,tilt=tilt,roll=roll,raise_mm=round(float(1000*(z-goal[2])),2),clearance_mm=np.round(1000*np.array(gaps),2).tolist(),rest=vals))
 feasible=[r for r in clear if all(x['ok'] for x in r['rest'])];print('yaw',yaw,'clear',len(clear),'stable',len(feasible),flush=True)
ranked=sorted(feasible,key=lambda r:min(50-max(v['mm'] for v in r['rest']),min(r['clearance_mm'])+1,20-max(v['deg'] for v in r['rest'])),reverse=True)
out=dict(unmodified_scene=True,scope='Static historical gripper interference followed by 900 ms free-part settle without the hand. This is fixture feasibility only.',model_folder=str(folder),clear=len(clear),stable=len(feasible),top=ranked[:35],all_clear=clear)
Path('/tmp/r2r-top-unchanged-fit.json').write_text(json.dumps(out,indent=2));print(ranked[:3],flush=True)
