"""A gravity-only receiving-fixture test, separate from any robot transfer."""
import copy,json,sys
from pathlib import Path
from itertools import product
from xml.etree import ElementTree as ET
import mujoco
import numpy as np
sys.path.insert(0,str(Path.cwd()))
from sim_kitting.fullstack.compact_cell import cell
from sim_kitting.fullstack.compact_job import placement_rotation
from sim_kitting.fullstack.compact_score import rotation_angle
p=Path(sys.argv[1]);out=Path(sys.argv[2]);out.parent.mkdir(parents=True,exist_ok=True);src=ET.parse(p).getroot()
x=ET.Element('mujoco');ET.SubElement(x,'compiler',angle='radian');op=copy.deepcopy(src.find('option'));x.append(op)
world=ET.SubElement(x,'worldbody');ET.SubElement(world,'geom',type='plane',size='2 2 .1',contype='8',conaffinity='23')
cart=ET.SubElement(world,'body',name='cart')
for g in src.find(".//body[@name='target_cart']").findall('geom'):
 if g.get('name','').startswith('target_cell') and g.get('contype','1')!='0':
  g=copy.deepcopy(g);g.attrib.pop('material',None);cart.append(g)
old=src.find(".//body[@name='part_09']");part=ET.SubElement(world,'body',name='hatch');ET.SubElement(part,'freejoint')
for g in old.findall('geom'):
 if g.get('contype','0')!='0':
  g=copy.deepcopy(g);g.attrib.pop('material',None);part.append(g)
m=mujoco.MjModel.from_xml_string(ET.tostring(x,encoding='unicode'));bid=m.body('hatch').id;gids=np.flatnonzero(m.geom_bodyid==bid);R=placement_rotation('upper_hatch_finisher')
zmin=1e5
for g in gids:
 rot=np.empty(9);mujoco.mju_quat2Mat(rot,m.geom_quat[g]);radius=np.abs((R@rot.reshape(3,3))[2])@m.geom_size[g];zmin=min(zmin,(R@m.geom_pos[g])[2]-radius)
goal=cell('target',8);goal[0]+=.036;goal[2]-=zmin
rows=[]
for dx,dy,roll in product((-.025,0.,.025),(-.020,0.,.020),(-12,0,12)):
 d=mujoco.MjData(m);a=np.deg2rad(roll);delta=np.array([[1.,0,0],[0,np.cos(a),-np.sin(a)],[0,np.sin(a),np.cos(a)]])
 quat=np.empty(4);mujoco.mju_mat2Quat(quat,(delta@R).ravel());d.qpos[:3]=goal+[dx,dy,.012];d.qpos[3:7]=quat
 mujoco.mj_step(m,d,nstep=round(1.5/m.opt.timestep))
 ang=rotation_angle(R.T@d.xmat[bid].reshape(3,3));pos=np.linalg.norm(d.xpos[bid]-goal);tilt=np.rad2deg(np.arcsin(min(1.,abs(d.xmat[bid,8]))))
 shelf=any((int(c.geom[0]) in gids and m.geom(int(c.geom[1])).name.startswith('target_cell09') and c.frame[2]<-.17) or (int(c.geom[1]) in gids and m.geom(int(c.geom[0])).name.startswith('target_cell09') and c.frame[2]>.17) for c in d.contact[:d.ncon])
 ok=bool(ang<=20 and pos<.05 and tilt<=15 and shelf and np.linalg.norm(d.qvel[:3])<.025)
 rows.append(dict(release_dx_mm=dx*1000,release_dy_mm=dy*1000,release_roll_error_deg=roll,position_error_mm=round(float(pos)*1000,2),angle_error_deg=round(ang,2),target_support=bool(shelf),accepted=ok))
s=dict(test='Passive fixture in native MuJoCo, no robot present. True colliding geometry of the same hatch and 15 destination pockets; zero release velocity from 12mm above ideal target. Vary initial translation and roll as listed; gravity for 1.5 s. This is a fixture diagnostic, not evidence of a robot transfer.',source_scene=str(p),initial_target_xyz=goal.tolist(),success=sum(r['accepted'] for r in rows),total=len(rows),rows=rows)
out.write_text(json.dumps(s,indent=2)+'\n');print(out,s['success'],s['total'])
