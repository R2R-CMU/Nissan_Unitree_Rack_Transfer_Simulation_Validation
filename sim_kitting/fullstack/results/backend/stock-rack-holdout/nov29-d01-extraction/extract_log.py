"""Evaluate saved observations and independent physical poses after each trial."""
from pathlib import Path
import sys,json
import numpy as np
import mujoco
from PIL import Image,ImageDraw
from sim_kitting.fullstack.onboard_replay import camera_frame

f=Path(sys.argv[1]);dest=Path(sys.argv[2]);dest.mkdir(exist_ok=True)
m=mujoco.MjModel.from_xml_path(str(f/'scene.xml'));d=mujoco.MjData(m)
b=np.load(f/'robot-bus.npz');tr=np.load(f/'trajectory.npz');hand=[i for i in range(m.nu) if m.actuator(i).name.startswith('right_hand_')];arm=[i for i in range(m.nu) if m.actuator(i).name.startswith(('right_wrist','right_shoulder','right_elbow'))]
ph=tr['phase'];ts=tr['time']; part=m.body('part_01').id;floor=m.geom('floor').id
rows=[];last_pos=None;last_t=None;last=None;first_floor=None;start=ts[0]
for i,t in enumerate(ts):
 d.qpos[:]=tr['qpos'][i];mujoco.mj_forward(m,d)
 g=d.contact.geom[:d.ncon];sel=m.geom_bodyid[g]==part;ix=sel.any(axis=1)&(d.contact.dist[:d.ncon]<=.0005)
 other=np.where(sel[ix,0],g[ix,1],g[ix,0]);links={m.body(int(m.geom_bodyid[k])).name for k in other}
 digits=sorted({n.split('_')[2] for n in links if n.startswith('right_hand_')})
 xyz=d.xpos[part].copy();held='thumb' in digits and bool(set(digits)&{'index','middle'});r=dict(t=float(t),phase=str(ph[i]),z_m=float(xyz[2]),speed_m_s=None if last_t is None else float(np.linalg.norm(xyz-last_pos)/(t-last_t)),opposed=held,digits=digits,floor=bool(floor in other))
 if held:last=r
 if r['floor'] and first_floor is None:first_floor=r
 rows.append(r);last_pos=xyz;last_t=t
t=b['time'];sel=(b['phase'][1:]=='extract')&(b['phase'][:-1]=='extract')
raw=b['command'][:,arm];qdot=np.diff(raw,axis=0)/np.diff(t)[:,None]
steps=np.abs(np.diff(raw,axis=0));idx=np.argmax(np.max(steps[sel],axis=1)) if np.any(sel) else None
biggest=np.flatnonzero(sel)[idx]+1 if idx is not None else None
eject=None if last is None else max([r['speed_m_s'] for r in rows if last['t']<r['t']<last['t']+.14 and r['speed_m_s'] is not None],default=None)
record=dict(run=f.name,arm_joint_order=[m.actuator(j).name for j in arm],last_opposed=last,first_floor=first_floor,final=rows[-1],last_grip_subsequent_140ms_peak_speed_m_s=eject,highest_z_m=max(r['z_m'] for r in rows),max_arm_target_rate_in_extraction_rad_s=np.abs(qdot[sel]).max(axis=0).tolist() if sel.any() else None, largest_extraction_step=None if biggest is None else {'time':float(t[biggest]),'delta_rad':(raw[biggest]-raw[biggest-1]).tolist(),'arm_velocity_rad_s':b['velocity'][biggest,arm].tolist()}, max_measured_arm_speed_in_extraction=np.abs(b['velocity'][1:][sel][:,arm]).max(axis=0).tolist() if sel.any() else None)
(dest/(f.name+'.json')).write_text(json.dumps(record,indent=2)+'\n')
frames=[r for r in json.loads((f/'sensors/exposures.json').read_text()) if r['camera']=='head']
anchors=(13.5,14.04,14.4) if sys.argv[1].endswith('351510092-head-rgbd-s01') and 'stock-pilot-am' in f.name else ((last['t'] if last else 10)-.5,(last['t'] if last else 10), (last['t'] if last else 10)+.5)
images=[]
for anchor in anchors:
 r=min(frames,key=lambda x:abs(anchor-x['t'])); frame=camera_frame(f/'sensors',r);images.append((Image.fromarray(frame.rgb),r['t']))
out=Image.new('RGB',(sum(im.width for im,_ in images),images[0][0].height+36),'white');dr=ImageDraw.Draw(out);x=0
for im,tm in images:
 out.paste(im,(x,36));dr.text((x+8,10),f'G1 head RGB  |  {tm:.2f} s',fill=(0,0,0));x+=im.width
out.thumbnail((1200,500));out.save(dest/(f.name+'-head.jpg'))
