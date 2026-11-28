"""Extract direct rack-to-robot measurements from the original head RGB-D and encoders."""
from pathlib import Path
import json,sys
from collections import Counter
import numpy as np, cv2, mujoco
from sim_kitting.fullstack.onboard_labels import PrintedPartReader,_faces,_face_corners
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners
from sim_kitting.fullstack.onboard_top_empty import optical_fit
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.compact_cell import local,world,cell
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
register_nissan_parts();cv2.setNumThreads(1)
def inspect(id):
 f=Path('sim_kitting/fullstack/results/onboard')/id;fs=f/'sensors'
 assert id=='inspection-d-4187464910-head-wrist-rgbd-s02'
 import xml.etree.ElementTree as ET
 # This older archive predates the raw motor bus. Reconstruct only actuated joint encoder channels.
 shared=f.parent/'stock-pilot-am-2946971498-head-rgbd-s02'
 cal=mujoco.MjModel.from_xml_path(str(shared/'robot-calibration.xml')); d=mujoco.MjData(cal)
 qadr=cal.jnt_qposadr[cal.actuator_trnid[:,0]]
 meta=ET.parse(f/'scene.xml');fovy=float(meta.find(".//camera[@name='g1_head_rgb']").get('fovy'))
 imgs={r['t']:{'name':'g1_head_rgb','fovy':fovy,**r} for r in json.loads((fs/'exposures.json').read_text()) if r['camera']=='head'}
 plant=mujoco.MjModel.from_xml_path(str(f/'scene.xml'))
 actuator_joints=[cal.joint(int(cal.actuator_trnid[i,0])).name for i in range(cal.nu)]
 tr=np.load(f/'trajectory.npz')
 addrs=[int(plant.joint(name).qposadr[0]) for name in actuator_joints]
 bus=dict(time=tr['time'],phase=tr['phase'],position=tr['qpos'][:,addrs],head=[round(t,6) if round(t,6) in imgs else -1. for t in tr['time']])
 rack={k:v for k,v in surveyed_tag_corners().items() if 190<=k<=209 or 330<=k<=344}
 labels={405+i:_face_corners(face) for i,face in enumerate(_faces('lh_upper_b_pillar'))}
 det=PrintedPartReader().detector;rows=[];anchor=None;anchor_clock=None
 for i,t in enumerate(bus['time']):
  ph=str(bus['phase'][i]);stamp=bus['head'][i]
  if stamp<0 or ph not in ['carry','orient_payload','preinsert','insert','lower','open','withdraw','hold_for_localization','verify_placement']:continue
  frame=camera_frame(fs,imgs[stamp]);corners,ids,_=det.detectMarkers(frame.rgb)
  vis={} if ids is None else {int(n):v.reshape(4,2) for n,v in zip(ids.flat,corners)}
  fixed=sorted(vis.keys()&rack.keys());serial=sorted(vis.keys()&labels.keys());K=frame.intrinsics()
  row={'t':round(float(t),3),'phase':ph,'fixed':fixed,'serial':serial};rows.append(row)
  d.qpos[:3]=0;d.qpos[3:7]=[1,0,0,0];d.qpos[qadr]=bus['position'][i]
  mujoco.mj_kinematics(cal,d);mujoco.mj_camlight(cal,d)
  hd=d.cam('g1_head_rgb');opt=hd.xmat.reshape(3,3)@np.diag([1.,-1.,-1.]);palm=d.site('grasp_center').xpos
  body_opt=opt.T@(-hd.xpos);palm_opt=opt.T@(palm-hd.xpos)
  rr=optical_fit(vis,rack,frame.depth,K,(.12,3.0)) if len(fixed)>=2 else None
  pp=optical_fit(vis,labels,frame.depth,K,(.12,2.0)) if serial else None
  if rr is not None:
   R,c=rr
   row['base_in_rack_m']=local('target',R.T@(body_opt-c)).round(4).tolist()
   row['palm_in_rack_m']=local('target',R.T@(palm_opt-c)).round(4).tolist()
  if pp is not None:
   R,c=pp
   row['palm_minus_expected_grasp_mm']=(1000*(R.T@(palm_opt-c)-np.array([.023,-.008,0.]))).round(2).tolist()
   palm_pose=d.site('grasp_center').xmat.reshape(3,3)
   anchor=(palm_pose.T@(hd.xpos+opt@pp[1]-palm), palm_pose.T@opt@pp[0])
   anchor_clock=float(t)
  if rr is not None and anchor is not None:
   palm_pose=d.site('grasp_center').xmat.reshape(3,3)
   est=hd.xpos+opt@(rr[1]); estimated_object=palm+palm_pose@anchor[0]
   row['predicted_part_in_rack_m']=local('target',rr[0].T@(opt.T@(estimated_object-hd.xpos)-rr[1])).round(4).tolist()
   row['predicted_world_rotation']=(rr[0].T@opt.T@palm_pose@anchor[1]).round(5).tolist()
   row['anchor_t']=round(anchor_clock,3)
  if rr is not None and pp is not None:
   row['part_in_rack_m']=local('target',rr[0].T@(pp[1]-rr[1])).round(4).tolist()
 # Separate comparator reads external physics state only after all optical rows have been produced.
 tr=np.load(f/'trajectory.npz');m=mujoco.MjModel.from_xml_path(str(f/'scene.xml'));dphys=mujoco.MjData(m)
 target=m.body('part_02').id;g,_=target_point(m,target,1,'lh_upper_b_pillar');correct=local('target',g)
 samples=[];hits=Counter()
 ib=np.where(tr['phase']=='insert')[0];assert len(ib)
 for i in range(max(0,ib[0]-100),len(tr['time']),5):
  dphys.qpos[:]=tr['qpos'][i];mujoco.mj_kinematics(m,dphys);mujoco.mj_comPos(m,dphys);mujoco.mj_collision(m,dphys)
  p=dphys.xpos[target];pelvis=dphys.body('pelvis').xpos;palm=dphys.site('grasp_center').xpos;contacts=set()
  for c in dphys.contact:
   if c.dist>.0005:continue
   a,b=map(int,c.geom)
   for a,b in ((a,b),(b,a)):
    an=m.body(int(m.geom_bodyid[a])).name;bn=m.body(int(m.geom_bodyid[b])).name;obj=m.geom(b).name
    if an=='part_02' and (bn.startswith('right_hand') or bn=='target_cart'):contacts.add((an,bn if bn.startswith('right_hand') else obj))
    if an.startswith('right_hand') and bn=='target_cart':contacts.add((an,obj))
  s={'t':round(float(tr['time'][i]),3),'phase':str(tr['phase'][i]),
     'base_in_rack_m':local('target',pelvis).round(4).tolist(),'palm_in_rack_m':local('target',palm).round(4).tolist(),
     'goal_delta_mm':(1000*(local('target',p)-correct)).round(2).tolist(),
     'grip_error_mm':round(float(np.linalg.norm(dphys.xmat[target].reshape(3,3).T@(palm-p)-np.array([.023,-.008,0.]))*1000),2),
     'part_right_hand':any(a=='part_02' and b.startswith('right_hand') for a,b in contacts),
     'rack_contacts':sorted(' / '.join(pair) for pair in contacts if not pair[1].startswith('right_hand'))}
  samples.append(s);hits.update(s['rack_contacts'])
 return {'id':id,'optics':rows,'scorer_only':samples,'contact_count':hits,'nominal_center_rack':correct.tolist()}
result=inspect(sys.argv[1]);Path('/tmp/r2r-holdout-d02-'+sys.argv[1]+'.json').write_text(json.dumps(result,separators=(',',':')));print(result['id'],len(result['optics']),len(result['scorer_only']))
