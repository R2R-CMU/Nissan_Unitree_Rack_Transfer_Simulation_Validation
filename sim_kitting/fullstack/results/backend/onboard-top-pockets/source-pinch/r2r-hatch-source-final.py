"""Archive close/lift/withdraw contact evidence for scored S03 full-source tests."""
from pathlib import Path
from contextlib import redirect_stdout
import io, json, hashlib
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

base=Path('sim_kitting/fullstack/results/onboard')
seeds=(1059548187,1939906775,3031396671)
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def scene_contents(path):
 root=ET.parse(path).getroot()
 compiler=root.find("compiler")
 meshdir=Path(compiler.get("meshdir",str(path.parent)))
 for node in root.iter():
  if node.get("file") is None:continue
  f=Path(node.get("file"))
  if not f.is_absolute():f=(meshdir if node.tag=="mesh" else path.parent)/f
  node.set("file",digest(f))
 if compiler.get("meshdir") is not None:compiler.set("meshdir","assets-by-content-hash")
 return hashlib.sha256(ET.tostring(root)).hexdigest()
def read(folder):
 score=json.loads((folder/'onboard-score.json').read_text())
 receipt=folder/'sensor-replay.json'
 proof=json.loads(receipt.read_text()) if receipt.is_file() else {}
 film=folder/'recordings-final/film-verified.json'
 films=json.loads(film.read_text()) if film.is_file() else {}
 sequence=score['provenance']['vision'].get('events',[])
 tr=np.load(folder/'trajectory.npz');m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m)
 body=m.body('part_03').id
 states={}
 for phase in ('close','lift','extract','carry'):
  steps=np.flatnonzero(tr['phase']==phase)
  if not len(steps):continue
  times=[];grasp=[];lateral=[];height=[];touch=[]
  for i in steps:
   d.qpos[:]=tr['qpos'][i];mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
   part=d.body('part_03');palm=d.site('grasp_center')
   g=d.contact.geom[:d.ncon];mask=np.any(m.geom_bodyid[g]==body,axis=1)&(d.contact.dist[:d.ncon]<.0005)
   other=np.where(m.geom_bodyid[g[:,0]]==body,g[:,1],g[:,0])[mask]
   hand=set(m.body(m.geom_bodyid[z]).name for z in other);racks=set(m.geom(z).name for z in other if m.geom(z).name.startswith('source'))
   held=any('thumb' in k for k in hand) and any(('middle' in k or 'index' in k) for k in hand)
   times.append(float(tr['time'][i]));grasp.append(held);touch.extend(racks)
   delta=1000*(part.xmat.reshape(3,3).T@(palm.xpos-part.xpos));lateral.append(delta[1]);height.append(delta[2])
  t=np.asarray(times);g=np.asarray(grasp)
  states[phase]={'two_digit_ticks':int(g.sum()),'observed_ticks':len(t),'first_two_digit_s':round(t[g][0],3) if g.any() else None,
                 'last_two_digit_s':round(t[g][-1],3) if g.any() else None,'end_palm_lateral_mm':round(lateral[-1],2),
                 'end_palm_height_mm':round(height[-1],2),'rack_contact_geometries':sorted(set(touch))}
 result=score['by_order'][0]; fixes=score['provenance']['vision'].get('source_centered_faces',[])
 return {'run_id':score['run_id'],'profile':score['profile'],'status':score['stop'],'accepted':result['accepted'],'drop':result['drop'],
         'interventions':score['operator_interventions'],'sim_seconds':score['sim_seconds'],'physics_seconds':score['physics_wall_seconds'],'real_time_factor':score['real_time_factor'],'hardware':score['hardware'],'training_episodes':score['training_episodes'],'lift_mm':round(1000*result['lift_m'],1),
         'withdrawal_events':score['provenance']['vision'].get('source_withdrawal',[]),'source_camera_fixes':len(fixes),'last_source_face_s':fixes[-1][0] if fixes else None,'source_contacts':states,
         'initial_pose':score['initial_pose'],'robot_only_motor_replay':proof.get('passed'),'max_motor_delta':proof.get('max_command_delta'),
         'seven_views':len(films.get('sha256',{})), 'policy_exposures_film':(folder/'policy-head.json').exists(),
         'xml_sha256':digest(folder/'scene.xml'),'canonical_xml_and_assets_sha256':scene_contents(folder/'scene.xml'),'physics_sha256':digest(folder/'trajectory.npz')}
pairs=[]
for i in seeds:
 names=[('hatch-control-ag' if i==3031396671 else 'top-combined-ag')+f'-{i}-head-rgbd-s03',f'hatch-pinch-ai-{i}-head-rgbd-s03']
 names.append(f'hatch-withdraw-aj-{i}-head-rgbd-s03')
 if i!=1939906775:names.append(f'hatch-original-ak-{i}-head-rgbd-s03')
 rows=[read(base/n) if (base/n/'onboard-score.json').exists() else None for n in names]
 out=dict(seed=i,baseline=rows[0],centered=rows[1],bounded_withdrawal=rows[2],original_receiver=rows[3] if len(rows)>3 else None)
 if all(rows):
  out['same_randomized_start']=all(x['initial_pose']==rows[0]['initial_pose'] for x in rows)
  out['same_robot_scene_and_assets_in_AG_AI_AJ']=all(x['canonical_xml_and_assets_sha256']==rows[0]['canonical_xml_and_assets_sha256'] for x in rows[:3])
 for row in rows:
  if row:row.pop('initial_pose')
 pairs.append(out)
 print(i,[(row['status'],row['lift_mm'],row['drop'],row['source_camera_fixes'],row['source_contacts'].get('lift',{}).get('end_palm_lateral_mm')) if row else None for row in rows],flush=True)
Path('/tmp/r2r-hatch-source-geometry-trials.json').write_text(json.dumps({'pairs':pairs,'scope':'Whole free-base simulated G1 from cold command for S03 to D03. AG/AI/AJ share a shorter pair of destination rails and thumb recess. AK uses the original continuous shelf and both original rails. The source shelf is identical throughout. Synthetic part proxy, one head RGB-D with encoders and pelvis IMU.'},indent=2)+'\n')
