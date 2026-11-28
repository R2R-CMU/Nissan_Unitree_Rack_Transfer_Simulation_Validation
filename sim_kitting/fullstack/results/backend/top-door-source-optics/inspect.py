"""Measure printed target displacement from the right-hand grasp landmark in actual archived head frames."""
from pathlib import Path
from hashlib import sha256
import importlib.util, json, os, sys
import cv2, numpy as np, mujoco
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners
from sim_kitting.fullstack.onboard_labels import PrintedPartReader,_faces,_face_corners
from sim_kitting.fullstack.compact_job import FLANGE_OFFSET
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
try:
 from sim_kitting.fullstack import onboard_rgbd_serial as alg
except ImportError:
 source=importlib.util.spec_from_file_location('sim_kitting.fullstack.offline_depth_fit',os.environ['R2R_DEPTH_FIT'])
 alg=importlib.util.module_from_spec(source);source.loader.exec_module(alg)
cv2.setNumThreads(1)
register_nissan_parts()
root=Path('sim_kitting/fullstack/results/onboard')
def sample_run(slug):
 f=root/slug
 recipe=json.loads((f/'work-order.json').read_text());order=recipe['orders'][0]
 number=order['source']+1;family=order['family']
 model=mujoco.MjModel.from_xml_path(str(f/'robot-calibration.xml'))
 qs=model.jnt_qposadr[model.actuator_trnid[:,0]];d=mujoco.MjData(model);assert model.nq==model.nu+7
 bus=np.load(f/'robot-bus.npz',allow_pickle=False)
 entries={r['t']:r for r in json.loads((f/'sensors/exposures.json').read_text()) if r['camera']=='head'}
 detector=PrintedPartReader().detector
 first=400+5*(number-1);faces=_faces(family)
 if slug.startswith('door-m') and family=='back_door_finisher':
  a,r,u,edge=faces[0];faces=(([-abs(a[0]),.008,-.025],r,u,edge),*faces[1:])
 surveyed=surveyed_tag_corners()
 labels={first+i:_face_corners(face) for i,face in enumerate(faces)}
 tcpoffset=FLANGE_OFFSET if family!='lh_upper_b_pillar' else np.array([.023,-.008,0.])
 out=[]
 for i,stamp in enumerate(bus['head']):
  stage=str(bus['phase'][i])
  if stage in ('orient_payload','preinsert'):break
  if stage=='carry' and not slug.startswith('hatch-original-ak'):break
  if stamp<0 or stage not in ('reach_pre','enter','reach','close','lift','extract','inspect_load','retry_open','retry_backout','walk_to_source','carry'):continue
  if stamp not in entries:continue
  frame=camera_frame(f/'sensors',entries[stamp]);corners,ids,_=detector.detectMarkers(frame.rgb)
  obs={} if ids is None else {int(k):v.reshape(4,2) for k,v in zip(ids.flat,corners)}
  candidate={k:v for k,v in obs.items() if k in labels}
  row=dict(t=float(stamp),phase=stage,matching_ids=sorted(candidate))
  out.append(row)
  if frame.depth is None or not candidate:continue
  # Robot-only FK; both translations in pelvis coordinates, so base position and yaw cancel.
  d.qpos[:3]=0;d.qpos[3:7]=[1,0,0,0];d.qpos[qs]=bus['position'][i]
  mujoco.mj_kinematics(model,d);mujoco.mj_camlight(model,d)
  head=d.cam('g1_head_rgb');tcp=d.site('grasp_center').xpos
  axes=head.xmat.reshape(3,3) @ np.diag([1.,-1.,-1.])
  K=frame.intrinsics()
  hypotheses=[]
  for tag,pix in candidate.items():
   fit=alg._surface_pose(pix,labels[tag],K,frame.depth)
   if fit is None:continue
   rot,trans=fit
   errors=[]
   for k,v in candidate.items():
    xyz=labels[k] @ rot.T + trans
    pred=K[:2,2]+xyz[:,:2]/xyz[:,2,None]*np.diag(K)[:2]
    errors.extend(np.linalg.norm(pred-v,axis=1))
   if max(errors)<=2.2:hypotheses.append((float(np.mean(errors)),tag,rot,trans))
  if not hypotheses:continue
  residual,tag,rot,trans=min(hypotheses,key=lambda h:h[0]);point=head.xpos+axes@trans;R=axes@rot
  offset=R.T@(tcp-point)-tcpoffset
  fixed=[k for k in obs if k in surveyed and (100<=k<=120 or 300<=k<315)]
  if len(fixed)>=2:
   world=np.vstack([surveyed[k] for k in fixed]).astype(float);pix=np.vstack([obs[k] for k in fixed]).astype(float)
   ok,rv,tv,inliers=cv2.solvePnPRansac(world,pix,K,None,iterationsCount=80,reprojectionError=2.,confidence=.995,flags=cv2.SOLVEPNP_SQPNP)
   if ok and inliers is not None and len(inliers)>=8:
    ind=inliers[:,0];rv,tv=cv2.solvePnPRefineLM(world[ind],pix[ind],K,None,rv,tv)
    err=np.linalg.norm(cv2.projectPoints(world[ind],rv,tv,K,None)[0].reshape(-1,2)-pix[ind],axis=1)
    if max(err)<2.5:
     opt_to_world=cv2.Rodrigues(rv)[0].T;center=opt_to_world@(trans-tv.ravel());row.update(source_world_m=center.round(5).tolist(),source_rotation=(opt_to_world@rot).round(6).tolist(),rack_ids=fixed,rack_rms_px=round(float(np.sqrt(np.mean(err**2))),3))
  metric_rack=[]
  for landmark in fixed:
   refs=surveyed[landmark]
   pose=alg._surface_pose(obs[landmark],refs,K,frame.depth)
   if pose is not None:
    rot_tag,t_tag=pose
    metric_rack.append((landmark,refs,refs@rot_tag.T+t_tag))
  if len(metric_rack)>=2:
   refs=np.vstack([r for _,r,c in metric_rack]);q=np.vstack([c for _,r,c in metric_rack])
   rc=refs.mean(0);qc=q.mean(0);a,unused,bt=np.linalg.svd((refs-rc).T@(q-qc))
   rackrot=bt.T@np.diag((1,1,np.linalg.det(bt.T@a.T)))@a.T;origin=qc-rackrot@rc
   errors=np.linalg.norm(refs@rackrot.T+origin-q,axis=1)
   if max(errors)<=.008:
    row.update(metric_world_m=(rackrot.T@(trans-origin)).round(6).tolist(),metric_rotation=(rackrot.T@rot).round(6).tolist(),metric_rack_ids=[tag for tag,_,_ in metric_rack])
  row.update(face=tag,reproj_px=round(residual,4),residual_mm=(1000*offset).round(3).tolist(),gap_mm=round(np.linalg.norm(offset)*1000,3))
 return dict(run=slug,source=number,family=family,robot_bus_sha=sha256((f/'robot-bus.npz').read_bytes()).hexdigest(),measurements=out)
s=sample_run(sys.argv[1]);Path('/tmp/r2r-original-optics-'+sys.argv[1]+'.json').write_text(json.dumps(s));print(s['run'],len(s['measurements']),sum('gap_mm' in m for m in s['measurements']))
