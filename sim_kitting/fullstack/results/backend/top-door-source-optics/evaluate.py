"""Score the already computed camera-only decisions against archived free-body poses."""
import json, sys
from pathlib import Path
import numpy as np,mujoco
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
register_nissan_parts()
root=Path('sim_kitting/fullstack/results/onboard')
def deg(a,b):return float(np.rad2deg(np.arccos(np.clip((np.trace(a.T@b)-1)/2,-1,1))))
mode=sys.argv[1] if len(sys.argv)>1 else "pnp"
out=[]
for f in sorted(Path('/tmp').glob('r2r-original-optics-*.json')):
 d=json.loads(f.read_text());p=root/d['run'];score=json.loads((p/'onboard-score.json').read_text());order=score['by_order'][0]
 # Detector has already processed and saved every frame without access to these trajectories.
 robot=mujoco.MjModel.from_xml_path(str(p/'scene.xml'));data=mujoco.MjData(robot);trace=np.load(p/'trajectory.npz')
 object_id=robot.body('part_%02d'%d['source']).id;measures=d['measurements'];fits=[r for r in measures if 'source_world_m'in r]
 if mode=="pnp-three":
  fits=[r for r in fits if len(r["rack_ids"])>=3]
 if mode=="depth":
  fits=[dict(r,source_world_m=r['metric_world_m'],source_rotation=r['metric_rotation'],rack_ids=r['metric_rack_ids']) for r in measures if 'metric_world_m' in r]
 initial=[r for r in fits if r['phase']=='walk_to_source' and r['t']<5][:10]
 if len(initial)<3:continue
 poses=np.array([r['source_world_m'] for r in initial]);centre=np.median(poses,axis=0);R0=np.array(initial[len(initial)//2]['source_rotation'])
 retry_t=next((r['t'] for r in measures if r['phase']=='retry_open'),None)
 eligible=[r for r in fits if retry_t is not None and r['t']>retry_t and r['phase'] in ('retry_backout','walk_to_source')]
 groups=[];span=[];decision=None;ground=None
 for r in eligible:
  w=np.asarray(r['source_world_m']);R=np.asarray(r['source_rotation']);pos=np.linalg.norm(w-centre);turn=deg(R0,R)
  if span and (r['t']-span[-1]['t']>.25 or np.linalg.norm(w-np.array(span[-1]['source_world_m']))>.010 or deg(R,np.array(span[-1]['source_rotation']))>6):span=[]
  if pos>.03 and turn>25:
   span.append(r)
   if len(span)==3 and decision is None:
    decision=dict(t=r['t'],phase=r['phase'],displacement_mm=round(1000*pos,2),rotation_change_deg=round(turn,2),absolute_tilt_deg=round(float(np.degrees(np.arccos(np.clip(R[2,2],-1,1)))),2),delta_xyz_mm=(1000*(w-centre)).round(2).tolist(),tag_ids=r['matching_ids'],fixed_tags=r['rack_ids'])
    # Independent ground truth only, no control or adjustment.
    i=np.argmin(abs(trace['time']-r['t']));data.qpos[:]=trace['qpos'][i];mujoco.mj_kinematics(robot,data)
    actual=data.xpos[object_id].copy();actual_R=data.xmat[object_id].reshape(3,3).copy()
    ground=dict(position_error_mm=round(float(1000*np.linalg.norm(w-actual)),2),orientation_error_deg=round(deg(R,actual_R),2))
  else:span=[]
 first_retry_phases=sorted(set(r['phase'] for r in measures))
 reachclose=[r for r in measures if r['phase'] in ('reach','close')]
 out.append(dict(run=d['run'],source=order['source'],destination=order['destination'],family=order['family'],robot_bus_sha256=d['robot_bus_sha'],first_attempt_time=None if not retry_t else round(retry_t,3),
    process_seconds=order['cycle_seconds'],stop=order['stop'],physical_drop=order['drop'],physical_place=order['accepted'],requested_help=order['operator_intervention'],
    reach_and_close_exposures=len(reachclose),preclose_readable=sum(bool(r['matching_ids']) for r in reachclose),preclose_metric=sum('gap_mm'in r for r in reachclose),
    valid_post_retry_fits=len(eligible),retarget_decision=decision,evaluation=ground,
    score_path_seconds_before_original_end=round(order['cycle_seconds']-decision['t'],3) if decision else None))
print(json.dumps(out,indent=2))
