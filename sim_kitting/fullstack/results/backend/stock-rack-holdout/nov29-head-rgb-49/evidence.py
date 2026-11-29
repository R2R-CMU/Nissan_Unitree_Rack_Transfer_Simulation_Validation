"""Audit frozen code, physical state, received images, terminal physics, replay, and clip duration."""
from collections import Counter
from pathlib import Path
from hashlib import sha256
import json,sys
import cv2
import numpy as np
import mujoco

reference=Path(__file__).resolve().parent
study=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else reference
sys.path.insert(0,str(reference.parent/'nov29-tag-layout'))
sys.path.insert(0,str(reference.parents[3]))
from verify_layout import count,physics_signature
from onboard_drop_audit import first_drop
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.navigation import TAG_FAMILY

read=lambda p:json.loads(p.read_text())
plan=read(study/'protocol.json')
allowed={'policy-head','wide','robot','head','eye','grip','source','destination'}
calibration=read(HERE/'results/onboard-audit.json')
pairs=[]
for order in plan['cases']:
    item=dict(order)
    arms=[]
    for profile,key in [(plan['original_profile'],'rgbd'),(plan['candidate_profile'],'rgb')]:
        run=f"{plan['cohort']}-{order['seed']}-{profile}-s{order['source']:02d}"
        folder=HERE/'results/onboard'/run
        if not (folder/'sensor-replay.json').is_file():break
        s=read(folder/'onboard-score.json');v=s['provenance']['vision'];replay=read(folder/'sensor-replay.json')
        assert replay['passed'] and replay['max_command_delta']==0 and replay['robot_bus_sha256']==s['provenance']['robot_bus_sha256']
        assert s['provenance']['code_sha256']==calibration['source_hashes'] and s['provenance']['audit_passed'] and s['provenance']['physics_resets']==0
        assert s['seed']==order['seed'] and s['cohort']==plan['cohort'] and s['profile']==profile
        assert set(v['camera_captures'])=={'head'} and v['gait']=='sonic-aisle'
        with np.load(folder/'robot-bus.npz') as bus:
            ticks=bus['time'].copy(); head=bus['head'];new=head[head>=0];assert np.all(bus['wrist']<0)
            assert len(ticks)==replay['ticks'] and (np.diff(ticks)>0).all()
        pictures=read(folder/'sensors/exposures.json')
        assert len(pictures)==len(new)==v['camera_captures']['head']==replay['checked_exposures']
        assert [p['t'] for p in pictures]==new.tolist() and all(p['camera']=='head' for p in pictures)
        depths=sum('depth' in p or 'depth_sha256' in p for p in pictures)
        depth_files=sum(1 for p in (folder/'sensors').glob('*depth*'))
        assert depths==depth_files==(0 if key=='rgb' else len(pictures))
        r=s['by_order'][0]
        assert (r['source'],r['destination'],r['family'])==(order['source'],order['destination'],order['family'])
        assert all(v==0 for v in s['training_episodes'].values())
        xml=folder/'scene.xml'
        physical=physics_signature(xml);physical['contact_geoms']=int(physical['contact_geoms'])
        tags=count(xml);assert len(tags)==49 and not any(400<=id<=474 for id in tags)
        tag_locations={"source_rack":sum(i in range(100,118) or i in range(300,315) for i in tags),
                       "destination_rack":sum(i in range(190,208) or i in range(330,345) for i in tags),
                       "floor":len(tags & {118,119,120,121}),"wall":int(30 in tags),"parts":0}
        assert tag_locations=={"source_rack":22,"destination_rack":22,"floor":4,"wall":1,"parts":0}
        assert np.array_equal(TAG_FAMILY.bytesList,cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11).bytesList)
        drop=None
        with np.load(folder/'trajectory.npz') as raw:
            trace={k:raw[k].copy() for k in ('time','qpos','phase','order_index')}
            init=sha256(raw['qpos'][0].tobytes()+raw['qvel'][0].tobytes()+raw['ctrl'][0].tobytes()).hexdigest()
        assert np.max(np.abs(trace['time']-ticks))<1e-5
        if r['drop']:drop=first_drop(mujoco.MjModel.from_xml_path(str(xml)),trace,0,order['source']);assert drop is not None
        receipts=[study/(run+'-playback.json'),reference/(run+'-playback.json'),
                  reference.parent/'nov29-no-part-tags/all-cells'/(run+'-playback.json'),
                  reference.parent/'nov29-no-part-tags'/(run+'-views.json')]
        name=next((p for p in receipts if p.is_file()),receipts[0])
        cameras=0
        if name.exists():
            receipt=read(name);views=receipt['views'];assert set(views)==allowed and receipt['trajectory_sha256']==s['provenance']['trajectory_sha256']
            movies=read(folder/'recordings-final/film-views.json')['views']
            fingerprints={**movies,'policy-head':read(folder/'policy-head.json')}
            assert all(x['http']==206 and x['near_end_frame_decoded'] and abs(x['duration_s']-ticks[-1])<.043
                       and x['sha256']==fingerprints[k]['sha256'] for k,x in views.items())
            cameras=len(views)
        item[key]=dict(run=run,profile=profile,success=bool(s['completed_without_help']),drop=r['drop'],help=r['operator_intervention'],
                       stop=s['stop'],elapsed_s=s['sim_seconds'],cycle_s=r['cycle_seconds'],active_wall_s=s['wall_seconds'],real_time_factor=s['real_time_factor'],
                       physics_wall_s=s['physics_wall_seconds'],policy_wall_s=s['policy_wall_seconds'],training=s['training_episodes'],
                       hardware=s['hardware'],sensor_fixes=v['part_fixes'],head_rgb_frames=len(pictures),head_depth_frames=depths,
                       head_depth_files=depth_files,wrist_frames=0,motor_replay_ticks=len(ticks),replay_max_command_delta=float(replay['max_command_delta']),
                       robot_bus_sha256=replay['robot_bus_sha256'],drop_evidence=drop,verified_camera_views=cameras,
                       recorded_pose_mm=r['position_error_mm'],recorded_pose_deg=r['angular_error_deg'],
                       physically_released=r['physically_released'],in_assigned_pocket=r['in_assigned_pocket'],physically_accepted=r['accepted'],
                       from_zero_to_s=[float(ticks[0]),round(float(ticks[-1]),4)],
                       control_period_median_ms=round(float(np.median(np.diff(ticks)))*1000,3),
                       phases={str(x):round(float(trace['time'][np.flatnonzero(trace['phase']==x)[0]]),3) for x in dict.fromkeys(trace['phase'])},
                       recording_url='/history?run='+run+'&camera=policy-head')
        arms.append((physical,sorted(tags),s['initial_pose'],r['initial_pose'],init,s['provenance']['policy_options'],
                     s['provenance']['code_sha256'],v['proprioception']))
    if len(arms)==2:
        assert arms[0]==arms[1]
        item['physical']=arms[0][0];item['printed_fixed_tags']=len(arms[0][1]);item['printed_part_tags']=0;item['initial_state_sha256']=arms[0][4]
        item['frozen_code_signature_sha256']=sha256(json.dumps(arms[0][6],sort_keys=True).encode()).hexdigest()
        pairs.append(item)
out={'planned':len(plan['cases']),'scored_pairs':len(pairs),'pairs':pairs,
     'fully_verified_pairs':sum(all(p[k]['verified_camera_views']==8 for k in ('rgbd','rgb')) for p in pairs)}
if pairs:
    out["sensors"]={"camera_units":1,"mount":"G1 torso-mounted head camera","profiles":["head-rgbd","head-rgb"],
                    "other_inputs":["joint encoders","pelvis gyro and accelerometer"],"marker_family":"AprilTag 36h11",
                    "installed_tags":tag_locations,"workpiece_visual_cues":"Four pickup-face dots, three raised inspection balls and side paint."}
(study/'results.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
print('scored pairs',len(pairs),'all videos',out['fully_verified_pairs'])
