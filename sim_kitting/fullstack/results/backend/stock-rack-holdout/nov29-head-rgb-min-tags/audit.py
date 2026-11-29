"""Audit stored physics and original sensor pixels after the controller exits."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sys
import cv2
import numpy as np
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners
from sim_kitting.fullstack.navigation import TAG_FAMILY
study=Path(__file__).resolve().parent
sys.path.insert(0,str(study.parent/'nov29-tag-layout'))
from verify_layout import category,count,physics_signature
read=lambda path: json.loads(path.read_text())

def measure(folder):
    score=read(folder/'onboard-score.json'); rep=read(folder/'sensor-replay.json'); r=score['by_order'][0]; v=score['provenance']['vision']
    assert score['provenance']['audit_passed'] and rep['passed'] and rep['max_command_delta']==0
    assert set(rep['replay_inputs'])=={'robot calibration','work order','joint encoders','gyro','accelerometer','timestamped camera frames'}
    assert score['profile']=='head-rgb' and v['gait']=='sonic-aisle'; assert all(x==0 for x in score['training_episodes'].values())
    ids=count(folder/'scene.xml'); p=physics_signature(folder/'scene.xml'); p['contact_geoms']=int(p['contact_geoms'])
    with np.load(folder/'trajectory.npz') as traj:
        start=sha256(b''.join(traj[n][0].tobytes() for n in ['qpos','qvel','ctrl'])).hexdigest()
    exposures=read(folder/'sensors/exposures.json');assert rep['checked_exposures']==len(exposures)
    assert not list((folder/'sensors').glob('*depth*')) and not list((folder/'sensors').glob('*wrist*'))
    detector=cv2.aruco.ArucoDetector(TAG_FAMILY,cv2.aruco.DetectorParameters())
    assert np.array_equal(TAG_FAMILY.bytesList,cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11).bytesList)
    detections=Counter();floor_frames=0;first=None;examples=[]
    for ex in exposures:
        assert ex['camera']=='head' and 'depth' not in ex
        rgb=cv2.cvtColor(cv2.imread(str(folder/'sensors'/ex['rgb'])),cv2.COLOR_BGR2RGB)
        assert sha256(rgb.tobytes()).hexdigest()==ex['rgb_sha256']
        corners,found,_=detector.detectMarkers(cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY))
        seen=set(map(int,found.flatten())) if found is not None else set();detections.update(seen)
        floor=seen & {118,119,120,121}
        if floor:
            floor_frames+=1
            if first is None:first={'t':ex['t'],'frames':ex['rgb'],'ids':sorted(floor)}
            examples.append({'t':ex['t'],'frame':ex['rgb'],'ids':sorted(floor),'largest_area_px2':max(cv2.contourArea(c.astype(np.float32)) for c,num in zip(corners,found.flatten()) if int(num) in floor)})
    part_init=r['initial_pose']
    return dict(run=folder.name,score=r,completed=int(score['completed_without_help']),drops=score['drops'],interventions=score['operator_interventions'],elapsed_s=score['sim_seconds'],real_time_factor=score['real_time_factor'],active_wall_s=score['wall_seconds'],cycle_if_unaided_s=r['cycle_seconds'] if score['completed_without_help'] else None,stop=score['stop'],seed=score['seed'],part_initial_pose=part_init,initial_pose=score['initial_pose'],initial_state_hash=start,physical=p,ids=sorted(ids),categories=dict(Counter(map(category,ids))),code_hashes=score['provenance']['code_sha256'],policy_options=score['provenance']['policy_options'],vision_proprioception=v['proprioception'],tag_fixes=v['head_tag_fixes'],part_fixes=v['part_fixes'],gait=v['gait'],floor_seen_exposures=floor_frames,first_floor_exposure=first,largest_floor_exposure=max(examples,key=lambda e:e['largest_area_px2']) if examples else None,detected_ids=dict(detections),head_rgb_count=len(exposures),depth_frames=0,wrist_frames=0,replay=rep,hardware=score['hardware'],training=score['training_episodes'],trajectory_sha256=score['provenance']['trajectory_sha256'])

if __name__ == "__main__":
    a,b,out=map(Path,sys.argv[1:4]);control,candidate=measure(a),measure(b)
    for key in ('seed','initial_pose','part_initial_pose','initial_state_hash','physical','policy_options','vision_proprioception','training','gait'):assert control[key]==candidate[key],key
    changed=[key for key in control['code_hashes'] if control['code_hashes'][key]!=candidate['code_hashes'].get(key)]
    assert len(changed)==1 and changed[0].endswith('onboard_vision.py'), changed
    base,cut=map(lambda row:set(row['ids']),(control,candidate))
    if len(sys.argv)==5:
        design=read(Path(sys.argv[4])); assert base==set(design['installed_ids']) and cut==set(design['kept_ids'])
        removed=set(design['removed_ids'])
    else:
        removed={118,119,120,121}; assert len(base)==49 and len(cut)==45
    assert base-cut==removed and cut==set(surveyed_tag_corners())
    assert candidate['floor_seen_exposures']==0
    out.write_text(json.dumps({'control':control,'candidate':candidate,'only_changed_source':changed,'removed_physical_and_surveyed_ids':sorted(removed),'candidate_survey_map':sorted(surveyed_tag_corners())},indent=2,allow_nan=False,default=int)+'\n')
    print('Verified matched source order, contacts, physical tag IDs, recorded head RGB and exact bus replay:',a.name,control['stop'],b.name,candidate['stop'],flush=True)
