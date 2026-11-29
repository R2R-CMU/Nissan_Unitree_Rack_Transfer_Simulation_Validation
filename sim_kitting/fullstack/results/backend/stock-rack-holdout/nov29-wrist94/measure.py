"""Check scene, seed, motor timing, exposures, receipts and physical KPIs for all nine arms."""
import hashlib
import importlib.util
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_replay import camera_frame

study = Path(__file__).resolve().parent
root = Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
spec=json.loads((study/'protocol.json').read_text());mount=json.loads((study/'mount-control.json').read_text())
loader=importlib.util.spec_from_file_location('tag_layout_checks',study.parent/'nov29-tag-layout/verify_layout.py')
layout=importlib.util.module_from_spec(loader);loader.loader.exec_module(layout)

def digest(value):return hashlib.sha256(value).hexdigest()
def read(path):return json.loads(path.read_text())

def measurements(folder):
    score=read(folder/'onboard-score.json');policy=read(folder/'work-order.json');replay=read(folder/'sensor-replay.json')
    assert replay['passed'] and replay['max_command_delta']==0 and score['provenance']['audit_passed']
    bus=np.load(folder/'robot-bus.npz',allow_pickle=False);times=bus['time'];dt=np.diff(times)
    assert np.allclose(dt,.020,rtol=0,atol=.0002)
    model=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    physics=layout.physics_signature(folder/'scene.xml');tag_ids=layout.count(folder/'scene.xml')
    assert len(tag_ids)==94 and not layout.missing_ids() & tag_ids
    wrist=model.body('right_wrist_yaw_link');geom_names={model.geom(i).name for i in range(model.ngeom)}
    mounted='right_wrist_depth_camera_case' in geom_names
    assert mounted==('right_wrist_depth_camera_bracket' in geom_names)
    cam={}
    for name in ('g1_head_rgb','grasp_face_depth'):
        c=model.cam(name)
        cam[name]=dict(body=model.body(c.bodyid[0]).name,position_m=c.pos.tolist(),quaternion=c.quat.tolist(),fovy=float(c.fovy[0]))
    assert cam['grasp_face_depth']['body']=='right_wrist_yaw_link'
    # Count only physically ingested, independently decoded RGB/depth packets. Archive and actuator replay
    # each checked the same exposure hashes. Preserve one separate combined optical digest per camera.
    exposures=read(folder/'sensors/exposures.json');optics={}
    for name in ('head','wrist'):
        rows=[r for r in exposures if r['camera']==name]
        stamps=np.array([r['t'] for r in rows]);bus_stamps=bus[name][bus[name]>=0]
        assert np.array_equal(bus_stamps,stamps)
        if not rows:continue
        stream=hashlib.sha256();interval=np.diff(stamps); shapes=set(); all_stamps={r['t'] for r in exposures if r['camera']=='head'}
        if name=='wrist':assert all(r['t'] in all_stamps for r in rows)
        for r in rows:
            f=camera_frame(folder/'sensors',r);assert f.depth is not None
            assert f.rgb.shape[:2]==f.depth.shape
            shapes.add(f.rgb.shape[:2]);stream.update(bytes.fromhex(r['rgb_sha256'])+bytes.fromhex(r['depth_sha256']))
        optics[name]=dict(exposures=len(rows),shape_hw=sorted(shapes),sha256=stream.hexdigest(),
                          first_s=float(stamps[0]),last_s=float(stamps[-1]),median_interval_s=float(np.median(interval)) if len(interval) else None)
    assert ({'head','wrist'} if score['profile']=='head-wrist-rgbd' else {'head'})==set(optics)
    assert sum(f['exposures'] for f in optics.values())==replay['checked_exposures']
    vision=score['provenance']['vision'];part=score['by_order'][0]
    return dict(run=folder.name,profile=score['profile'],family=part['family'],slots=[part['source'],part['destination']],seed=score['seed'],
                start_sha256=digest(json.dumps(score['initial_pose'],sort_keys=True).encode()),physics=physics,
                tag_ids_sha256=digest(json.dumps(sorted(tag_ids)).encode()),sim_timestep=float(model.opt.timestep),motor_interval_median_s=float(np.median(dt)),
                wrist_link_mass_kg=float(wrist.mass[0]),mounted=mounted,camera_calibration=cam,optics=optics,
                controller_options=policy['options'],gait=policy['gait'],work_order=policy['orders'],qualifier=score['provenance']['audit_status'],
                stop=score['stop'],complete=score['completed_without_help'],drops=score['drops'],interventions=score['operator_interventions'],
                sim_seconds=score['sim_seconds'],success_cycle_s=part['cycle_seconds'] if score['completed_without_help'] else None,
                ground_truth_score=part,part_pose_counts=vision['part_fixes'],accepted_head_fixes=vision['head_tag_fixes'],
                sonic_calls=vision['sonic_tracker_calls'],events=vision['events'],training=score['training_episodes'],hardware=score['hardware'],
                replay=replay)

results=[]
for source,seed in spec['orders']:
    group={}
    for label,cohort,profile in [('head_only',spec['cohort'],spec['arms'][0]),('wrist_disabled',mount['cohort'],spec['arms'][0]),('wrist_enabled',spec['cohort'],spec['arms'][1])]:
        name=f'{cohort}-{seed}-{profile}-s{source:02d}'
        row=measurements(root/name)
        if label=='wrist_enabled':row['wrist_masked_replay']=read(study/(name+'-masked.json'))
        row['condition']=label;group[label]=row
        print(label,name,row['complete'],row['drops'],row['sim_seconds'],flush=True)
    a,b,c=group.values()
    assert not a['mounted'] and b['mounted'] and c['mounted']
    assert a['physics']['contact_geoms']+2==b['physics']['contact_geoms']
    for key in ('slots','family','seed','start_sha256','work_order','controller_options','gait','tag_ids_sha256','sim_timestep'):
        assert a[key]==b[key]==c[key],key
    assert b['physics']==c['physics'] and b['camera_calibration']==c['camera_calibration']
    assert a['camera_calibration']['g1_head_rgb']==b['camera_calibration']['g1_head_rgb']
    assert all(r['replay']['dark_camera_replay']['stop']=='head_localization_unavailable' for r in group.values())
    results.extend(group.values())
(study/'physical-results.json').write_text(json.dumps(results,indent=2)+'\n')
