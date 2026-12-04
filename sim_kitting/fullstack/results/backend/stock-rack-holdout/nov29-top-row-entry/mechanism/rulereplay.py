"""Offline validation of a release-confirmation rule (CPU replay; diagnostic, never fed back to a run).

For one recorded run of a cohort tree, replay the controller, collect every release measurement the existing
check accepted per exposure (within 45 mm / 20 deg of the expected pose and clear of the hand), and evaluate
candidate at-rest rules on that sequence. Prints one JSON line: scorer outcome, existing decision, candidate decisions.
"""
import sys,json
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack import onboard_replay as R
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
folder=Path(sys.argv[1]); register_nissan_parts(); recipe=json.loads((folder/'work-order.json').read_text()); o=recipe['options']
model=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
p=InspectionPolicy(model,tuple(recipe['orders']),recipe['gait'],HERE/'.sonic-models',recipe['profile'])
if o.get('low_top_entry'):
    from sim_kitting.fullstack.onboard_top_entry import enable_low_top_entry; enable_low_top_entry(p)
for k in ('clear_view_withdrawal','rack_relative_release','stand_to_manipulate','close_release_check'): setattr(p,k,bool(o.get(k)))
from sim_kitting.fullstack.onboard_whole_body import enable_whole_body_reach; reach=enable_whole_body_reach(p)
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection; top=enable_top_inspection(p)
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
enable_hatch_withdrawal(p,enable_source_pinch(p))
from sim_kitting.fullstack.onboard_gaze import enable_held_load_gaze; enable_held_load_gaze(p); reach.watch_output()
image_dir=folder/'sensors'; exposures={(r['camera'],r['t']):r for r in json.loads((image_dir/'exposures.json').read_text())}
bus=dict(np.load(folder/'robot-bus.npz')); score=json.loads((folder/'onboard-score.json').read_text()); s=score['by_order'][0]
inner=p._release_observation; seq=[]
def obs():
    n=len(p.release_samples); out=inner()
    if out is True: seq.append((p.clock,p.release_samples[-1].copy(),p.phase))
    elif out is False: seq.append((p.clock,None,p.phase))
    return out
p._release_observation=obs
for i,t in enumerate(bus['time']):
    frames={k:R.camera_frame(image_dir,exposures[k,bus[k][i]]) for k in ('head','wrist') if bus[k][i]>=0}
    cmd=p.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),frames)
    assert np.max(np.abs(cmd-bus['command'][i]))<1e-7
def rule(n,span,spread,phases=('verify_placement',)):
    run=[]
    for t,x,ph in seq:
        if x is None: run=[]; continue
        run.append((t,x,ph))
        w=run[-n:]
        if len(w)==n and w[-1][2] in phases and w[-1][0]-w[0][0]>=span:
            pts=np.array([a[1] for a in w]); med=np.median(pts,0)
            if np.max(np.linalg.norm(pts-med,axis=1))<=spread: return round(float(w[-1][0]),2)
    return None
good=[x for x in seq if x[1] is not None]
print(json.dumps(dict(run=folder.name,family=s['family'],destination=s['destination'],scorer_seated=bool(s['accepted']),drop=bool(s['drop']),stop=s['stop'],
    position_error_mm=s.get('position_error_mm'),angular_error_deg=s.get('angular_error_deg'),existing_confirmed=bool(s['accepted'] and not s['operator_intervention']) or s['stop'] in ('placed','released_part_seen_in_requested_pocket'),
    in_tolerance_samples=len(good),rejected_samples=len(seq)-len(good),top_row_hatch=bool(top.active()),
    rules={f'{n}x{span}s<{int(1000*sp)}mm':rule(n,span,sp) for n,span,sp in ((8,1.0,.012),(8,1.0,.015),(8,1.0,.020),(12,1.5,.015),(6,.7,.012),(8,1.0,.030))})))
