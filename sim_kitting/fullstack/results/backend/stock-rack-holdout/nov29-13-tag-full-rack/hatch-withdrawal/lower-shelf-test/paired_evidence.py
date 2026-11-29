"""Verify physical pairing and original sensor provenance; replay the intervention on identical baseline packets."""
from pathlib import Path
import sys,json
from collections import Counter
import numpy as np
import mujoco
from sim_kitting.fullstack import onboard_replay as rp
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
from sim_kitting.fullstack.onboard_control import RackJob
p=Path(__file__).resolve().parent
stock=p.parents[2]
sys.path.insert(0,str(stock/'nov29-head-rgb-min-tags'))
from audit import measure

def interventions(run,matched):
    read=lambda x:json.loads(x.read_text())
    recipe=read(run/'work-order.json');rp.register_nissan_parts()
    m=mujoco.MjModel.from_xml_path(str(run/'robot-calibration.xml'))
    policy=rp.InspectionPolicy(m,tuple(recipe['orders']),recipe['gait'],rp.HERE/'.sonic-models',recipe['profile'])
    assert recipe['options']['top_receiver_recess'] and m.nq==m.nu+7 and m.body(1).name=='pelvis'
    enable_top_inspection(policy);enable_hatch_withdrawal(policy,enable_source_pinch(policy))
    orig=policy._move_hand
    z_values=[];touched=Counter()
    def monitor(target,duration):
        a=orig(target,duration);b=RackJob._move_hand(policy,target,duration)
        delta=a-b
        assert np.all(delta[:2]==0) and -.000000001<=delta[2]<=.010000001
        if delta[2]>1e-9:
            assert policy.phase=='extract';touched[policy.phase]+=1
            z_values.append(float(delta[2]))
        return a
    policy._move_hand=monitor
    exposures={r['t']:r for r in read(run/'sensors'/'exposures.json')}
    first=None;peak=0.;arm_changes=0
    with np.load(run/'robot-bus.npz') as src:bus={k:src[k] for k in src}
    for i,t in enumerate(bus['time']):
        sample=rp.MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration')))
        frames={} if bus['head'][i]<0 else {'head':rp.camera_frame(run/'sensors',exposures[bus['head'][i]])}
        assert bus['wrist'][i]<0
        cmd=policy.update(sample,frames)
        diff=np.max(abs(bus['command'][i]-cmd))
        if diff>1e-8:
            if first is None:first={'s':round(float(t),3),'phase':policy.phase}
            if policy.phase=='extract':arm_changes+=1
            peak=max(peak,float(diff))
        if matched:assert np.array_equal(cmd,bus['command'][i])
    assert max(z_values)>.009999
    if not matched:assert first and first['phase']=='extract'
    return dict(run=run.name,using_candidate_on_own_bus=matched,first_motor_change_vs_recording=first,max_motor_delta_rad=round(peak,6),
              peak_change_to_cartesian_setpoint_mm=round(max(z_values)*1000,4),changed_goal_calls=dict(touched),different_extraction_motor_packets=arm_changes)
if __name__=='__main__':
    control,candidate,out=map(Path,sys.argv[1:])
    a,b=map(measure,(control,candidate))
    for k in ('initial_state_hash','seed','part_initial_pose','initial_pose','physical','ids','policy_options','vision_proprioception','training','gait'):
        assert a[k]==b[k],k
    changed=[k for k in a['code_hashes'] if a['code_hashes'][k]!=b['code_hashes'].get(k)]
    assert changed==['onboard_control.py'] and len(a['ids'])==49
    assert all(row['replay']['dark_camera_replay']['tag_fixes']==0 for row in (a,b))
    effect=[interventions(control,False),interventions(candidate,True)]
    out.write_text(json.dumps(dict(control=a,candidate=b,only_changed_source=changed,intervention_replays=effect),indent=2,allow_nan=False,default=int)+'\n')
