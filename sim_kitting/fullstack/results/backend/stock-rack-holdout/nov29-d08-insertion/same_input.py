"""Replay original input until timing, commands or clearance decision first diverge."""
import json
from pathlib import Path
import sys
import mujoco
import numpy as np
from sim_kitting.fullstack.onboard_replay import InspectionPolicy, HERE, camera_frame, MotorSample
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
from sim_kitting.fullstack.nissan_parts import register_nissan_parts

def observe(folder):
    register_nissan_parts()
    model=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
    recipe=json.loads((folder/'work-order.json').read_text())
    assert recipe['options']['inspection_recovery'] and recipe['options']['top_receiver_recess']
    policy=InspectionPolicy(model,tuple(recipe['orders']),recipe['gait'],HERE/'.sonic-models',recipe['profile'])
    enable_top_inspection(policy)
    enable_hatch_withdrawal(policy,enable_source_pinch(policy))
    root=folder/'sensors'
    images={(r['camera'],r['t']):r for r in json.loads((root/'exposures.json').read_text())}
    with np.load(folder/'robot-bus.npz') as archive:
        bus={key:archive[key] for key in archive}
    first_difference=None
    first_hold=None
    inserted=None
    maximum_preinsert=0.
    exposure_count=0
    for i,t in enumerate(bus['time']):
        frames={}
        if bus['head'][i]>=0:
            frames['head']=camera_frame(root,images['head',bus['head'][i]])
            exposure_count+=1
        packet=MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration')))
        phase=policy.phase
        if phase=='insert' and inserted is None:inserted=round(float(t),3)
        n=len(policy.events)
        result=policy.update(packet,frames)
        diff=float(np.max(np.abs(result-bus['command'][i])))
        if inserted is None:maximum_preinsert=max(maximum_preinsert,diff)
        if first_difference is None and (diff>1e-7 or policy.phase!=bus['phase'][i]):
            first_difference={'t':round(float(t),3),'phase':phase,'command_delta':diff,'orig_next_phase':str(bus['phase'][i]),'new_next_phase':policy.phase}
        event=next((v for v in policy.events[n:] if v.get('event')=='hold_forward_to_center_part'),None)
        if event is not None:
            first_hold=event
            break
        if phase=='insert' and policy.phase!='insert':break
    return {'original':folder.name,'first_insert_tick_s':inserted,'max_preinsertion_motor_command_delta':maximum_preinsert,
            'first_command_or_phase_difference':first_difference,'first_hold_on_identical_original_measurements':first_hold,
            'head_frames_checked':exposure_count,
            'scope':'Open-loop diagnostic. After first motor divergence only raw original measurements are replayed; later poses and outcomes are not predicted.'}

if __name__=='__main__':
    folder,dest=map(Path,sys.argv[1:]);out=observe(folder)
    dest.write_text(json.dumps(out,indent=2)+'\n')
    print(out,flush=True)
