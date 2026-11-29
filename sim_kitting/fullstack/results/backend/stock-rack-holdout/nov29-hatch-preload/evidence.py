"""Independent scoring of physical contact, retention, and camera-only control."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sys
import mujoco
import numpy as np
from sim_kitting.fullstack import onboard_replay
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection

folder, output = map(Path,sys.argv[1:])
read = lambda f: json.loads(f.read_text())
score = read(folder/'onboard-score.json')
recipe = read(folder/'work-order.json')
assert len(recipe['orders']) == 1 and recipe['orders'][0]['family'] == 'upper_hatch_finisher'
serial = recipe['orders'][0]['serial']
candidate = 'stock-hatch-preload-bq-' in folder.name
onboard_replay.register_nissan_parts()

# Replay the registered controller on exactly the same sensor packets. On a control
# trajectory, changing an output here cannot feed back into its recorded physics.
sensors = folder/'sensors'
exposures = {row['t']:row for row in read(sensors/'exposures.json')}
assert all(row['camera']=='head' and row['depth_sha256'] for row in exposures.values())
with np.load(folder/'robot-bus.npz') as source:
    bus = {k:source[k] for k in source}
assert np.all(bus['wrist']<0) and set(bus['head'][bus['head']>=0])==set(exposures)
cal = mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
assert cal.nq == cal.nu+7 and cal.body(1).name=='pelvis'
p = onboard_replay.InspectionPolicy(cal,tuple(recipe['orders']),recipe['gait'],onboard_replay.HERE/'.sonic-models',recipe['profile'])
enable_top_inspection(p)
enable_hatch_withdrawal(p,enable_source_pinch(p))
bias = p.hatch_preload
original = bias.original
unmodified = []
def read_output(*args):
    out = original(*args)
    unmodified[:] = [out.copy()]
    return out
bias.original = read_output
peak=0.
first=None
changed=Counter()
motors=set()
for i,t in enumerate(bus['time']):
    frames = {'head':onboard_replay.camera_frame(sensors,exposures[bus['head'][i]])} if bus['head'][i]>=0 else {}
    sample = onboard_replay.MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration')))
    command = p.update(sample,frames)
    bare = unmodified[0]
    difference = command-bare
    assert np.all(bus['kp'][i]==p.kp) and np.all(bus['kd'][i]==p.kd)
    assert p.phase==bus['phase'][i] and p.status==bus['status'][i]
    assert np.array_equal(bus['command'][i], command if candidate else bare)
    changed_axis = np.flatnonzero(difference)
    if len(changed_axis):
        names=[cal.actuator(int(k)).name for k in changed_axis]
        motors.update(names)
        assert set(changed_axis)<=set(bias.axes)
        peak=max(float(np.max(abs(difference))),peak)
        changed[p.phase]+=1
        if first is None:
            first=dict(t=float(t),phase=p.phase,axes=names,delta_rad=difference[changed_axis].tolist())
preload=dict(armed_s=bias.armed_t,maximum_extra_rad=peak,changed_axes=sorted(motors),
             biased_ticks_by_phase=dict(changed),first_bias=first,frames=len(exposures),ticks=len(bus['time']))

# The following independent audit is the only consumer of full plant state.
model = mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
data = mujoco.MjData(model)
part = model.body(serial).id
body_name = [model.body(k).name for k in model.geom_bodyid]
geom_name = [model.geom(i).name for i in range(model.ngeom)]
with np.load(folder/'trajectory.npz') as raw:
    phase,time,qpos = (raw[k] for k in ('phase','time','qpos'))
    init = sha256(b''.join(raw[k][0].tobytes() for k in ('qpos','qvel','ctrl'))).hexdigest()
flag_rows=[];by_phase={};positions=[];threshold=.0005
for i,t in enumerate(time):
    data.qpos[:] = qpos[i];mujoco.mj_forward(model,data)
    pos=data.xpos[part].copy()
    positions.append(pos)
    thumb=opposing=rack=floor=False
    for c in data.contact:
        if c.dist>threshold:continue
        a,b=(int(k) for k in c.geom)
        if model.geom_bodyid[a]!=part:a,b=b,a
        if model.geom_bodyid[a]!=part:continue
        other=body_name[b]
        thumb |= other.startswith('right_hand_thumb')
        opposing |= other.startswith(('right_hand_index','right_hand_middle'))
        rack |= other=='source_cart'
        floor |= geom_name[b]=='floor'
    flag_rows.append([thumb,opposing,rack,floor])
flag=np.array(flag_rows)
position=np.array(positions)
opposed=flag[:,0]&flag[:,1]
longitudinal=position[0,0]-position[:,0]
elevation=position[:,2]-position[0,2]
end_extract=np.flatnonzero(phase=='extract')
source_activity=np.isin(phase,['close','lift','extract','inspect_load','carry'])
clear=opposed & (~flag[:,2]) & (longitudinal>=.10) & source_activity
longest=lambda mask: (max((b-a for a,b in zip(np.flatnonzero(np.diff(np.r_[False,mask,False].astype(int))==1),
                                                np.flatnonzero(np.diff(np.r_[False,mask,False].astype(int))==-1))),default=0))
for ph in dict.fromkeys(phase):
    ix=(phase==ph);n=int(ix.sum())
    if ph in {'localize','walk_to_source'}:continue
    by_phase[str(ph)]=dict(ticks=n,opposed=int((ix&opposed).sum()),
                           longest_continuous_opposed_s=.02*longest(ix&opposed),thumb=int((ix&flag[:,0]).sum()),
                           other_digit=int((ix&flag[:,1]).sum()),source_contacts=int((ix&flag[:,2]).sum()))
last25 = end_extract[-25:] if len(end_extract) else np.array([],int)
def first_time(mask):
    ix=np.flatnonzero(mask)
    return round(float(time[ix[0]]),3) if len(ix) else None
physical=dict(by_phase=by_phase,independently_opposed_free_of_source_first_s=first_time(clear),
              longest_opposed_free_of_source_and_100mm_out_s=round(.02*longest(clear),3),
              maximum_retraction_with_opposed_grip_mm=round(1000*float(max(longitudinal[opposed],default=0)),1),
              last_half_second_of_withdrawal_opposed=int(opposed[last25].sum()),last_half_second_of_withdrawal_samples=len(last25),
              peak_height_relative_to_source_mm=round(1000*float(max(elevation)),1),first_floor_s=first_time(flag[:,3]))
output.write_text(json.dumps(dict(run=folder.name,initial_state_sha256=init,physics_contact_scoring=physical,
                                 sensor_replay=preload),indent=2)+'\n')
