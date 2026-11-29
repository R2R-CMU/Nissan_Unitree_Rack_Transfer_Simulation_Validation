"""Read the physical and camera checks independently for the two viewpoints."""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

study=Path(__file__).resolve().parent
source=Path(sys.argv[1])
model=mujoco.MjModel.from_xml_path(str(source/'scene.xml'))
velocity_index=model.joint('part_09_free').dofadr.item()
load=lambda p:json.loads(p.read_text())
recorded=load(study.parent/'recorded-visibility.json')
vantages=load(study.parent/'vantage-screen.json')
reference=load(study.parents[1]/'comparison.json')
settled=next(r['t'] for r in recorded if r['t']>=74.0858)
post_settle=[r for r in recorded if r['t']>=settled]
pairs={}
for branch in ('stationary','look_and_withdraw'):
    root=study/branch
    r=load(root/'result.json')
    replay=load(root/'branch-replay.json')
    obs=r['guard']
    assert replay['passed'] and replay['max_motor_difference']==0
    with np.load(root/'trajectory.npz') as tr:
        qv=tr['qvel'][:,velocity_index:velocity_index+6]
        linear=np.linalg.norm(qv[:,:3],axis=1)
        angular=np.linalg.norm(qv[:,3:],axis=1)
        # Re-evaluate world-Z tilt against the existing scorer in addition to angle error.
        data=mujoco.MjData(model);body=model.body('part_09').id
        stable=[]
        for ix,c in enumerate(r['trace'][1:]):
            data.qpos[:]=tr['qpos'][ix];mujoco.mj_kinematics(model,data)
            tilt=abs(np.degrees(np.arcsin(np.clip(data.xmat[body].reshape(3,3)[2,2],-1,1))))
            stable.append(c['support'] and not c['hand'] and c['to_seat_mm']<50 and c['orientation_error_deg']<=20 and
                          tilt<=15 and linear[ix]<.025 and angular[ix]<.15)
        stable=np.array(stable)
        if stable[-1]:
            begin=int(np.flatnonzero(~stable)[-1]+1) if not stable.all() else 0
            duration=round(float(tr['time'][-1]-tr['time'][begin]),3)
        else:duration=0.
    matches=[x for x in obs if x['serial_pose']]
    near=[x for x in matches if x['position_error_mm']<45 and x['orientation_error_deg']<=20]
    clear=[x for x in near if x['hand_clearance_mm']>130]
    pairs[branch]=dict(end=r['end_phase'],verified=r['accepted'],source_state_sha256=r['initial_state_sha256'],
                       cutoff_s=r['checkpoint_time_s'],initial=r['trace'][0],final=r['trace'][-1],exposures=len(obs),
                       valid_rack_fits=sum(x['rack'] for x in obs),valid_serial_and_rack=len(matches),
                       within_pose_tolerance=len(near),with_hand_clear=len(clear),accepting_exposures=[x for x in obs if x['verified']],
                       final_physically_seated=bool(stable[-1]),end_dwell_s=duration,drop_s=r['first_drop_s'],
                       hands_opened=r['any_open'],fresh_replay=replay,
                       three_accepted_poses=obs[-3:] if r['accepted'] else None)
assert pairs['stationary']['source_state_sha256']==pairs['look_and_withdraw']['source_state_sha256']
res=dict(original_postsettle_head_frames=post_settle,screened=len(vantages),
         usable_static_views=sum(x.get('error_mm',100)<45 and x.get('angle_error_deg',180)<=20 and x['physical_hand_gap_mm']>130 for x in vantages),
         restored=pairs)
(study/'comparison.json').write_text(json.dumps(res,indent=2)+'\n')
rows=[]
for b,name in [('stationary','Stationary inspection'),('look_and_withdraw','Retract the hand and aim the head')]:
    x=pairs[b]
    rows.append(f"| {name} | {x['valid_serial_and_rack']}/{x['exposures']} | {x['with_hand_clear']} | {'Yes' if x['verified'] else 'No'} | {'Yes' if x['final_physically_seated'] else 'No'} | {x['final']['to_seat_mm']:.1f} mm |")
end=pairs['look_and_withdraw']
body=['# Can the head camera confirm the hatch is seated?','',
      f"The last {len(post_settle)} original head images after the part settled showed no readable hatch serial. The physical hand was only {min(r['scored_hand_distance_mm'] for r in post_settle):.0f}–{max(r['scored_hand_distance_mm'] for r in post_settle):.0f} mm from the part. The existing acceptance check requires 130 mm of clearance.",
      '',f"Both continuations restored the same robot and 15 free parts at {end['cutoff_s']:.3f} s. They reconstructed the controller with {end['fresh_replay']['prefix_ticks']:,} original motor packets and {end['fresh_replay']['guard_ticks']} packets from the guarded lowering sequence. One kept the previous pose commands. The other pulled its closed hand back and turned the torso to aim the physical head camera.",'',
      '| Restored branch | Head images with both rack and serial pose | Frames also meeting pose and hand clearance | Robot confirmed | Scorer found it seated | Final position error |',
      '|---|---:|---:|---|---|---:|']+rows+['',
      'To confirm delivery the head camera must read the requested serial against the surveyed rack. Three consecutive positions must be within 45 mm of the seat, within 20° of the intended angle and at least 130 mm from the gripper. Consecutive measured positions must differ by less than 6 mm.']
motion=load(study/'measured-motion.json')
for branch, label in (('stationary','Hold'),('look_and_withdraw','Active reposition')):
    obs=pairs[branch]
    if obs['verified']:
        poses=obs['three_accepted_poses']
        errors=', '.join(f"{v['position_error_mm']:.1f} mm" for v in poses)
        body+=['',f"{label} confirmed delivery at {poses[-1]['t']:.3f} s. The three head-camera position errors were {errors}. Hand clearance in those images ranged from {min(v['hand_clearance_mm'] for v in poses):.1f} to {max(v['hand_clearance_mm'] for v in poses):.1f} mm."]
    m=motion[branch]
    body+=['',f"{label} moved the head {m['head_translation_mm']:.1f} mm and rotated it {m['head_rotation_deg']:.1f}°. The pelvis travelled up to {m['largest_pelvis_travel_xy_mm']:.1f} mm horizontally. The hand-to-part gap grew from {m['initial_hand_to_part_mm']:.1f} to {m['final_hand_to_part_mm']:.1f} mm. The hatch shifted at most {m['largest_part_travel_mm']:.1f} mm."]
shadow=load(study/'stationary-corrected-observations.json')
moving_shadow=load(study/'look_and_withdraw-corrected-observations.json')
body+=['',f"The first software version recorded metric depth from the head camera but dropped it before the custom inspection step. Replaying those same head frames with routing corrected yielded {sum(x['serial_pose'] for x in shadow)}/{len(shadow)} usable rack-and-serial poses during hold and {sum(x['serial_pose'] for x in moving_shadow)}/{len(moving_shadow)} during the active reposition. The table above reports fresh physical continuations with depth routing enabled. The hold issued no new camera-aim command. The moving robot's balance controller still shifted the head and hand during both continuations."]
body+=['', 'A component result begins with the hatch already resting in D09. The preceding full shipment dropped that hatch. These inspection continuations are excluded from shipment success rates.',
       '', '[Recorded frames](../recorded-visibility.json) · [Predeclared comparison](protocol.json) · [All physics and sensor checks](comparison.json)']
(study/'README.md').write_text('\n'.join(body)+'\n')
