"""Score actual support separately from a verified completion or an opening command."""
import json
from pathlib import Path
import sys
import mujoco
import numpy as np

study=Path(__file__).resolve().parent
source=Path(sys.argv[1])
m=mujoco.MjModel.from_xml_path(str(source/'scene.xml'))
adr=m.joint('part_09_free').dofadr.item()
load=lambda f:json.loads(f.read_text())
summary={}
receipts={}
for mode in ('original','support_check'):
    sub=study/mode
    result=load(sub/'result.json')
    receipt=load(sub/'branch-replay.json')
    assert receipt['passed'] and receipt['max_motor_difference']==0
    receipts[mode]=receipt
    records=result['trace'][1:]
    with np.load(sub/'trajectory.npz') as tr:
        linear=np.linalg.norm(tr['qvel'][:,adr:adr+3],axis=1)
        angular=np.linalg.norm(tr['qvel'][:,adr+3:adr+6],axis=1)
        supported=np.array([r['support'] and not r['hand'] and r['to_seat_mm']<50 and r['orientation_error_deg']<15 for r in records])
        stable=supported&(linear<.025)&(angular<.15)
        start=int(np.flatnonzero(~stable)[-1])+1 if not stable.all() else 0
        stable_s=float(tr['time'][-1]-tr['time'][start]) if stable[-1] else 0.
        end_linear=float(linear[-1]);end_angular=float(angular[-1])
    summary[mode]=dict(checkpoint_sha256=result['initial_state_sha256'],checkpoint_s=result['checkpoint_time_s'],
                       ticks_replayed_before_checkpoint=result['recorded_sensor_prefix_ticks'],part_on_floor=records[-1]['floor'],
                       first_drop_s=result['first_drop_s'],commanded_open=result['any_open'],verified_placement=result['accepted'],
                       outcome=result['end_phase'],ended_physically_seated=bool(stable[-1]),final_stable_s=round(stable_s,3),
                       final_error_mm=records[-1]['to_seat_mm'],final_angle_deg=records[-1]['orientation_error_deg'],
                       final_m_s=end_linear,final_rad_s=end_angular,final_support_geoms=records[-1]['contact'],fresh_replay=receipt)
assert summary['original']['checkpoint_sha256']==summary['support_check']['checkpoint_sha256']
guard=load(study/'support_check/result.json')['guard']
first=guard['checks'][0]['t']
for mode in summary:
    records=load(study/mode/'result.json')['trace']
    summary[mode]['at_first_gate_check']=min(records,key=lambda r:abs(r['t']-first))
with np.load(study/'original/fresh-bus.npz') as aa,np.load(study/'support_check/fresh-bus.npz') as bb:
    n=min(len(aa['time']),len(bb['time']));ii=np.flatnonzero(np.any(aa['command'][:n]!=bb['command'][:n],axis=1))
    first_fresh_different=float(aa['time'][ii[0]]) if len(ii) else None
r=load(study/'receiver.json')
digits=r['phase_summary']['open']['start']; lower=r['phase_summary']['lower']
evidence=dict(summary=summary,guard_head_exposures=len(guard['observations']),guard_pose_fixes=sum(x['center_seen'] for x in guard['observations']),
              guard_close_pose_fixes=sum(x.get('near_shelf',False) for x in guard['observations']),first_guard_s=first,
              first_fresh_motor_difference_s=first_fresh_different)
(study/'comparison.json').write_text(json.dumps(evidence,indent=2)+'\n')
a,b=summary['original'],summary['support_check']
body=f"""# D09 hatch release

In the complete shipment, the G1 started opening while the hatch touched one of the two internal strips. Its center was {digits['error_local_mm'][2]:.1f} mm above the seat, {abs(digits['error_local_mm'][0]):.1f} mm short in depth and {abs(digits['error_local_mm'][1]):.1f} mm off to one side. The shelf surface is {r['shelf_top_world_z_m']:.3f} m above the floor. The head camera had the hand in frame on {lower['hand_in_image']}/{lower['new_images']} lowering exposures and could read the requested serial on {lower['requested_id_images']}/{lower['new_images']}.

We restored all robot and part positions and velocities, plus the motor commands, at {a['checkpoint_s']:.3f} s. Both branches replayed all {a['ticks_replayed_before_checkpoint']:,} prior sensor-driven control updates exactly. The original opened on its timer. The experiment kept the fingers closed until head images could show the part at the assigned seat while the hand lowered, or the system requested help.

| Restored branch | Open command | Drop | Part location at the end | Confirmed completion |
|---|---|---|---|---|
| Original | Yes | At {a['first_drop_s']:.3f} s | On the floor, {a['final_error_mm']:.1f} mm from the seat | No |
| Support check | No | None during this continuation | Resting on the shelf and one guide, {b['final_error_mm']:.1f} mm and {b['final_angle_deg']:.2f}° from the seat | No. Requested help |

The part left the grip while the experimental controller still commanded closed fingers. At the end the hand was clear, linear and angular speed were zero, and the hatch had stayed within seating tolerances for {b['final_stable_s']:.2f} s. The head camera returned six poses in 20 exposures during lowering. None met the on-board seat check. This branch produced a physically seated part and an operator intervention.

At the first release decision, the original and guarded branches had the hatch {a['at_first_gate_check']['to_seat_mm']:.1f} and {b['at_first_gate_check']['to_seat_mm']:.1f} mm from its seat, respectively. Both branches had started from the same physical checkpoint with a cold solver cache. The first fresh motor packets already differed at {first_fresh_different:.3f} s. One pair cannot separate the effect of the gate from variation in subsequent physical contacts.

The fresh branch replays reproduced every command from {a['fresh_replay']['fresh_ticks']} and {b['fresh_replay']['fresh_ticks']} motor packets and {a['fresh_replay']['fresh_exposures']} and {b['fresh_replay']['fresh_exposures']} head RGB-D exposures. The controller saw only the robot's sensors and the nominal rack and part geometry.

[Follow-up head-camera confirmation](inspection/routed/README.md) · [Complete shipment and its cameras](../README.md) · [Measured shelf contacts and camera visibility](receiver.json) · [Exact branch results](comparison.json) · [Test design](protocol.json)
"""
(study/'README.md').write_text(body)
