"""Replay a whole-body cohort run on CPU and print base pose (controller estimate, rack frame) and place target through placement phases."""
import sys,json
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack import onboard_replay as R
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.onboard_whole_body import enable_whole_body_reach
import json as _j
folder=Path(sys.argv[1]); register_nissan_parts(); recipe=json.loads((folder/'work-order.json').read_text())
model=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
p=InspectionPolicy(model,tuple(recipe['orders']),recipe['gait'],HERE/'.sonic-models',recipe['profile'])
o=recipe['options']
for k in ('clear_view_withdrawal','rack_relative_release','stand_to_manipulate','close_release_check','continue_after_unconfirmed_release','represent_held_load'): setattr(p,k,bool(o.get(k)))
if o.get('low_top_entry'):
    from sim_kitting.fullstack.onboard_top_entry import enable_low_top_entry; enable_low_top_entry(p)
reach=enable_whole_body_reach(p)
from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection
enable_top_inspection(p)
from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
enable_hatch_withdrawal(p,enable_source_pinch(p))
if recipe['options'].get('held_load_gaze'):
    from sim_kitting.fullstack.onboard_gaze import enable_held_load_gaze; enable_held_load_gaze(p)
reach.watch_output()
fix0=[0]
image_dir=folder/'sensors'; exposures={(r['camera'],r['t']):r for r in json.loads((image_dir/'exposures.json').read_text())}
bus=dict(np.load(folder/'robot-bus.npz')); tr=np.load(folder/'trajectory.npz'); np.set_printoptions(precision=3,suppress=True,linewidth=200)
last=None
for i,t in enumerate(bus['time']):
    frames={k:R.camera_frame(image_dir,exposures[k,bus[k][i]]) for k in ('head','wrist') if bus[k][i]>=0}
    p.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),frames)
    if p.phase=='carry' and i%50==0:
        tq=tr['qpos'][i]; yaw_t=np.degrees(np.arctan2(2*(tq[3]*tq[6]+tq[4]*tq[5]),1-2*(tq[5]**2+tq[6]**2))); print(f'TRUTH {t:6.2f} est xy {p.odometry.pos[:2]} true xy {tq[:2]} err mm {1000*np.linalg.norm(p.odometry.pos[:2]-tq[:2]):6.0f} est yaw {np.degrees(p.nav.pose[2]):6.1f} true yaw {yaw_t:6.1f} tags {len(p.nav.tag_ids)} fix age {t-p.nav.last_fix:4.2f} cmd {p.cmd} true vel {tr["qvel"][i][:2]}')
    if p.phase in ('carry','orient_payload','preinsert','insert','lower','open') and (last is None or t-last>=float(sys.argv[2]) or p.phase!=lastp):
        last=t; lastp=p.phase
        tool=p._in_map(p.data.site_xpos[p.tool_id]); th=p.target_hand
        print(f'{t:6.2f} {p.phase:14s} at_goal {int(p.nav.at_goal)} fix age {t-p.nav.last_fix:4.2f}s tags {len(p.nav.tag_ids)} gaze look {reach.look} pending {len(p.pending_optics)} route {len(p.nav.route)} base {p.pose_estimate[:2]} cmd {p.cmd}' if p.phase=='carry' else f'{t:6.2f} {p.phase:14s} base(rack x,y,z) {p.pose_estimate} map_yaw {np.rad2deg(p.map_yaw):6.1f} cmd {p.cmd} at_goal {int(p.nav.at_goal)} dest {p.dest} place {getattr(p,"place",None)} target_hand {th} tool {tool} waist {p.targetq[reach.waist_a]}')
