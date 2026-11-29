"""Extract decoded and pose-producing marker IDs from exact source-bus controller replays."""
from collections import Counter
from hashlib import sha256
from pathlib import Path
from unittest.mock import patch
import json
import numpy as np
from sim_kitting.fullstack.onboard_replay import replay
from sim_kitting.fullstack.onboard_vision import OnboardVision,surveyed_tag_corners
study=Path(__file__).resolve().parent
plan=json.loads((study/'protocol.json').read_text());fixed=set(surveyed_tag_corners());assert len(fixed)==45
runs=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
rows=[]
for x in plan['cases']:
    if x['source']!=8:continue
    folder=runs/f"{plan['candidate']}-{x['seed']}-head-rgb-s08"
    exposures=json.loads((folder/'sensors/exposures.json').read_text());incoming={r['t']:r['rgb_sha256'] for r in exposures}
    with np.load(folder/'trajectory.npz') as tr:
        t=tr['time']; base=tr['qpos'][:,:2]
        displacement=np.linalg.norm(base-base[0],axis=1)
        moved=float(t[np.flatnonzero(displacement>.010)[0]])
        gait=float(t[np.flatnonzero(tr['phase']=='walk_to_source')[0]])
    calls=[];original=OnboardVision.localize
    def observe(self,frame,*args,**kwargs):
        pos,ids=original(self,frame,*args,**kwargs)
        stamp=frame.timestamp
        if incoming.get(stamp)==sha256(frame.rgb.tobytes()).hexdigest():
            calls.append((stamp,sorted(fixed&set(ids)),pos is not None))
        return pos,ids
    with patch.object(OnboardVision,'localize',observe):
        proof=replay(folder);assert proof['passed'] and proof['max_command_delta']==0
    assert {a[0] for a in calls}==set(incoming)
    def cover(es):
        return sorted({i for _,marks,_ in es for i in marks})
    pre=[a for a in calls if a[0]<moved];pre_gait=[a for a in calls if a[0]<gait]
    row={'run':folder.name,'first_physical_base_xy_motion_over_10mm_s':moved,'first_walk_to_source_s':gait,'pre_movement_exposures':len(pre),'pre_movement_detected_ids':cover(pre),'pre_gait_exposures':len(pre_gait),'pre_gait_detected_ids':cover(pre_gait),'all_exposures':len(exposures),'all_detected_ids':cover(calls),'ids_seen_on_frames_producing_pose_estimates':cover([c for c in calls if c[2]]),'calls':len(calls),'replayed_ticks':proof['ticks']}
    print(row,flush=True);rows.append(row)
(study/'45-tag-decoded-ids.json').write_text(json.dumps({'method':'Instrumented the original 45-tag controller localization call during exact replay. Included only calls whose timestamp and RGB buffer hash matched the original head stream. Pre-movement is before the pelvis first moved over 10 mm horizontally from the initial position, measured separately on the recorded physical trajectory. The distinct walk-to-source threshold is the recorded policy phase transition.','runs':rows},indent=2)+'\n')
