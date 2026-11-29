"""Summarize the live grasp decision from the frozen camera and encoder tape."""
import json
import sys
from pathlib import Path
from unittest.mock import patch
import numpy as np
from sim_kitting.fullstack import onboard_replay
from sim_kitting.fullstack.physics import RackJob

folder, output = map(Path, sys.argv[1:])
original = RackJob._prepare_hatch_pinch
samples = []


def observe(policy, phase):
    trusted = original(policy, phase)
    if phase != 'reach' or policy.order_index != 1:
        return trusted
    row = dict(t=float(policy.clock), seen=False, trusted=bool(trusted))
    if policy.hatch_seen is not None:
        stamp, (center, attitude) = policy.hatch_seen
        tips = np.stack([policy.data.geom('pad_' + key).xpos for key in ('thumb', 'index', 'middle')])
        pads = (tips - center) @ attitude
        thumb = pads[0]
        opposing = min(pads[1:], key=lambda p:np.hypot(p[0],p[2]))
        midpoint = (thumb+opposing)*.5
        age = float(policy.clock - float(stamp))
        row.update(seen=True, age_s=round(age,4), fresh=age<=1,
                   opposite_sides=bool(.016<thumb[1]<.088 and -.11<opposing[1]<-.016),
                   pad_overlap=bool(max(abs(thumb[0]),abs(opposing[0]))<.046 and max(abs(thumb[2]),abs(opposing[2]))<.055),
                   centered=bool(abs(midpoint[0])<.025 and abs(midpoint[1])<.036 and abs(midpoint[2])<.043),
                   thumb_mm=np.round(1000*thumb,1).tolist(), opposing_mm=np.round(1000*opposing,1).tolist())
        assert trusted == all(row[k] for k in ('fresh','opposite_sides','pad_overlap','centered'))
    samples.append(row)
    return trusted


with patch.object(RackJob, '_prepare_hatch_pinch', observe):
    verified = onboard_replay.replay(folder)
assert verified['passed'] and verified['max_command_delta']==0
fresh = [row for row in samples if row.get('fresh')]
summary = dict(final_reach_ticks=len(samples), cached_part_pose_ticks=sum(r['seen'] for r in samples),
               fresh_pose_ticks=len(fresh), accepted_ticks=sum(r['trusted'] for r in samples),
               fresh_and_opposite_sides=sum(r['opposite_sides'] for r in fresh),
               fresh_and_pad_overlap=sum(r['pad_overlap'] for r in fresh),
               fresh_and_centered=sum(r['centered'] for r in fresh),
               last_fresh_s=fresh[-1]['t'] if fresh else None, exact_replay_ticks=verified['ticks'])
output.write_text(json.dumps(dict(run=folder.name, summary=summary, samples=samples), separators=(',',':'))+'\n')
print(summary)
