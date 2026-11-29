"""Read the same genuine control camera/IMU input with two different surveyed maps."""
from collections import Counter
from hashlib import sha256
import json
from math import atan2
from pathlib import Path
from unittest.mock import patch
import numpy as np
from sim_kitting.fullstack.onboard_control import OnboardPolicy
from sim_kitting.fullstack.onboard_replay import replay
from sim_kitting.fullstack.onboard_vision import OnboardVision
from run import cfg,folder,study

def compare(run,keep):
    expected={r['t']:r['rgb_sha256'] for r in json.loads((run/'sensors/exposures.json').read_text())}
    seen=set(); reads=[];phase=[None]
    original=OnboardVision.localize
    original_update=OnboardPolicy.update
    other=OnboardVision();empty=OnboardVision()
    def update(self,sample,frames):
        phase[0]=self.phase
        return original_update(self,sample,frames)
    def localizer(self,frame,offset,rotation,surveyed,attitude=None):
        a,ids=original(self,frame,offset,rotation,surveyed,attitude)
        if sha256(frame.rgb.tobytes()).hexdigest()!=expected.get(frame.timestamp):return a,ids
        assert frame.timestamp not in seen
        seen.add(frame.timestamp)
        b,_=original(other,frame,offset,rotation,{k:v for k,v in surveyed.items() if k in keep},attitude)
        z,_=original(empty,frame,offset,rotation,{},attitude)
        assert z is None
        row=dict(t=frame.timestamp,phase=phase[0],seen13=sorted(set(ids)&set(surveyed)),seen8=sorted(set(ids)&keep),
                 fix13=a is not None,fix8=b is not None)
        for name,pos,orient in (('13',a,self.last_world_from_base),('8',b,other.last_world_from_base)):
            if pos is not None:
                row['xyz'+name]=np.asarray(pos).tolist()
                row['yaw'+name]=float(np.arctan2(orient[1,0],orient[0,0]))
        if a is not None and b is not None:
            ra=self.last_world_from_base;rb=other.last_world_from_base
            bearing=atan2(ra[1,0],ra[0,0])-atan2(rb[1,0],rb[0,0])
            row.update(xy_delta_mm=round(float(1000*np.linalg.norm(np.asarray(a)[:2]-np.asarray(b)[:2])),3),
                       yaw_delta_deg=round(float(abs(np.degrees(np.arctan2(np.sin(bearing),np.cos(bearing))))),3))
        reads.append(row)
        return a,ids
    with patch.object(OnboardPolicy,'update',update),patch.object(OnboardVision,'localize',localizer):
        confirmation=replay(run)
    assert confirmation['passed'] and confirmation['max_command_delta']==0 and seen==set(expected)
    deltas=[v['xy_delta_mm'] for v in reads if 'xy_delta_mm' in v]
    yaws=[v['yaw_delta_deg'] for v in reads if 'yaw_delta_deg' in v]
    count=lambda cond:sum(int(cond(v)) for v in reads)
    return dict(run=run.name,head_count=len(reads),estimate13=count(lambda v:v['fix13']),estimate8=count(lambda v:v['fix8']),estimate0=0,
                lost=count(lambda v:v['fix13'] and not v['fix8']),gained=count(lambda v:v['fix8'] and not v['fix13']),
                pair_xy_delta_mm={name:round(float(np.percentile(deltas,p)),3) for name,p in [('median',50),('p95',95),('max',100)]},
                pair_yaw_delta_deg={name:round(float(np.percentile(yaws,p)),3) for name,p in [('median',50),('p95',95),('max',100)]},
                baseline_motor_replay=confirmation,rows=reads)
if __name__=='__main__':
    kept=set(json.loads((study/'reduced-layout.json').read_text())['kept_ids'])
    for case in cfg['cases']:
        r=compare(folder('control',case),kept)
        (study/f"same-frames-{case['seed']}.json").write_text(json.dumps(r,indent=2)+'\n')
        print(r['run'],r['estimate13'],r['estimate8'],r['lost'],r['pair_xy_delta_mm'],flush=True)
