"""Replay level-hand sensors and examine observable alignment before the hand closes."""
import json,sys
from pathlib import Path
from unittest.mock import patch

import numpy as np
from sim_kitting.fullstack import onboard_replay as base
from sim_kitting.fullstack.onboard_vision import OnboardVision

folder,output=map(Path,sys.argv[1:])
notes=[]
class Observe(base.InspectionPolicy):
    def update(self,sample,frames):
        command=super().update(sample,frames)
        if self.order_index!=1 or self.phase not in ('reach_pre','enter','reach','close','retry_open'):return command
        if not hasattr(self,'diagnostic_eye'):self.diagnostic_eye=OnboardVision(); self.stock_obs=None
        eye=self.data.cam('g1_head_rgb')
        if 'head' in frames and self.initial_object is not None:
            result=self.diagnostic_eye.locate_part(frames['head'],eye.xpos.copy(),eye.xmat.reshape(3,3).copy(),
                    self.part_type,self.initial_object,self.measured_pick_rotation,unit=self.orders[1]['serial'])
            if result is not None:self.stock_obs=(float(frames['head'].timestamp),result)
        loc=self.stock_obs
        if loc is None:return command
        stamp,(xyz,rot)=loc
        pads={key:(rot.T@(self.data.geom('pad_'+key).xpos-xyz)).tolist() for key in ('thumb','index','middle')}
        q=self.data.qpos[self.qadr[self.fing_a]]
        actual_v=self.data.qvel[self.vadr[self.fing_a]]
        effort=(self.targetq[self.fing_a]-q)*self.kp[self.fing_a]-actual_v*self.kd[self.fing_a]
        notes.append(dict(t=float(sample.time),age=float(sample.time)-stamp,phase=self.phase,stage=float(self.stage_age),
                          pads=pads,thumb_effort=float(np.linalg.norm(effort[:3])),finger_effort=float(np.linalg.norm(effort[3:]))))
        return command
with patch.object(base,'InspectionPolicy',Observe):r=base.replay(folder)
assert r['passed'] and r['max_command_delta']==0
output.write_text(json.dumps({'ticks':r['ticks'],'samples':notes},separators=(',',':'))+'\n')
