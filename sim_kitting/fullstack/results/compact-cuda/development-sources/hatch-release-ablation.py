import sys
import numpy as np
from sim_kitting.fullstack.compact_job import CompactJob
from sim_kitting.fullstack.warp_batch import run
mode, seed, freq, case, target=sys.argv[1:]
seed=int(seed)
orig_init=CompactJob._set_profile
go=CompactJob._goto
move=CompactJob._move_hand

def setup(self):
    orig_init(self)
    self.flange_visual_servo=(mode=='flange')
    self.release_bias=np.zeros(3)
    self.release_probes=0
    self.release_baseline=None
def goto(self,phase):
    if self.part_type=='upper_hatch_finisher':
        if phase=='preinsert' and mode in ('deep','support','seated'):
            self.place=self.place+np.array([.025,-.006,0.])
        if phase=='open' and mode in ('support','seated'):
            cam=self.flange_servo
            if self.release_baseline is None:
                self.release_baseline=self.place.copy()
            if cam.last is not None and self.data.time-cam.last_fix<.24:
                err=self.dest-cam.last
                deficit=err[0]>.010 or abs(err[1])>.014 or err[2]<-.014
                if deficit and self.release_probes < 8:
                    self.release_bias=np.clip(self.release_bias+.55*err,[-.010,-.038,-.045],[.078,.038,.080])
                    self.place=self.release_baseline+self.release_bias
                    self.release_probes+=1
                    self.events.append(dict(t=round(self.data.time,3),event='wrist_depth_before_release',residual_m=err.tolist(),correction_m=self.release_bias.tolist()))
                    self.stage_age=.79
                    return
    go(self,phase)
def hand(self,point,duration):
    if self.part_type=='upper_hatch_finisher' and mode in ('support','seated') and self.phase=='open':
        return move(self,self.place+[0.,0,.003],duration)
    if self.part_type=='upper_hatch_finisher' and mode=='seated' and self.phase=='withdraw':
        t=self.stage_age
        # Pull straight back through the opening before raising the open right hand.
        return move(self,self.place+np.array([-.29,0.,(.035*max(0,min(1,(t-1.5)/1.1)))]),duration)
    return move(self,point,duration)
CompactJob._set_profile=setup
CompactJob._goto=goto
CompactJob._move_hand=hand
orders=[(8,8),(6,6),(7,7)] if case=='hatch' else None
run(target, count=15 if orders is None else len(orders),orders=orders,units_per_family=5,seed=seed,
    gait='sonic-aisle',layout='compact',arm_body_contact=True,device_torques=True,
    physics_profile='idle-stock-250hz' if freq=='250' else 'standard')
