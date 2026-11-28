"""Final rack approach using optical estimates of the free part's actual pose."""
import numpy as np

from ..physics.scene import RACK_X
from ..physics.vision import observe_front


class RackServo:
    def __init__(self):
        self.nominal=None
        self.bias=np.zeros(2)
        self.readings=0
        self.last_measured=None

    def begin(self,job):
        self.nominal=job.place.copy()
        self.bias[:]=0.
        self.readings=0
        self.last_measured=None

    def update(self,job):
        phase=job.phase
        if self.nominal is None or phase not in ('preinsert','insert','lower','open','withdraw'):return
        # Aim lower under the roof during entry, tapering back to the
        # measured shelf height before release. No switch affects the part.
        if phase in ('preinsert','insert'):dz=-.014
        elif phase=='lower':dz=-.014*max(0.,1.-job.stage_age/.70)
        else:dz=0.
        if job.cycles%5==0 and (phase=='lower' or phase=='insert' and job.stage_age>=3.0):
            ob=observe_front(job.model,job.data,job.part_type,job.target_slot,True,job.target_y,shelf_z=job.target_shelf_z)
            if ob is not None:
                measured=np.array(ob['xyz'][:2])
                goal=np.array([RACK_X,job.target_y])
                diff=goal-measured
                # Outside this window the part is still entering the mouth.
                # A persistent difference is corrected with bounded incremental
                # feedback so that noisy depth at the rim cannot lunge the arm.
                if abs(diff[0])<.060 and abs(diff[1])<.060:
                    self.readings+=1
                    self.last_measured=measured
                    self.bias=np.clip(self.bias+np.clip(diff*.16,-.004,.004),-.025,.025)
        job.place=self.nominal+np.r_[self.bias,dz]
