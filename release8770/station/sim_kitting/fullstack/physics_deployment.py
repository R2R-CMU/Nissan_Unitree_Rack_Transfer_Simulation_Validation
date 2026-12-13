"""Candidate controller with a geometry-fitted three-finger grasp and verified lift."""
from __future__ import annotations

import numpy as np

from .physics import rz
from .physics_recovery import RecoveryRackJob

# Solved on the stock Dex3 forward kinematics. At the fitted 8-degree pitch the
# thumb overlaps the front face and the two fingers straddle the rear face at
# +/-28 mm on the grasp boss. The targets supply elastic squeeze via joint PD;
# all original limits, torque caps, pad friction and link geometries are preserved.
SILL_OFFSET=np.array([.008689,.004615,.002996])
SILL_FLEXION=np.array([.123137,-.487616,-1.261374,.543654,1.236201,.526422,1.020730])
PITCH=np.deg2rad(8.)
SILL_WRIST=np.array([[np.cos(PITCH),0,np.sin(PITCH)],[0,1,0],[-np.sin(PITCH),0,np.cos(PITCH)]])


class DeploymentRackJob(RecoveryRackJob):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        if self.part_type=='sill_trim':
            self.hand_shut=SILL_FLEXION.copy()
            self._normal_grip=self.hand_shut.copy()

    def _aim(self,center,rotation):
        self.pick=center+rotation@SILL_OFFSET
        self.rot=rotation@SILL_WRIST

    def _goto(self,phase):
        if phase=='reach_pre' and self.part_type=='sill_trim':
            center=self.pick-self.rot@np.array([.023,-.008,-.008])
            self._aim(center,self.rot)
        super()._goto(phase)

    def _acquire_retry_pose(self,ob):
        if self.part_type=='sill_trim':
            self._aim(np.array(ob['xyz']),rz(ob['yaw']))
        else:super()._acquire_retry_pose(ob)
