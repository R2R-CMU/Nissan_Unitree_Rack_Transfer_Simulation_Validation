"""Hold the sensed G1 still and change rack coordinates in the real gait-command path."""

import json
import numpy as np
import mujoco

from .compact_cell import YAW
from .onboard_control import OnboardJob
from .physics import RackJob


def check():
    outputs={}
    for label,options in [('legacy',{}),('guarded',{'guarded_aisle':True}),
                          ('reset_only',{'reset_rack_velocity':True})]:
        job=OnboardJob(orders=[(7,7)],gait='unitree',**options)
        try:
            p=job.policy
            p.odometry.pos[:]=[-.29,.18,.795]
            p.data.qpos[:3]=p.odometry.pos
            p.data.qpos[3:7]=[1.,0.,0.,0.]
            p.data.time=2.
            mujoco.mj_forward(p.model,p.data)
            p.stage_age=.1
            p.nav.fixes=1
            p.nav.lost=False
            p.nav.valid=True
            p.previous_xy=p.odometry.pos[:2].copy()
            # Zero requested twist at the same estimated physical pose in each rack frame.
            def hold(station,slot,goal_offset_x):
                p.nav.active_station=station
                p.nav.control_yaw_world=YAW[station]
                p.nav.control_pose[2]=-YAW[station]
                return np.zeros(3)
            p.nav.command=hold
            p.phase='walk_to_source'
            RackJob._policy(p)
            p.data.time+=.02
            p.phase='carry'
            RackJob._policy(p)
            outputs[label]=dict(
                filtered_speed_m_s=p.filtered_v.tolist(),command_m_s=p.cmd[:2].tolist())
        finally:
            job.close()
    assert np.linalg.norm(outputs['legacy']['command_m_s'])>.2
    for label in ('guarded','reset_only'):
        assert np.array_equal(outputs[label]['command_m_s'],np.zeros(2))
        assert np.array_equal(outputs[label]['filtered_speed_m_s'],np.zeros(2))
    return outputs


if __name__=='__main__':
    print(json.dumps(check(),indent=2))
