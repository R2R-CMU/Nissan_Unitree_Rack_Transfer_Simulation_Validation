"""Verify a measured lift, reacquire the part once, and stop on loss of the load."""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from .physics import RackJob, RESULTS, rz, smooth
from ..physics.vision import observe_front, observed_in_hand


class RecoveryRackJob(RackJob):
    def __init__(self,*args,fault=None,**kwargs):
        super().__init__(*args,**kwargs)
        self.fault=fault
        self.retries=0
        self.touch_window=[]
        self.lift_readings=[]
        self.loss_time=0.
        self.shelf_z=None
        self.proved=False
        self.fault_triggered=False
        self.handoff_reason=None
        self._normal_grip=self.hand_shut.copy()
        self.grip_offset=None
        self.lift_kinematics=[]
        self.confirm_after_extract=False

    def _touch(self):
        """Sum simulated switch/force readings on each contacting hand link."""
        m,d=self.model,self.data
        forces={'thumb':0.,'index':0.,'middle':0.}
        for i,c in enumerate(d.contact[:d.ncon]):
            a,b=map(int,c.geom)
            if a not in self.part_geoms and b not in self.part_geoms:continue
            other=b if a in self.part_geoms else a
            name=m.body(int(m.geom_bodyid[other])).name
            if not name.startswith('right_hand_'):continue
            finger=name.split('_')[2]
            if finger not in forces:continue
            w=np.zeros(6)
            mujoco.mj_contactForce(m,d,i,w)
            forces[finger]+=max(0.,float(w[0]))
        return forces

    def _bilateral(self):
        f=self._touch()
        both=f['thumb']>.05 and max(f['middle'],f['index'])>.05
        if self.phase=='close':
            return both or sum(self.touch_window[-14:])>=5
        return both

    def _observe_load(self):
        if hasattr(self,'place_rotation') and self.phase in ('reach','close','lift'):
            front=self._observe_source()
            if front is not None:return np.asarray(front['xyz'])
        measured=self._inspect_held()
        return measured[0] if measured is not None else None

    def _goto(self,phase):
        if phase=='close':
            self.touch_window=[]
            self.lift_readings=[]
            self.proved=False
            measurement=self._observe_load()
            self.shelf_z=float(measurement[2]) if measurement is not None else self.pick[2]
        elif phase=='lift':
            self.lift_tcp_start=self.data.site_xpos[self.tool_id].copy()
            self.lift_kinematics=[]
            self.confirm_after_extract=False
        elif phase=='extract' and self.phase=='lift':
            optical=bool(self.lift_readings and max(self.lift_readings)>=.014)
            tactile=bool(hasattr(self,'place_rotation') and self.lift_kinematics and
                         max(self.lift_kinematics)>=.025 and sum(self.touch_window[-25:])>=21)
            if (not optical and not tactile) or not any(self.touch_window[-20:]):
                self._repeat('lift_not_verified')
                return
            self.proved=True
            self.confirm_after_extract=not optical
            self.events.append(dict(t=round(self.data.time,3),event='lift_verified',
                                    method=getattr(self,'lift_optical_method','rack optics') if optical else 'opposed tactile contacts and wrist rise',
                                    measured_rise_m=round(max(self.lift_readings if optical else self.lift_kinematics),5)))
        elif phase=='carry':
            # A physically braced but unlifted part must never take the robot into the aisle.
            if self.confirm_after_extract:
                optical=self._inspect_held()
                wrist=self.data.site_xpos[self.tool_id]
                if optical is None or np.linalg.norm(optical[0]-wrist)>.16:
                    self._handoff('load_unverified_after_extraction')
                    return
                self.events.append(dict(t=round(self.data.time,3),event='confirmed_load_outside_pocket'))
                self.confirm_after_extract=False
            if not self.proved:
                self._handoff('lift_not_verified')
                return
            self.loss_time=0.
        super()._goto(phase)

    def _handoff(self,reason):
        self.handoff_reason=reason
        self.events.append(dict(t=round(self.data.time,3),event='operator_requested',reason=reason))
        super()._goto('holding_for_operator')

    def _repeat(self,reason):
        if self.retries>=1:
            self._handoff(reason)
            return
        self.events.append(dict(t=round(self.data.time,3),event='retry_started',reason=reason))
        self.retries+=1
        self.hand_shut=self._normal_grip.copy()
        super()._goto('retry_open')

    def _fail(self,reason):
        if reason=='no_pinch':
            self._repeat(reason)
        else:
            super()._fail(reason)

    def _acquire_retry_pose(self,ob):
        self.rot=rz(ob['yaw'])
        offset_z={'air_duct':.008,'sill_trim':-.008}.get(self.part_type,0.)
        self.pick=np.array(ob['xyz'])+self.rot@np.array([.023,-.008,offset_z])

    def _recovery(self):
        # Only move the free hand during a retry. First lift it over the grasp
        # boss, then back it through the opening before measuring the part again.
        d=self.data;t=self.stage_age
        xyz=self.data.site_xpos[self.tool_id]
        if self.phase=='holding_for_operator':
            self.cmd[:]=0.
            self._leg(self.cmd)
            if t>=1.:
                self.status='operator_required'
                super()._goto(self.handoff_reason)
            return
        if self.phase=='retry_open':
            self.closure=1-smooth(min(1.,t/.6))
            goal=self.pick+np.array([-.004,0,.043])*smooth(min(1.,t/.8))
            offset=0.
            if t>=1.2:super()._goto('retry_backout')
        else:
            f=smooth(min(1.,t/2.))
            self.closure=0.
            offset=-.22*f
            goal=self.pick+[-.21*f,0,.043]
            if t>=2.8:
                ob=self._observe_source()
                if ob is None:
                    self._handoff('source_part_not_visible')
                    return
                self._acquire_retry_pose(ob)
                self.events.append(dict(t=round(d.time,3),event='source_reacquired',pixels=ob['pixels']))
                super()._goto('enter')
                return
        if self.nav:
            self.cmd=self.nav.command('source',self.source_slot,goal_offset_x=offset)
            if self.nav.lost:
                self._handoff('localization_lost')
                return
            self._read_navigation_pose()
        else:
            self._position(np.array([.025+offset,self.source_y+.145]))
            self.pose_estimate=d.qpos[:3].copy()
        self._leg(self.cmd)
        self.target_hand=np.asarray(goal)
        self.targetq[self.arm_a]=self._ik(self._in_native(goal),rz(-self.map_yaw)@self.rot,self.targetq[self.arm_a])
        self.targetq[self.fing_a]=self.closure*self.hand_shut

    def _policy(self):
        if self.phase in ('retry_open','retry_backout','holding_for_operator'):
            self._recovery()
            return
        if self.phase in ('close','lift'):
            f=self._touch()
            self.touch_window.append(f['thumb']>.05 and max(f['middle'],f['index'])>.05)
            self.touch_window=self.touch_window[-30:]
            if self.phase=='close' and self.fault=='miss_once' and self.retries==0:
                self.fault_triggered=True
                self.hand_shut[:]=0.
            if self.phase=='lift' and self.cycles%5==0:
                part=self._observe_load()
                height=float(part[2]) if part is not None else None
                if height is None and hasattr(self,'place_rotation') and getattr(self,'use_rack_depth',True):
                    for lateral in (.023,-.082,.082):
                        height=observe_front(self.model,self.data,self.part_type,self.source_slot,
                            center_y=self.source_y,shelf_z=self.source_shelf_z,camera_lateral=lateral,height_only=True)
                        if height is not None:break
                if height is not None:self.lift_readings.append(float(height-self.shelf_z))
                self.lift_kinematics.append(float(self.data.site_xpos[self.tool_id][2]-self.lift_tcp_start[2]))
        if self.phase in ('extract','carry','orient_payload','preinsert'):
            if self.phase=='carry' and self.fault=='open_during_carry' and self.stage_age>.8:
                self.hand_shut[:]=0.
                self.fault_triggered=True
            if self.cycles%5==0:
                contact=sum(self._touch().values())>.10
                part=None if contact else self._observe_load()
                visible_near=part is not None and np.linalg.norm(part-self.data.site_xpos[self.tool_id])<.14
                self.loss_time=0. if contact or visible_near else self.loss_time+.1
                if self.loss_time>=.20:
                    self._handoff('load_lost')
                    return
        super()._policy()

    def summary(self):
        return dict(**super().summary(),grasp_retries=self.retries,lift_proof=self.proved,
                    maximum_measured_lift_m=max(self.lift_readings,default=None),
                    operator_request=self.handoff_reason,fault=self.fault,fault_triggered=self.fault_triggered)


def evaluate(case):
    part,seed,source,target,fault=case
    sim=RecoveryRackJob(part,source,target,seed,use_navigation=True,fault=fault)
    try:
        while sim.status=='running':sim.step()
        return sim.summary()
    finally:
        sim.nav.close()


if __name__=='__main__':
    from concurrent.futures import ProcessPoolExecutor
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=RESULTS/'recovery.json')
    args=p.parse_args()
    cases=[('air_duct',0,1,1,'miss_once'),('a_pillar_trim',0,1,1,'miss_once'),
           ('air_duct',0,1,1,'open_during_carry'),('sill_trim',840797016,2,0,None),
           ('sill_trim',1555781630,2,2,None),('sill_trim',1894423068,2,0,None),
           ('air_duct',0,1,1,None)]
    with ProcessPoolExecutor(max_workers=3) as pool:
        reports=list(pool.map(evaluate,cases))
    args.out.write_text(json.dumps(reports,indent=2)+'\n')
    print([(r['part'],r['seed'],r['fault'],r['grasp_retries'],r['success'],r['final_phase']) for r in reports])
