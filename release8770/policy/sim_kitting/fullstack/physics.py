"""Free-base G1 kitting. Only joint motors act on the robot; only contacts move the part."""
from __future__ import annotations

import argparse
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

from ..evaluation.passage import Opening, PassageAudit
from ..kitting_sim import KittingSim, rz, smooth
from ..locomotion.aisle import Walk, HOME, KP, KD
from ..physics.factory_visuals import add_factory_details
from ..physics.industrial_cell import make_bay, make_workpiece
from ..physics.scene import (MODEL_FILE, PARTS, RACK_X, SHELF_Z, INDUSTRIAL_DEST_Y,
                            INDUSTRIAL_PITCH, GRASP_SITE, TIP_POS, nums, slot_y, _camera)
from ..physics.vision import observe_front, observed_in_hand

RESULTS = Path(__file__).parent / 'results'
LEG_JOINTS = [f'{side}_{joint}_joint' for side in ('left', 'right') for joint in
              ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee', 'ankle_pitch', 'ankle_roll')]
ARM_JOINTS = ['right_' + j + '_joint' for j in ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw',
              'elbow', 'wrist_roll', 'wrist_pitch', 'wrist_yaw')]
HAND_ANGLES = dict(thumb_0=0., thumb_1=-1.00, thumb_2=-1.25, index_0=.99, index_1=1.,
                   middle_0=.99, middle_1=1.)


def make_scene(part_type='air_duct', source_slot=1, target_slot=1):
    root = ET.parse(MODEL_FILE).getroot()
    root.set('model', 'Reel to Real G1 full body kitting')
    root.find('compiler').set('meshdir', str(MODEL_FILE.parent / 'meshes'))
    ET.SubElement(root, 'option', timestep='.002', gravity='0 0 -9.81', integrator='implicitfast',
                  solver='Newton', iterations='35', cone='elliptic')
    world, asset = root.find('worldbody'), root.find('asset')
    # Merge the vendor MJCF's second scene-only worldbody and assets.
    for element, name in ((world, 'worldbody'), (asset, 'asset')):
        for other in root.findall(name)[1:]:
            element.extend(list(other))
            root.remove(other)
    floor = world.find("geom[@name='floor']")
    floor.attrib.update(size='6 6 .1', contype='8', conaffinity='19', friction='.9 .005 .001')
    sky = asset.find("texture[@type='skybox']")
    sky.attrib.update(builtin='gradient', rgb1='.57 .67 .72', rgb2='.85 .89 .88')
    asset.find("texture[@name='groundplane']").attrib.update(rgb1='.53 .57 .57',rgb2='.57 .61 .6')
    visual = root.find('visual')
    visual.find('global').attrib.update(offwidth='1280', offheight='800')
    visual.find('headlight').attrib.update(ambient='.34 .34 .34')
    root.find('statistic').attrib.update(center='0 .9 .72', extent='2.4')
    pelvis = world.find("body[@name='pelvis']")
    for body in pelvis.iter('body'):
        joint = body.find('joint')
        if joint is not None and joint.get('type') != 'free':
            name = joint.get('name')
            hand = '_hand_' in name
            leg = name in LEG_JOINTS
            joint.attrib.update(damping='.001' if leg else '.08' if hand else '.45',
                                armature='.01' if leg else '.0012' if hand else '.018',
                                frictionloss='.1' if leg else '0')
        for g in body.findall('geom'):
            if g.get('contype') == '0':
                continue
            # Stock collision envelopes retain contact with floor, fixtures and the part.
            # Explicit fingertip pads provide the soft grip in addition to phalanx geometry.
            g.attrib.update(contype='16', conaffinity='10', group='4', rgba='0 0 0 0')
    wrist=world.find(".//body[@name='right_wrist_yaw_link']")
    ET.SubElement(wrist, 'site', name='grasp_center', pos=nums(GRASP_SITE), size='.002', rgba='0 0 0 0')
    for finger, (position, radius) in TIP_POS.items():
        last = '2' if finger=='thumb' else '1'
        b=world.find(f".//body[@name='right_hand_{finger}_{last}_link']")
        ET.SubElement(b,'geom',name='pad_'+finger, pos=position,type='sphere', size=str(radius),
                      rgba='.18 .18 .19 1', group='4',contype='1',conaffinity='10',
                      friction='1.7 .015 .001',condim='4',solref='.008 1',solimp='.95 .995 .0005')
    for target in (False,True):
        make_bay(world,target)
    add_factory_details(world,asset,RACK_X,SHELF_Z,INDUSTRIAL_DEST_Y,INDUSTRIAL_PITCH)
    make_workpiece(world,'part',part_type,slot_y(source_slot,False,'industrial'))
    _camera(world,'overview',[-3.25,3.6,2.2],[.12,.98,.8])
    _camera(world,'aisle',[-3.7,1.04,1.47],[.05,1.,.8])
    try:
        from .navigation import add_navigation_fixtures
    except ModuleNotFoundError as exc:
        if exc.name != 'sim_kitting.fullstack.navigation':
            raise
    else:
        add_navigation_fixtures(root)
    return ET.tostring(root,encoding='unicode')


class RackJob:
    """Executable joint-level policy; one shared physics state throughout the order."""
    def __init__(self, part_type='air_duct', source_slot=1, target_slot=1, seed=0,
                 use_navigation=False, model=None, scene_xml=None, layout=None):
        self.part_type = part_type
        self.source_slot, self.target_slot = source_slot, target_slot
        self.seed=seed
        self.xml = scene_xml if scene_xml is not None else make_scene(part_type,source_slot,target_slot)
        self.part_name,self.source_rack,self.target_rack = layout[:3] if layout else ('part','source','target')
        self.order_start_time=0.
        self.order_timeout=75.
        self.model = m = model or mujoco.MjModel.from_xml_string(self.xml)
        self.data = d = mujoco.MjData(m)
        self.step_fn=mujoco.mj_step
        self.kin = mujoco.MjData(m)    # kinematic scratch space only; never integrated
        self.arm_q=np.array([m.joint(n).qposadr[0] for n in ARM_JOINTS])
        self.arm_d=np.array([m.joint(n).dofadr[0] for n in ARM_JOINTS])
        self.arm_a=np.array([m.actuator(n).id for n in ARM_JOINTS])
        self.limits=np.array([m.joint(n).range for n in ARM_JOINTS])
        self.leg_a=np.array([m.actuator(n).id for n in LEG_JOINTS])
        self.leg_q=np.array([m.joint(n).qposadr[0] for n in LEG_JOINTS])
        self.leg_d=np.array([m.joint(n).dofadr[0] for n in LEG_JOINTS])
        self.fing_a=np.array([m.actuator('right_hand_'+n+'_joint').id for n in HAND_ANGLES])
        self.hand_shut=np.array(list(HAND_ANGLES.values()))
        if part_type=='sill_trim':
            # The long flange tips over the upper finger with the light-part grip.
            # Closing farther keeps both finger pads on opposite faces at the
            # original motor torque limits and without exceeding joint travel.
            joints=m.actuator_trnid[self.fing_a,0]
            self.hand_shut=np.clip(1.57*self.hand_shut,m.jnt_range[joints,0],m.jnt_range[joints,1])
        self.tool_id=m.site('grasp_center').id
        self.part_body=m.body(self.part_name).id
        self.floor=m.geom('floor').id
        self.feet={m.body(s+'_ankle_roll_link').id:i for i,s in enumerate(('left','right'))}
        self.pad={m.geom('pad_'+n).id:n for n in TIP_POS}
        self.part_geoms=set(np.flatnonzero(m.geom_bodyid==self.part_body))
        self.source_geoms={i for i in range(m.ngeom) if m.geom(i).name.startswith('source_')}
        self.target_geoms={i for i in range(m.ngeom) if m.geom(i).name.startswith('target_')}
        self.fixture_mask=np.zeros(m.ngeom,dtype=bool)
        self.fixture_mask[list(self.source_geoms|self.target_geoms)]=True
        self.robot_geom_mask=(m.geom_contype&17)!=0
        self.floor_robot_roots=m.body_rootid==m.body('pelvis').id
        self.dest = np.array([RACK_X,slot_y(target_slot,True,'industrial'),SHELF_Z+PARTS[part_type]['half'][2]])
        self.source_y=slot_y(source_slot,False,'industrial')
        self.target_y=self.dest[1]
        self.source_shelf_z=self.target_shelf_z=SHELF_Z
        if layout:
            self.source_y,self.target_y=layout[3:5]
            self.dest[1]=self.target_y
            if len(layout)>=7:
                self.source_shelf_z,self.target_shelf_z=layout[5:7]
                self.dest[2]=self.target_shelf_z+PARTS[part_type]['half'][2]
        self.targetq=np.zeros(m.nu)
        self.kp=np.zeros(m.nu)
        self.kd=np.zeros(m.nu)
        self.qadr,self.dadr=m.jnt_qposadr[m.actuator_trnid[:,0]],m.jnt_dofadr[m.actuator_trnid[:,0]]
        for i in range(m.nu):
            n=m.actuator(i).name
            if '_hand_' in n: self.kp[i],self.kd[i]=4.2,.052
            elif 'wrist' in n: self.kp[i],self.kd[i]=140,3.5
            elif 'waist' in n: self.kp[i],self.kd[i]=420,13
            else: self.kp[i],self.kd[i]=330,9
        self.kp[self.leg_a],self.kd[self.leg_a]=KP,KD
        self.targetq[self.leg_a]=HOME
        # Fold the idle hand alongside the waist so it cannot strike the cart at docking.
        for name,angle in [('left_shoulder_pitch_joint',.36),('left_elbow_joint',1.12),
                           ('left_shoulder_roll_joint',.12)]:
            self.targetq[m.actuator(name).id]=angle
            d.qpos[m.joint(name).qposadr[0]]=angle
        self.robot_limits=m.jnt_actfrcrange[m.actuator_trnid[:,0]]
        self.upper=np.ones(m.nu,dtype=bool); self.upper[self.leg_a]=False
        d.qpos[:2]=[-.25,self.source_y-.28]
        # Randomize only the initial condition, before physics begins.
        rng=np.random.default_rng(seed)
        p=m.joint(self.part_name+'_free').qposadr[0]
        if layout is None:
            d.qpos[p:p+2]+=rng.uniform([-.006,-.008],[.006,.008])
            yaw=rng.uniform(-.06,.06)
            d.qpos[p+3:p+7]=[np.cos(yaw/2),0,0,np.sin(yaw/2)]
        mujoco.mj_forward(m,d)
        self.carry_relative=np.array([.26,-.16,.205])
        home=self._ik(d.qpos[:3]+self.carry_relative,np.eye(3))
        d.qpos[self.arm_q]=home
        self.targetq[self.arm_a]=home
        mujoco.mj_forward(m,d)
        self.action=np.zeros(12,dtype=np.float32)
        self.walk=Walk()
        self.cmd=np.zeros(3)
        self.target_hand=None
        self.rot=np.eye(3)
        self.closure=0.
        self.stage_age=0.
        self.phase='walk_to_source'
        self.status='running'
        self.nav=None
        self.nav_cache=np.zeros(3)
        self.velocity_integral=np.zeros(3)
        self.pose_estimate=d.qpos[:3].copy()
        self.previous_xy=self.pose_estimate[:2].copy()
        self.filtered_v=np.zeros(2)
        if use_navigation:
            from .navigation import DockNavigator
            self.nav=DockNavigator(m,d,initial_pose=[-.25,self.source_y-.28,0.])
        self.map_yaw=0.
        self.control_frame=None
        self.events=[]
        self.cycles=0
        self.steps=np.zeros(2,dtype=int);self.contact_age=np.ones(2)
        self.grip_ticks=0
        self.held_ticks=0
        self.carry_ticks=0
        self.min_pelvis=float(d.qpos[2])
        self.max_lift=0.
        self.drop=False
        self.initial=self.data.xpos[self.part_body].copy()
        self.max_loaded_distance=0.
        self.target_contact=False
        self.workcell='industrial'
        self.passage=self._passage()
        self.robot_fixture_contacts=set()
        self.peak_fixture_force={}
        self.nav_errors=[]
        self.foot_counts_at_grasp=None
        self.loaded_footfalls=None

    def _passage(self):
        return PassageAudit(self,Opening.from_site(self,self.source_rack,self.source_slot),
                            Opening.from_site(self,self.target_rack,self.target_slot),self.part_name,self.target_rack+'_shelf')

    def _observe_source(self):
        return observe_front(self.model,self.data,self.part_type,self.source_slot,center_y=self.source_y,shelf_z=self.source_shelf_z)

    @property
    def sim_time(self):
        return self.data.time

    _ik=KittingSim._ik

    def _goto(self,phase):
        self.events.append(dict(t=round(self.data.time,3),phase=phase))
        if phase=='carry':
            self.foot_counts_at_grasp=self.steps.copy()
            body=self.data.body('pelvis').xmat.reshape(3,3)
            self.carry_wrist_body=body.T@self.data.site_xmat[self.tool_id].reshape(3,3)
        elif phase=='orient_payload':
            self.turn_start=rz(self.map_yaw)@self.data.site_xmat[self.tool_id].reshape(3,3)
            self.turn_quat=np.empty(4)
            mujoco.mju_mat2Quat(self.turn_quat,(self.turn_start.T@self.rot).ravel())
            if self.turn_quat[0]<0:self.turn_quat*=-1.
            self.turn_end=self.rot.copy()
            self._plan_payload_turn()
        elif phase=='preinsert' and self.foot_counts_at_grasp is not None:
            self.loaded_footfalls=(self.steps-self.foot_counts_at_grasp).tolist()
            self.entry_lift=.046
            if hasattr(self,'place_rotation'):
                m=self.model;bounds=[]
                for g in self.part_geoms:
                    if not m.geom_contype[g]:continue
                    R=np.empty(9);mujoco.mju_quat2Mat(R,m.geom_quat[g])
                    h=np.abs((self.place_rotation@R.reshape(3,3))[2])@m.geom_size[g]
                    z=(self.place_rotation@m.geom_pos[g])[2]
                    bounds.extend((z-h,z+h))
                self.entry_lift=float(np.clip(self.passage.target.top-self.target_shelf_z
                                        -(max(bounds)-min(bounds))-.032,.025,.078))
        elif phase=='open': self.passage.release(self)
        self.phase=phase
        self.stage_age=0.
        self.hand_start=self._in_map(self.data.site_xpos[self.tool_id])

    def _fail(self,reason):
        self.status='failed'
        self._goto(reason)

    def _in_map(self,point):
        native_base=self.data.qpos[:3]
        return self.pose_estimate+rz(self.map_yaw)@(point-native_base)

    def _in_native(self,point):
        return self.data.qpos[:3]+rz(-self.map_yaw)@(point-self.pose_estimate)

    def _read_navigation_pose(self):
        nav,d=self.nav,self.data
        local=np.asarray(getattr(nav,'control_pose',nav.pose))
        frame=float(getattr(nav,'control_yaw_world',0.))
        self.pose_estimate[:2]=local[:2]
        r=d.body('pelvis').xmat.reshape(3,3)
        self.map_yaw=float(local[2]-np.arctan2(r[1,0],r[0,0]))
        self.pose_estimate[2]=.035-min((r@d.sensor('nav_'+s+'_foot').data)[2] for s in ('left','right'))
        fixes=getattr(nav,'relocalizations',0)
        changed_frame=self.control_frame is not None and abs(frame-self.control_frame)>.001
        if changed_frame or fixes!=getattr(self,'last_relocalizations',0):
            # A correction to the estimated position is not a physical velocity.
            self.previous_xy=local[:2].copy()
            self.filtered_v[:]=0
            self.velocity_integral[:]=0
        self.last_relocalizations=fixes
        self.control_frame=frame
        return local

    def _carried_pose(self):
        d=self.data
        if self.nav is None or not hasattr(self.nav,'control_pose'):
            return self.pose_estimate+self.carry_relative
        local=rz(self.map_yaw)@d.body('pelvis').xmat.reshape(3,3)
        if self.phase=='carry':
            self.rot=local@self.carry_wrist_body
        offset=self.carry_relative
        if self.phase=='orient_payload' and self.place_rotation[2,1]>.6:
            # Bring the wrist in and up before rolling the plate. With the arm
            # extended the right wrist hits its roll/yaw combination limit.
            offset=np.array([.205,-.161,.295])
        return self.pose_estimate+local@offset

    def _inspect_held(self):
        d=self.data
        wrist=d.site_xpos[self.tool_id]
        if hasattr(self,'place_rotation'):
            frame=d.site_xmat[self.tool_id].reshape(3,3)
            pose=observed_in_hand(self.model,d,self.part_type,wrist,view_rotation=frame)
            if pose is not None:return pose
        return observed_in_hand(self.model,d,self.part_type,wrist)

    def _placement_from_observation(self,pose):
        origin,orient=pose
        frame=self.data.site_xmat[self.tool_id].reshape(3,3)
        goal=getattr(self,'place_rotation',np.eye(3))
        self.rot=goal@orient.T@frame
        self.place=self.dest-self.rot@(frame.T@(origin-self.data.site_xpos[self.tool_id]))
        return float(np.rad2deg(np.arccos(np.clip((np.trace(goal.T@rz(self.map_yaw)@orient)-1.)*.5,-1.,1.))))

    def _plan_payload_turn(self):
        """Choose a free-space wrist turn before the fingers enter the narrow slot."""
        m,d,k=self.model,self.data,self.kin
        self.turn_j0=d.qpos[self.arm_q].copy()
        desired=rz(-self.map_yaw)@self.turn_end
        body=d.body('pelvis').xmat.reshape(3,3)
        normal=np.array([-.8,-.85,.65,.0,-.65,.45,.40])
        joint_range=self.limits[:,1]-self.limits[:,0]
        best=None
        for xyz_body in ([.22,-.19,.245],[.20,-.16,.29],[.24,-.22,.22]):
            xyz=d.qpos[:3]+body@np.asarray(xyz_body)
            for start in (normal,self.turn_j0,self.stowed_arm):
                q=KittingSim._ik(self,xyz,desired,start)
                k.qpos[self.arm_q]=q
                mujoco.mj_kinematics(m,k)
                position=np.linalg.norm(k.site_xpos[self.tool_id]-xyz)
                angle=np.linalg.norm(k.site_xmat[self.tool_id].reshape(3,3)-desired)
                limit=np.minimum(q-self.limits[:,0],self.limits[:,1]-q)/joint_range
                cost=8*position+angle+.50*sum(np.maximum(.16-limit,0.))+.025*np.linalg.norm(q-normal)
                cost+=.008*np.linalg.norm(q-self.turn_j0)
                for u in (.25,.50,.75,1.):
                    k.qpos[self.arm_q]=(1-u)*self.turn_j0+u*q
                    mujoco.mj_kinematics(m,k)
                    if hasattr(self,'clear_pairs'):
                        for a,b in self.clear_pairs:
                            if np.linalg.norm(k.geom_xpos[a]-k.geom_xpos[b])>m.geom_rbound[a]+m.geom_rbound[b]+.015:continue
                            clear=mujoco.mj_geomDistance(m,k,a,b,.015,None)
                            cost+=5.*max(.015-clear,0.)
                if best is None or cost<best[0]:best=cost,q.copy()
        self.turn_j1=best[1]

    def _leg(self, speed):
        d=self.data
        rot=d.xmat[self.model.body('pelvis').id].reshape(3,3)
        phase=d.time/.8*2*np.pi
        obs=np.r_[d.qvel[3:6]*.25, -rot[2,:], speed*[2,2,.25], d.qpos[self.leg_q]-HOME,
                  d.qvel[self.leg_d]*.05,self.action,np.sin(phase),np.cos(phase)].astype(np.float32)
        self.action=self.walk(obs)
        self.targetq[self.leg_a]=HOME+.25*self.action

    def _position(self,xy):
        d=self.data
        rot=d.xmat[self.model.body('pelvis').id].reshape(3,3)
        delta=xy-d.qpos[:2]
        yaw=np.arctan2(rot[1,0],rot[0,0])
        self.cmd=np.r_[np.clip(rot[:2,:2].T @ (delta*1.6),[-.24,-.28],[.24,.28]),np.clip(-1.4*yaw,-.3,.3)]
        return np.linalg.norm(delta)<.045 and abs(yaw)<.14

    def _move_hand(self,target,duration):
        alpha=smooth(np.clip(self.stage_age/duration,0,1))
        return self.hand_start*(1-alpha)+np.asarray(target)*alpha

    def _arm_arrived_early(self,goal,travel_time):
        if not getattr(self,'measured_dwell',False) or self.stage_age < travel_time:
            return False
        reached=self._in_map(self.data.site_xpos[self.tool_id])
        return np.linalg.norm(reached-goal)<.012

    def _policy(self):
        d=self.data
        pos=d.qpos[:3]
        current=d.site_xpos[self.tool_id]
        source=np.array([.025,self.source_y+.145])
        dest=np.array([.025,self.target_y+.145])
        phase=self.phase
        if phase=='hold_for_localization':
            # Brake walking through the leg controller while keeping the last
            # commanded arm pose and grip. Propagate contact dynamics for a second.
            self.cmd[:]=0.
            self._leg(self.cmd)
            if self.stage_age>=1.:
                self.status='operator_required'
                self._goto('localization_lost')
            return
        goal= source.copy() if phase in ('walk_to_source','reach_pre','enter','reach','close','lift','extract') else dest.copy()
        if phase in ('walk_to_source','reach_pre'): goal[0]=-.20
        if phase=='enter': goal[0]=-.20+.215*smooth(min(1,self.stage_age/2.))
        if phase in ('extract','carry','preinsert','orient_payload'): goal[0]=-.27
        if phase=='return_to_aisle':goal[0]=-.33
        if phase=='extract': goal[0]=.025-.295*smooth(min(1,self.stage_age/2.5))
        if phase=='insert': goal[0]=-.27+.295*smooth(min(1,self.stage_age/3.0))
        if phase=='withdraw': goal[0]=.025-.295*smooth(min(1,self.stage_age/2.6))
        if self.nav:
            station = 'source' if phase in ('walk_to_source','reach_pre','enter','reach','close','lift','extract') else 'target'
            slot = self.source_slot if station=='source' else self.target_slot
            self.cmd=self.nav.command(station,slot,goal_offset_x=goal[0]-.025)
            if getattr(self,'calm_empty_walk',False) and phase in ('walk_to_source','return_to_aisle'):
                # Walking back to the source rack empty-handed, the navigator asks for full sideways speed and a
                # full-rate turn at once, then full forward speed. In recorded 15-part orders the walker then leans
                # back about 10 degrees, stops making headway and in several runs runs away backwards. Keep the
                # request inside a gentler envelope; nothing is being carried, so the extra seconds cost little.
                planar=np.linalg.norm(self.cmd[:2])
                if planar>.20:self.cmd[:2]*=.20/planar
                self.cmd[2]=float(np.clip(self.cmd[2],-.22,.22))
                if abs(self.cmd[2])>.12:self.cmd[:2]*=.6
            docked=self.nav.at_goal
            if self.nav.renderer is not None and (self.nav.lost or
                (self.nav.fixes==0 and d.time>1.)):
                self._goto('hold_for_localization')
                self.cmd[:]=0.
                self._leg(self.cmd)
                return
            # IMU attitude + stance foot FK and AprilTag translation localize the base.
            # The unknown map-to-simulator translation is applied to our IK targets below.
            self._read_navigation_pose()
        else:
            docked=self._position(goal)
            self.pose_estimate=pos.copy()
        # Integral trim compensates for the offset load of the articulated arm. Commands
        # remain joint torques through the gait; no root force or planar constraint.
        measured=(self.pose_estimate[:2]-self.previous_xy)/.02
        self.filtered_v+=.065*(measured-self.filtered_v)
        self.previous_xy=self.pose_estimate[:2].copy()
        heading=float(getattr(self.nav,'control_pose',self.nav.pose)[2]) if self.nav else np.arctan2(d.xmat[1,3],d.xmat[1,0])
        if self.nav and phase=='walk_to_source' and getattr(self,'reset_empty_arm',False):
            # (stock-posture2-gg, -gh) At most once per part, within 0.12 m of the source dock on the last route
            # point, drop the sideways walking trim on the first tick it opposes the navigator's request
            # (request above 5 mm/s). Enabled with the reset_empty_arm option, onboard policy only. The
            # trim is the integral of earlier requests: in replayed registered orders it stood at +0.10 m/s
            # sideways (its limit) when the first part reached the dock and at a median -0.05 m/s for later
            # parts, against a request of a few cm/s, and the robot stayed about 50 mm off the dock point.
            # After this one reset the trim integrates normally, so it still offsets the arm's load at the dock.
            part=getattr(self,'order_index',0)
            route=self.nav.route
            if (getattr(self,'trim_checked',None)!=part and len(route)==1
                    and np.linalg.norm(np.asarray(route[0])[:2]-self.nav.pose[:2])<.12):
                if self.velocity_integral[1]*self.cmd[1]<0 and abs(self.cmd[1])>.005:
                    self.trim_checked=part
                    self.events.append(dict(t=round(self.clock,3),event='sideways_trim_dropped_at_dock',
                                            trim=round(float(self.velocity_integral[1]),3),request=round(float(self.cmd[1]),3)))
                    self.velocity_integral[1]=0.
        if not self.nav or not self.nav.lost:
            self.velocity_integral=np.clip(self.velocity_integral+self.cmd*.02*.18,
                                           [-.15,-.1,-.09],[.15,.1,.09])
            self.cmd[:2]-=.77*(rz(-heading)[:2,:2]@self.filtered_v)
            self.cmd=np.clip(self.cmd+self.velocity_integral,[-.30,-.32,-.32],[.30,.32,.32])
        if d.time<.75: self.cmd[:]=0
        if hasattr(self,'flange_servo'):self.flange_servo.update(self)
        if phase=='walk_to_source':
            hand=self._carried_pose()
            if getattr(self,'reset_empty_arm',False) and self.nav is not None and hasattr(self.nav,'control_pose'):
                # (stock-armreset3-gd) Keep the empty hand's orientation fixed to the body while walking to the
                # source. It was fixed in the rack's frame: the hand position followed the pelvis but its
                # orientation did not, so the arm twisted as the robot turned (53 degrees from the start posture
                # at the end of this walk for later parts, 3 degrees for the first part, which starts facing
                # the rack) and reached the grasp from another joint configuration.
                local=rz(self.map_yaw)@d.body('pelvis').xmat.reshape(3,3)
                yaw=float(np.arctan2(local[1,0],local[0,0]))
                if getattr(self,'walk_yaw0',None) is None:
                    self.walk_yaw0=yaw
                self.rot=rz(yaw-self.walk_yaw0)
            if docked and self.stage_age>2 and getattr(self,'look_ready',True):
                observed=self._observe_source()
                if not observed: self._fail('source_observation_missing');return
                self.rot=rz(observed['yaw'])
                height={'air_duct':.008,'sill_trim':-.008}.get(self.part_type,0.)
                self.pick=np.array(observed['xyz'])+self.rot@np.array([.023,-.008,height])
                self._goto('reach_pre')
        elif phase=='abandon_part':
            # Give up the current part. The arm holds the joint angles it had at the failure (set below), so no
            # hand target is read in a rack frame that may change under it. Open the hand standing still. Only if
            # the hand was inside a pocket, then step straight back, closed-loop on the odometry position, until
            # 0.25 m has been covered, the planner's free space ends, or 2.5 s have passed.
            hand=self.hand_start
            self.closure=min(self.closure,1-smooth(min(1,self.stage_age/.65)))
            self.cmd[:]=0.
            done=self.stage_age>1.1
            if done and getattr(self,'abandon_inside',False):
                here=np.asarray(self.nav.pose[:2],float)
                if self.abandon_from is None:self.abandon_from=here.copy()
                covered=float(np.linalg.norm(here-self.abandon_from))
                done=covered>=.25 or self.stage_age>3.6 or not self.nav.map.free(here)
                if not done:self.cmd[:]=[-.12,0.,0.]
            if done:
                self.abandon_done=True
                q=np.empty(4);mujoco.mju_mat2Quat(q,(rz(self.map_yaw)@d.site_xmat[self.tool_id].reshape(3,3)).ravel())
                self.egress_quat=q if q[0]>=0 else -q
                self._goto('return_to_aisle')
        elif phase=='return_to_aisle':
            u=smooth(min(self.stage_age/1.7,1.))
            hand=(1.-u)*self.hand_start+u*(self.pose_estimate+self.carry_relative)
            q=(1.-u)*self.egress_quat+u*np.array([1.,0.,0.,0.]);mat=np.empty(9)
            mujoco.mju_quat2Mat(mat,q/np.linalg.norm(q));self.rot=mat.reshape(3,3)
            if docked and self.stage_age>2.2:
                self.status='aisle_ready'
                self._goto('aisle_ready')
        elif phase=='reach_pre':
            hand=self._move_hand(self.pick+[-.215,0,.048],1.15)
            if self.stage_age>1.45 or self._arm_arrived_early(hand,1.15): self._goto('enter')
        elif phase=='enter':
            travel=np.clip(self.pose_estimate[0]+.20,0,.215)
            hand=self.pick+[-.215+travel,0,.048]
            if self.stage_age>3 and travel>.175: self._goto('reach')
        elif phase=='reach':
            hand=self._move_hand(self.pick,1.2)
            if self.stage_age>1.65 or self._arm_arrived_early(hand,1.20): self._goto('close')
        elif phase=='close':
            hand=self.pick
            self.closure=smooth(min(1,self.stage_age/.6))
            if self.stage_age>1.25:
                if not self._bilateral(): self._fail('no_pinch');return
                self._goto('lift')
        elif phase=='lift':
            hand=self._move_hand(self.pick+[0,0,.041],.75)
            if self.stage_age>1.0: self._goto('extract')
        elif phase=='extract':
            hand=self._move_hand(self.pick+[-.29,0,.042],2.6)
            if self.stage_age>3.3: self._goto('carry')
        elif phase=='carry':
            hand=self._carried_pose()
            if docked and self.stage_age>3 and getattr(self,'look_ready',True):
                pose=self._inspect_held()
                if not pose: self._fail('load_observation_missing');return
                self._placement_from_observation(pose)
                self.turn_attempts=0
                self._goto('orient_payload' if hasattr(self,'place_rotation') else 'preinsert')
        elif phase=='orient_payload':
            hand=self._move_hand(self._carried_pose(),1.20)
            self.target_frame_yaw_world=float(getattr(self.nav,'control_yaw_world',0.))
            u=smooth(min(self.stage_age/2.4,1.))
            q=(1.-u)*np.array([1.,0.,0.,0.])+u*self.turn_quat
            mat=np.empty(9);mujoco.mju_quat2Mat(mat,q/np.linalg.norm(q))
            self.rot=self.turn_start@mat.reshape(3,3)
            if self.stage_age>2.95:
                pose=self._inspect_held()
                if not pose:self._fail('orientation_unobserved');return
                degrees=self._placement_from_observation(pose)
                self.events.append(dict(t=round(d.time,3),event='measured_placement_orientation',error_deg=round(degrees,2)))
                if degrees<=15.:
                    self._goto('preinsert')
                elif self.turn_attempts<2:
                    self.turn_attempts+=1
                    self._goto('orient_payload')
                else:self._fail('orientation_not_reached');return
        elif phase=='preinsert':
            hand=self._move_hand(self.place+[-.29,0,self.entry_lift],1.2)
            if self.stage_age>1.65 or self._arm_arrived_early(hand,1.20): self._goto('insert')
        elif phase=='insert':
            advance=np.clip(self.pose_estimate[0]+.27,0,.29)
            if hasattr(self,'place_rotation'):
                # The arm can complete the last few centimetres while the feet
                # approach. Avoid a long suspended dwell on a partially inserted
                # thin part; verify the sensed wrist arrived before lowering.
                reach=.045*smooth(min(self.stage_age/3.,1.))
                advance=min(.29,advance+reach)
            hand=self.place+[-.29+advance,0,self.entry_lift]
            wrist_close=(not hasattr(self,'place_rotation') or
                         np.linalg.norm(self._in_map(d.site_xpos[self.tool_id])-hand)<.042)
            if self.stage_age>3.65 and advance>.267 and wrist_close:self._goto('lower')
            elif getattr(self,'bounded_insert',False) and self.stage_age>7.:
                # The insert phase had no time limit. In registered orders the robot stayed in it for 10-19 s at the
                # bottom-row hatch pockets without the wrist arriving, stepping in place until the blind-travel
                # bound declared the signs lost and the order ended. Give the part up after 7 s (normal: 3.65 s),
                # while the robot still knows where it is.
                self._fail('insert_not_completed');return
        elif phase=='lower':
            hand=self._move_hand(self.place+[0,0,.003],.75)
            if not getattr(self,'release_arrival_check',False):
                if self.stage_age>1.: self._goto('open')
            elif self.stage_age>1.:
                # (stock-arrive-ew) The hand used to open after a fixed second. Replayed from sensors alone, the
                # controller's own hand error (forward kinematics from the encoders, in its map) at that moment
                # was 8-9 mm (quartiles 6-12) for parts that seated, and over 20 mm for 6 of 7 dropped pillars,
                # 11 of 14 dropped back doors and 10 of 14 back doors left crooked. Open only once the sensed hand
                # is close to the release point (threshold and wait below); otherwise give the
                # part up as not placed.
                miss=float(np.linalg.norm(self._in_map(d.site_xpos[self.tool_id])-(self.place+[0,0,.003])))
                self.release_miss=miss
                # (stock-arrive2-ex, after review) 20 mm rather than 16: 4 of 113 seated parts were over 20 mm in the
                # replays, more over 16. The wait ends at 3 s so that insertion (at most 7 s) plus lowering stays
                # inside the 11 s the robot may go without seeing a sign. The sensed error is logged either way.
                if miss<.020:
                    self.events.append(dict(t=round(self.clock,3),event='release_position_reached',miss_mm=round(miss*1000,1),waited_s=round(self.stage_age-1.,2)))
                    self._goto('open')
                elif self.stage_age>3.:
                    self.events.append(dict(t=round(self.clock,3),event='release_position_missed',miss_mm=round(miss*1000,1)))
                    self._fail('release_position_not_reached');return
        elif phase=='open':
            # With the flange grasp the middle finger is still on the hatch while the fingers open; a hand that
            # retreats 25 mm during that time drags the part 40-55 mm toward the pocket mouth (scorer-side traces).
            still=getattr(self,'still_flange_release',False) and not getattr(self,'block_pinch',True)
            hand=self._move_hand(self.place+[0. if still else -.025,0,.003],.7)
            self.closure=1-smooth(min(1,self.stage_age/.65))
            if self.stage_age>.95: self._goto('withdraw')
        elif phase=='withdraw':
            clear=self.place+[-.29,-.025,.065]
            still=getattr(self,'still_flange_release',False) and not getattr(self,'block_pinch',True)
            if still and self.stage_age>=1.6 and not getattr(self,'clear_view_withdrawal',False):
                hand=clear
            elif still and self.stage_age<1.6:
                # The open index and middle fingers lie under the hatch flange. The straight path to the clear
                # point rises 65 mm and carries the part out on the fingers (scorer-side trace). Back out level
                # for 120 mm first, then rise.
                level=self.place+np.array([-.12,0.,.003])
                if self.stage_age<.7:
                    hand=self.place+np.array([0.,0.,.003])+smooth(self.stage_age/.7)*np.array([-.12,0.,0.])
                else:
                    hand=level+smooth((self.stage_age-.7)/.9)*(clear-level)
            elif not getattr(self,'clear_view_withdrawal',False):
                hand=self._move_hand(clear,2.6)
            elif self.stage_age<1.6 or ('wrist' in getattr(self,'cameras',()) and self.target_slot//5==0):
                # Top row with a wrist camera: keep the open hand facing the pocket, where that
                # camera sees the released part; the head camera cannot see this row.
                hand=self._move_hand(clear,1.6)
            else:
                # Out of the pocket. Swing the open hand down and aside so it does not
                # stand between the head camera and the released part during the check.
                v=smooth(min(1.,(self.stage_age-1.6)/1.3))
                hand=clear+v*np.array([0.,-.14,-.15])
            if self.stage_age>3.1:
                self.status='complete'
                self._goto('finished')
        self._leg(self.cmd)
        self.target_hand=np.array(hand)
        self._arm_reset_update(phase,goal)
        if phase=='abandon_part' and self.phase in ('abandon_part','return_to_aisle'):
            self.targetq[self.arm_a]=self.abandon_arm
        elif (getattr(self,'stow_empty_arm',False) and phase=='walk_to_source' and self.phase=='walk_to_source'
              and self.stowed_arm is not None and np.linalg.norm(self.pose_estimate[:2]-goal)>.35):
            # Empty-handed and still away from the rack: bring the arm to its rest pose instead of holding the
            # carry pose 0.26 m in front of the pelvis. With the arm out front the walker leans back about 10
            # degrees and makes almost no headway forwards (replayed 15-part orders).
            self.targetq[self.arm_a]+=np.clip(self.stowed_arm-self.targetq[self.arm_a],-.03,.03)
        elif self.phase=='orient_payload' and phase!='orient_payload':
            self.targetq[self.arm_a]=self.turn_j0
        elif phase=='orient_payload' and self.phase=='preinsert':
            self.target_hand=self.hand_start.copy()
            self.targetq[self.arm_a]=d.qpos[self.arm_q].copy()
        elif phase=='orient_payload' and self.phase=='orient_payload':
            u=smooth(min(self.stage_age/2.4,1.))
            self.targetq[self.arm_a]=(1-u)*self.turn_j0+u*self.turn_j1
        else:
            self.targetq[self.arm_a]=self._ik(self._in_native(self.target_hand),rz(-self.map_yaw)@self.rot,self.targetq[self.arm_a])
        self.targetq[self.fing_a]=self._finger_targets()

    def _arm_reset_update(self,phase,goal):
        """(stock-armreset2-gc) Decide whether the reach solver returns the arm and waist to the start posture
        on this tick.

        One request per gap between two parts, raised 1.7 s into return_to_aisle (or on entering walk_to_source
        if that phase was skipped). It acts only on ticks when the finger encoders read open and odometry with
        the rack map puts the pelvis at least 0.65 m from both racks; otherwise it waits, and the normal solve
        runs. The solver clears the request when the posture is reached."""
        if not getattr(self,'reset_empty_arm',False) or self.stowed_arm is None:
            return
        handover=phase=='return_to_aisle' and self.phase=='walk_to_source'    # the tick the next part is selected
        if not handover and not (phase in ('return_to_aisle','walk_to_source') and self.phase==phase):
            self.arm_reset_active=False
            return
        if handover:
            return
        if phase=='return_to_aisle' and self.stage_age<1.7:
            self.arm_reset_active=False
            return
        gap=getattr(self,'order_index',0)+(phase=='return_to_aisle')
        if gap!=getattr(self,'arm_reset_gap',None):
            self.arm_reset_gap=gap
            self.arm_reset_pending=True
            self.arm_reset_from=self.clock
        fingers=np.abs(self.data.qpos[self.qadr[self.fing_a]])
        hand_open=bool(self.closure<.05 and np.max(fingers)<.12)    # rad; open fingers read under 0.02
        clear=False
        if self.nav:
            x,y=map(float,self.nav.pose[:2])
            clear=all(np.hypot(max(left-x,0.,x-right),max(bottom-y,0.,y-top))>=.65
                      for left,bottom,right,top in self.nav.map.boxes)
        self.arm_reset_active=bool(self.arm_reset_pending and hand_open and clear)

    def _finger_targets(self):
        """Finger joint targets. With staged_flange_closure the index and middle fingers close first and the
        thumb follows, so the thumb presses the flange against a backstop instead of swivelling it."""
        if (getattr(self,'staged_flange_closure',False) and self.phase=='close'
                and not getattr(self,'block_pinch',True)):
            fingers=smooth(min(1.,self.stage_age/.45))
            thumb=smooth(float(np.clip((self.stage_age-.40)/.55,0.,1.)))
            return self.hand_shut*np.r_[thumb,thumb,thumb,fingers,fingers,fingers,fingers]
        return self.closure*self.hand_shut

    def _contacts(self):
        m,d=self.model,self.data
        ab=d.contact.geom
        active=m.geom_bodyid[ab]==self.part_body
        selected=np.flatnonzero(active[:,0]|active[:,1])
        opposite=np.where(active[selected,0],ab[selected,1],ab[selected,0])
        pads={self.pad[g] for g in opposite if g in self.pad}
        floor_part=bool(np.any(opposite==self.floor))
        if hasattr(self,'target_support_geoms'):
            normals=d.contact.frame[selected,2]*np.where(active[selected,0],-1.,1.)
            shelf=any(g in self.target_support_geoms and nz>.17 for g,nz in zip(opposite,normals))
        else:shelf=bool(np.any(opposite==m.geom(self.target_rack+'_shelf').id))
        floor_a=ab[:,0]==self.floor
        floors=np.flatnonzero(floor_a|(ab[:,1]==self.floor))
        bodies=m.geom_bodyid[np.where(floor_a[floors],ab[floors,1],ab[floors,0])]
        feet={self.feet[link] for link in bodies if link in self.feet}
        falling=any(self.floor_robot_roots[link] and link not in self.feet for link in bodies)
        return pads,feet,shelf,falling,floor_part

    def _bilateral(self):
        pads=self._contacts()[0]
        return 'thumb' in pads and bool({'middle','index'} & pads)

    def step(self):
        if self.status!='running':return
        self._policy()
        if self.status!='running':return
        m,d=self.model,self.data
        if hasattr(self.step_fn,'control_cycle'):
            self.step_fn.control_cycle(self)
        else:
            for _ in range(10):
                torque=self.kp*(self.targetq-d.qpos[self.qadr])-self.kd*d.qvel[self.dadr]
                torque[self.upper]+=d.qfrc_bias[self.dadr[self.upper]]
                d.ctrl[:]=np.clip(torque,self.robot_limits[:,0],self.robot_limits[:,1])
                self.step_fn(m,d)
                audit=getattr(self,"_after_substep",None)
                if audit:audit()
        self.stage_age+=.02
        self.cycles+=1
        pads,feet,self.target_contact,falling,ground=self._contacts()
        self.drop|=ground
        panel_names=set()
        pairs=d.contact.geom
        fixture=self.fixture_mask[pairs]
        tracked=self.robot_geom_mask[pairs]|(m.geom_bodyid[pairs]==self.part_body)
        ids=np.flatnonzero((fixture[:,0]&tracked[:,1])|(fixture[:,1]&tracked[:,0]))
        for ci in ids:
            a,b=map(int,pairs[ci])
            if a in self.part_geoms or b in self.part_geoms:
                other=b if a in self.part_geoms else a
                if other in self.source_geoms or other in self.target_geoms:panel_names.add(m.geom(other).name)
            elif (a in self.source_geoms or a in self.target_geoms or b in self.source_geoms or b in self.target_geoms):
                other,fixture=(b,a) if a in self.source_geoms or a in self.target_geoms else (a,b)
                if m.geom_contype[other] & 17:
                    pair=(m.body(int(m.geom_bodyid[other])).name,m.geom(fixture).name)
                    self.robot_fixture_contacts.add(pair)
                    wrench=np.zeros(6)
                    mujoco.mj_contactForce(m,d,ci,wrench)
                    force=float(np.linalg.norm(wrench[:3]))
                    if force>self.peak_fixture_force.get(pair,{}).get('force_n',-1.):
                        self.peak_fixture_force[pair]=dict(phase=self.phase,t=round(d.time,3),force_n=force)
        self.passage.sample(self,panel_names)
        if self.nav and self.nav.valid:
            self.nav_errors.append(float(np.linalg.norm(self.nav.pose[:2]-d.qpos[:2])))
        for i in range(2):
            if i in feet:
                if self.contact_age[i]>.075:self.steps[i]+=1
                self.contact_age[i]=0.
            else:self.contact_age[i]+=.02
        self.min_pelvis=min(self.min_pelvis,float(d.qpos[2]))
        part=d.xpos[self.part_body]
        self.max_lift=max(self.max_lift,float(part[2]-self.initial[2]))
        if self.phase=='carry':
            self.carry_ticks+=1
            if pads:
                self.held_ticks+=1
                self.max_loaded_distance=max(self.max_loaded_distance,float(np.linalg.norm(part[:2]-self.initial[:2])) if hasattr(self,'target_world') else float(abs(part[1]-self.initial[1])))
        if hasattr(self,'target_world') and pads and getattr(self,'proved',False):
            self.max_loaded_distance=max(self.max_loaded_distance,float(np.linalg.norm(part[:2]-self.initial[:2])))
        if d.qpos[2]<.52 or falling:self._fail('fall')
        elif ground:self._fail('dropped')
        elif d.time-self.order_start_time>self.order_timeout:self._fail('timeout')

    def summary(self):
        m,d=self.model,self.data
        at=d.xpos[self.part_body]
        goal=np.asarray(getattr(self,'target_world',self.dest))
        err=float(np.linalg.norm(at-goal))
        released=not self._contacts()[0]
        stationary=float(np.linalg.norm(d.qvel[m.joint(self.part_name+'_free').dofadr[0]:][:3]))
        requested_distance=(float(np.linalg.norm(goal[:2]-self.initial[:2])) if hasattr(self,'target_world')
                            else abs(self.target_y-self.source_y))
        passed=bool(self.status=='complete' and released and self.target_contact and err<.05 and stationary<.025
                    and self.max_loaded_distance>requested_distance-.16 and self.loaded_footfalls
                    and min(self.loaded_footfalls)>2 and self.max_lift>.02 and self.min_pelvis>.52 and not self.drop)
        orientation={}
        if hasattr(self,'place_rotation'):
            want=rz(getattr(self,'target_frame_yaw_world',0.))@self.place_rotation
            actual=d.xmat[self.part_body].reshape(3,3)
            delta=float(np.rad2deg(np.arccos(np.clip((np.trace(want.T@actual)-1.)*.5,-1.,1.))))
            tilt=float(np.rad2deg(np.arcsin(min(1.,abs(actual[2,2])))))
            vel=int(m.joint(self.part_name+'_free').dofadr[0])
            angular=float(np.linalg.norm(d.qvel[vel+3:vel+6]))
            orientation=dict(final_orientation_error_deg=delta,final_edge_tilt_from_vertical_deg=tilt,
                             final_part_angular_speed_rad_s=angular,edge_seating_test=dict(max_pose_error_deg=20.,
                             max_edge_tilt_deg=15.,max_rest_angular_rad_s=.15))
            passed=bool(passed and delta<=20. and tilt<=15. and angular<.15)
        passage=self.passage.result()
        return dict(**orientation,success=passed,clean_success=bool(passed and passage['cleared_both_openings']),
                    requested_transport_m=requested_distance,
                    robot_fixture_contacts=[list(x) for x in sorted(self.robot_fixture_contacts)],
                    peak_single_contact_forces=[dict(body=k[0],fixture=k[1],**v) for k,v in sorted(self.peak_fixture_force.items())],
                    status=self.status,final_phase=self.phase,t=round(d.time,3),part=self.part_type,
                    part_xyz_m=at.tolist(), error_m=err,part_rest_speed_m_s=stationary,
                    final_pads_released=released,target_shelf_contact=self.target_contact,
                    part_dropped=self.drop,minimum_pelvis_m=self.min_pelvis,
                    foot_landings=self.steps.tolist(),max_part_lift_m=self.max_lift,
                    max_loaded_y_distance_m=self.max_loaded_distance if not hasattr(self,'target_world') else None,
                    max_loaded_horizontal_displacement_m=self.max_loaded_distance,
                    carry_observations_with_pad=self.held_ticks,carry_observations=self.carry_ticks,
                    source_slot=self.source_slot,target_slot=self.target_slot,seed=self.seed,
                    events=self.events,backend='MuJoCo native' if self.step_fn is mujoco.mj_step else type(self.step_fn).__name__,
                    gait='Unitree RL Gym G1 recurrent policy',loaded_foot_landings=self.loaded_footfalls,
                    passage=passage,
                    navigation=dict(mode='AprilTag RGB, stance-foot odometry and surveyed map' if self.nav else 'simulator base pose ablation',
                                    optical_fixes=self.nav.fixes if self.nav else 0,
                                    camera_frames=self.nav.frames if self.nav else 0,
                                    lateral_pose_p95_m=float(np.percentile(self.nav_errors,95)) if self.nav_errors else None))


def run(dest=RESULTS,part_type='air_duct',source_slot=1,target_slot=1,seed=0,verbose=False,use_navigation=False):
    dest=Path(dest);dest.mkdir(parents=True,exist_ok=True)
    sim=RackJob(part_type, source_slot,target_slot,seed,use_navigation=use_navigation)
    (dest/'scene.xml').write_text(sim.xml)
    rows=[];ph=[]
    cols=('time','qpos','ctrl')
    prev=None
    while sim.status=='running':
        d=sim.data
        rows.append([d.time,d.qpos.copy(),d.ctrl.copy()]);ph.append(sim.phase)
        if verbose and (sim.phase!=prev or sim.cycles%50==0):
            print(round(d.time,2),sim.phase,'base',np.round(d.qpos[:3],3),'part',
                  np.round(d.xpos[sim.part_body],3),'palm',np.round(d.site_xpos[sim.tool_id],3),
                  'goal',np.round(sim.target_hand,2) if sim.target_hand is not None else None,
                  'pads',sim._contacts()[0],flush=True)
        prev=sim.phase
        sim.step()
    rows.append([sim.data.time,sim.data.qpos.copy(),sim.data.ctrl.copy()]);ph.append(sim.phase)
    np.savez_compressed(dest/'trajectory.npz',**{key:np.asarray([row[i] for row in rows])
                        for i,key in enumerate(cols)},phase=np.asarray(ph))
    result=sim.summary()
    (dest/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2),flush=True)
    if sim.nav: sim.nav.close()
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,default=RESULTS)
    parser.add_argument('--part',default='air_duct',choices=tuple(PARTS))
    parser.add_argument('--source-slot',type=int,default=1,choices=range(3))
    parser.add_argument('--target-slot',type=int,default=1,choices=range(3))
    parser.add_argument('--seed',type=int,default=0)
    parser.add_argument('--verbose',action='store_true')
    parser.add_argument('--navigation',action='store_true')
    args=parser.parse_args()
    run(args.out,args.part,args.source_slot,args.target_slot,args.seed,args.verbose,args.navigation)
