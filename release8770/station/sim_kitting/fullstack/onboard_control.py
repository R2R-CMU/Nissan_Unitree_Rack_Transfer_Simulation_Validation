"""Robot-side rack controller and a separate MuJoCo hardware adapter.

The controller receives MotorSample and camera frames. Its private FK model has
only the G1. The physics plant, contacts, workpiece bodies, evaluator and random
seed are never passed to its methods.
"""
from collections import Counter
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from ..kitting_sim import KittingSim
from ..locomotion.aisle import Walk, HOME, KP, KD
from .compact_cell import YAW, cell, local, world
from .compact_job import CompactJob, FLANGE_FINGERS, FLANGE_OFFSET, FLANGE_WRIST, placement_rotation
from .compact_navigation import CompactNavigator, CompactRackMap
from .nissan_parts import NISSAN_PARTS
from .onboard_state import MotorBus, Odometry, add_encoders, calibration_model, quaternion, rotation
from .physics import ARM_JOINTS, HAND_ANGLES, LEG_JOINTS, RackJob, rz
from .sonic_transfer import AisleSonic


class MapNavigator:
    """Reuse the grid planner with tag/foot odometry as its only position input."""
    command = CompactNavigator.command

    def __init__(self, policy):
        self.job = policy
        self.d = policy.data
        self.map = CompactRackMap()
        self.pose = np.zeros(3)
        self.control_pose = np.zeros(3)
        self.control_yaw_world = 0.
        self.active_station = 'source'
        self.escaping = False
        self.escape_count = 0
        self.valid = False
        self.lost = True
        self.fixes = 0
        self.frames = 0
        self.tag_ids = []
        self.frame = None
        self.last_fix = -np.inf
        self.last_camera = -np.inf
        self.at_goal = False
        self.target_key = None
        self.route = []
        self.no_route = False
        # The original planner uses this flag to require a fresh fix at the rack.
        self.renderer = True

    def observe(self):
        # The controller ingests the synchronized hardware packet before planning.
        return

    def close(self):
        return


class OnboardPolicy:
    _leg = RackJob._leg
    _ik = KittingSim._ik
    _carried_pose = RackJob._carried_pose
    _plan_payload_turn = RackJob._plan_payload_turn
    _placement_from_observation = RackJob._placement_from_observation
    _move_hand = RackJob._move_hand
    _arm_arrived_early = RackJob._arm_arrived_early

    def __init__(self, model, orders, gait, models, sensor_profile):
        from .onboard_vision import OnboardVision, surveyed_tag_corners
        self.model = model
        self.data = mujoco.MjData(model)
        self.kin = mujoco.MjData(model)
        self.odometry = Odometry()
        self.vision = OnboardVision()
        self.tags = surveyed_tag_corners()
        self.cameras = ('head','wrist') if sensor_profile=='head-wrist-rgbd' else ('head',)
        self.camera_frames = {}
        self.order_index = 0
        self.orders = orders
        self.qadr = model.jnt_qposadr[model.actuator_trnid[:,0]]
        self.vadr = model.jnt_dofadr[model.actuator_trnid[:,0]]
        self.arm_a = np.array([model.actuator(n).id for n in ARM_JOINTS])
        self.arm_q = self.qadr[self.arm_a]
        self.arm_d = self.vadr[self.arm_a]
        self.limits = np.array([model.joint(n).range for n in ARM_JOINTS])
        self.limits[1,1] = min(self.limits[1,1], .4)
        self.leg_a = np.array([model.actuator(n).id for n in LEG_JOINTS])
        self.leg_q = self.qadr[self.leg_a]
        self.leg_d = self.vadr[self.leg_a]
        self.fing_a = np.array([model.actuator('right_hand_'+name+'_joint').id for name in HAND_ANGLES])
        self.tool_id = model.site('grasp_center').id
        self.kp, self.kd = np.zeros(model.nu), np.zeros(model.nu)
        for i in range(model.nu):
            n = model.actuator(i).name
            self.kp[i],self.kd[i] = (4.2,.052) if '_hand_' in n else (140,3.5) if 'wrist' in n else (420,13) if 'waist' in n else (330,9)
        self.kp[self.leg_a],self.kd[self.leg_a] = KP,KD
        self.walk = Walk()
        self.action = np.zeros(12,dtype=np.float32)
        self.targetq = np.zeros(model.nu)
        self.targetq[self.leg_a] = HOME
        for name, angle in [('left_shoulder_pitch_joint',.36),('left_elbow_joint',1.12),('left_shoulder_roll_joint',.12)]:
            self.targetq[model.actuator(name).id] = angle
        self.pose_estimate = np.zeros(3)
        self.previous_xy = np.zeros(2)
        self.filtered_v = np.zeros(2)
        self.velocity_integral = np.zeros(3)
        self.cmd = np.zeros(3)
        self.carry_relative = np.array([.26,-.16,.205])
        self.carry_wrist_body = np.eye(3)
        self.map_yaw = 0.
        self.nav = MapNavigator(self)
        self.target_dock_lateral = .215
        self.status = 'running'
        self.phase = 'localize'
        self.stage_age = 0.
        self.phase_start = 0.
        self.order_start = 0.
        self.closure = 0.
        self.target_hand = None
        self.rot = np.eye(3)
        self.hand_start = np.zeros(3)
        self.retries = 0
        self.events = []
        self.attempt_log = []
        self.fixes = Counter()
        self.stowed_arm = None
        self.pose_anchor = None
        self.rejects = Counter()
        self.seen_lift = None
        self.clock = 0.
        self.tracker = AisleSonic(self,models) if gait=='sonic-aisle' else None
        if gait not in ('unitree','sonic-aisle'):
            raise ValueError('Choose unitree or sonic-aisle in onboard mode.')
        self._select()

    def _select(self):
        order = self.orders[self.order_index]
        self.source_slot = order['source']
        self.target_slot = order['target']
        self.part_type = order['family']
        self.source_y = cell('source',self.source_slot)[1]
        self.target_y = cell('target',self.target_slot)[1]
        self.place_rotation = placement_rotation(self.part_type)
        self.dest = cell('target',self.target_slot)
        # Nominal assembly recipe in each rack coordinate system from part drawings.
        offsets = {'lh_upper_b_pillar':(0.,.072), 'upper_hatch_finisher':(.036,.124), 'back_door_finisher':(0.,.077)}
        self.dest[[0,2]] += offsets[self.part_type]
        self.hand_shut = np.array(list(HAND_ANGLES.values())) if self.part_type=='lh_upper_b_pillar' else FLANGE_FINGERS.copy()
        self.entry_lift = .045
        self.pose_anchor = None
        self.initial_object = None
        self.retries = 0
        self.release_samples = []
        self.rot = np.eye(3)
        self.closure = 0.
        self.order_start = self.clock
        self.turn_attempts = 0

    def _read_navigation_pose(self):
        self.pose_estimate = local(self.nav.active_station, self.odometry.pos)
        self.map_yaw = -self.nav.control_yaw_world

    def _in_native(self,point):
        return world(self.nav.active_station,point)

    def _in_map(self,point):
        return local(self.nav.active_station,point)

    def _view(self, around, prior):
        results = []
        for name in self.cameras:
            frame = self.camera_frames.get(name)
            if frame is None:
                continue
            camera = self.data.cam('g1_head_rgb' if name=='head' else 'grasp_face_depth')
            pose = self.vision.locate_part(frame, camera.xpos.copy(), camera.xmat.reshape(3,3).copy(),
                                          self.part_type, around, prior)
            if pose is not None:
                self.fixes[name+'_part'] += 1
                results.append(pose)
                break
        return results[0] if results else None

    def _observe_source(self):
        nominal = cell('source',self.source_slot)
        nominal[2] += NISSAN_PARTS[self.part_type]['half'][2]
        pose = self._view(world('source',nominal), np.eye(3))
        if pose is None:
            return None
        pos, rot = pose
        self.initial_object = pos.copy()
        self.measured_pick_rotation = rot.copy()
        return dict(xyz=local('source',pos),yaw=np.arctan2(rot[1,0],rot[0,0]))

    def _inspect_held(self):
        tcp = self.data.site('grasp_center')
        r = tcp.xmat.reshape(3,3)
        if self.pose_anchor is None:
            center, prior = tcp.xpos.copy(), self.measured_pick_rotation
        else:
            offset,rotation_in_hand = self.pose_anchor
            center, prior = tcp.xpos + r@offset, r@rotation_in_hand
        pose = self._view(center,prior)
        if pose is not None:
            pos, rot = pose
            self.pose_anchor = (r.T@(pos-tcp.xpos), r.T@rot)
        return pose

    def _bilateral(self):
        # Dexterous hand encoders measure undertravel against a closed command.
        # This is a contact proxy. A visual rise must additionally certify grasp.
        q = self.data.qpos[self.qadr[self.fing_a]]
        residual = np.abs(self.closure * self.hand_shut - q)
        return bool(max(residual[:3])>.032 and max(residual[3:])>.032)

    def _goto(self,phase):
        d = self.data
        self.stage_age = 0.
        self.phase_start = self.clock
        self.hand_start = self._in_map(d.site_xpos[self.tool_id])
        self.events.append(dict(t=round(self.clock,3),phase=phase))
        if phase=='reach_pre' and self.part_type!='lh_upper_b_pillar':
            self.pick = self._in_map(self.initial_object + self.measured_pick_rotation @ FLANGE_OFFSET)
            self.rot = self.measured_pick_rotation @ FLANGE_WRIST
        if phase=='carry':
            self.carry_wrist_body = d.body('pelvis').xmat.reshape(3,3).T @ d.site_xmat[self.tool_id].reshape(3,3)
        elif phase=='extract':
            pose = self._inspect_held()
            if pose is None or self.initial_object is None or pose[0][2]-self.initial_object[2]<.012:
                self._fail('lift_unverified_by_camera')
                return
            self.seen_lift = self.clock
        elif phase=='orient_payload':
            self.turn_start = rz(self.map_yaw) @ d.site_xmat[self.tool_id].reshape(3,3)
            self.turn_end = self.rot.copy()
            self.turn_quat = quaternion(self.turn_start.T @ self.turn_end)
            if self.turn_quat[0]<0:self.turn_quat *= -1
            self._plan_payload_turn()
        elif phase=='finished':
            phase = 'verify_placement'
            self.status = 'running'
        elif phase=='aisle_ready':
            self.order_index += 1
            self._select()
            self.status='running'
            phase='walk_to_source'
        self.phase = phase

    def _record(self, success, reason):
        order = self.orders[self.order_index]
        self.attempt_log.append(dict(index=self.order_index, source=order['source'], target=order['target'],
                                     phase=self.phase, reason=reason, t=self.clock,
                                     duration_s=self.clock-self.order_start, measured_success=bool(success)))

    def _fail(self,reason):
        if self.status!='operator_required':
            self._record(False,reason)
        self.status = 'operator_required'
        self.phase = reason

    def _verify(self):
        expected = world('target', self.dest)
        target_R = rz(YAW['target'])@self.place_rotation
        pose = self._view(expected,target_R)
        if pose is not None:
            p,r = pose
            err = np.rad2deg(np.arccos(np.clip((np.trace(target_R.T@r)-1)/2,-1,1)))
            if np.linalg.norm(p-expected)<.045 and err <= 20 and np.linalg.norm(p-self.data.site_xpos[self.tool_id])>.13:
                self.release_samples.append(p.copy())
            else:
                self.release_samples.clear()
        if len(self.release_samples)>=3 and np.max(np.linalg.norm(np.diff(self.release_samples[-3:],axis=0),axis=1))<.006:
            self._record(True,'released_part_seen_in_requested_pocket')
            if self.order_index+1==len(self.orders):
                self.status='complete'
                self.phase='finished'
            else:
                self.egress_quat=quaternion(self.rot)
                if self.egress_quat[0]<0:self.egress_quat *= -1
                self._goto('return_to_aisle')
        elif self.stage_age>3.:
            self._fail('placement_unverified_by_camera')

    def update(self, sample, frames):
        self.clock = sample.time
        self.stage_age = self.clock - self.phase_start
        d, m = self.data, self.model
        odom = self.odometry
        odom.update(sample, m, d, self.qadr, self.vadr)
        previous_yaw = np.arctan2(rotation(odom.quat)[1,0],rotation(odom.quat)[0,0])
        self.camera_frames = frames
        if 'head' in frames:
            frame = frames['head']
            self.nav.frames += 1
            self.nav.last_camera = self.clock
            self.nav.frame = frame.rgb
            head = d.cam('g1_head_rgb')
            r = rotation(odom.quat)
            pos, ids = self.vision.localize(frame, r.T@(head.xpos-odom.pos), r.T@head.xmat.reshape(3,3),
                                            self.tags, r if self.nav.valid else None)
            self.nav.tag_ids = ids
            if pos is not None:
                if not self.nav.valid or np.linalg.norm(pos[:2]-odom.pos[:2]) < .40:
                    if not self.nav.valid:
                        odom.pos[:] = pos
                        odom.quat = quaternion(self.vision.last_world_from_base)
                        odom.last_feet = None
                    else:
                        odom.pos[:2] += .55*(pos[:2]-odom.pos[:2])
                        seen = self.vision.last_world_from_base
                        if seen is not None:
                            delta = np.arctan2(seen[1,0],seen[0,0])-previous_yaw
                            odom.quat = quaternion(rz(.25*np.arctan2(np.sin(delta),np.cos(delta)))@r)
                    self.nav.valid=True
                    self.nav.last_fix=self.clock
                    self.nav.fixes+=1
        d.qpos[:3],d.qpos[3:7] = odom.pos,odom.quat
        mujoco.mj_kinematics(m,d)
        mujoco.mj_comPos(m,d)
        mujoco.mj_camlight(m,d)
        self.nav.pose = np.r_[odom.pos[:2],np.arctan2(d.xmat[m.body('pelvis').id,3],d.xmat[m.body('pelvis').id,0])]
        self.nav.lost = not self.nav.valid or self.clock-self.nav.last_fix>4.
        if self.stowed_arm is None:
            self.stowed_arm=d.qpos[self.arm_q].copy()
            self.targetq[self.arm_a]=self.stowed_arm
        if self.clock-self.order_start>120.:
            self._fail('sensor_execution_timeout')
        elif self.clock>.5 and rotation(odom.quat)[2,2] < .58:
            self._fail('imu_tilt_limit')
        elif self.phase=='localize':
            self._leg(np.zeros(3))
            if self.nav.valid and self.clock>.3:
                self.previous_xy=odom.pos[:2].copy()
                self._goto('walk_to_source')
            elif self.clock>3.:
                self._fail('head_localization_unavailable')
        elif self.phase=='verify_placement':
            self._leg(np.zeros(3))
            if 'head' in frames:
                self._verify()
        elif self.phase=='hold_for_localization':
            self._leg(np.zeros(3))
            if self.stage_age>=1:
                self._fail('head_localization_lost')
        elif self.status=='running':
            RackJob._policy(self)
        # Gravity feedforward from robot-only FK, with no workpiece inertia or
        # real-world contact state. The plant servo uses motor PD only.
        mujoco.mj_comVel(m,d)
        nominal_bias = np.empty(m.nv)
        mujoco.mj_rne(m,d,0,nominal_bias)
        output = self.targetq.copy()
        upper = np.ones(m.nu,dtype=bool)
        upper[self.leg_a] = False
        output[upper] += np.clip(nominal_bias[self.vadr[upper]]/self.kp[upper],-.18,.18)
        return output


class OnboardJob(CompactJob):
    """Physical plant adapter. Only its sensor transport can read the world."""

    def __init__(self,*args,sensor_profile='head-rgbd',gait='sonic-aisle',models=None,**kwargs):
        from .onboard_vision import OnboardImager
        self.sensor_profile = sensor_profile
        kwargs['fixture_set']='pilot'
        super().__init__(*args,**kwargs)
        self.nav.close()
        self.upper[:] = False
        self.imager = OnboardImager(self.model,sensor_profile)
        self.motor_bus = MotorBus(self.model)
        self.policy = OnboardPolicy(calibration_model(self.xml),
                                   tuple({k:o[k] for k in ('source','target','family')} for o in self.orders),
                                   gait, models or Path(__file__).parent/'.sonic-models', sensor_profile)
        self.nav = self.policy.nav
        self.next_frame = 0.
        self.attempt_log = self.policy.attempt_log
        self.events = self.policy.events
        self.phase = self.policy.phase
        self.camera_captures = Counter()

    def _make_scene(self,*args):
        from .onboard_vision import prepare_onboard_scene
        xml = super()._make_scene(*args)
        root = ET.fromstring(prepare_onboard_scene(xml))
        add_encoders(root)
        return ET.tostring(root,encoding='unicode')

    def control_tick(self):
        p = self.policy
        sample = self.motor_bus.read(self.data)
        frames = {}
        perception = p.phase in ('walk_to_source','close','lift','carry','orient_payload','verify_placement')
        # A transition can request a fresh exposure. All controller poses use an
        # image and FK from this same instant, including between periodic updates.
        need_pose = (p.phase=='walk_to_source' and p.nav.at_goal) or (p.phase=='lift' and p.stage_age>=.96) or (p.phase=='carry' and p.nav.at_goal) or (p.phase=='orient_payload' and p.stage_age>=2.9)
        if sample.time >= self.next_frame-1e-6 or need_pose:
            frames['head'] = self.imager.capture(self.data,'head')
            self.camera_captures['head'] += 1
            if perception and 'wrist' in p.cameras:
                frames['wrist'] = self.imager.capture(self.data,'wrist')
                self.camera_captures['wrist'] += 1
            self.next_frame = sample.time+.12
        self.targetq[:] = p.update(sample,frames)
        self.kp[:], self.kd[:] = p.kp,p.kd
        self.phase,self.order_index,self.stage_age,self.status = p.phase,p.order_index,p.stage_age,p.status
        self.part_name = self.orders[self.order_index]['unit']
        self.part_type = self.orders[self.order_index]['family']
        self.part_body = self.body_ids[self.part_name]
        self.part_geoms = set(np.flatnonzero(self.model.geom_bodyid==self.part_body))
        self.final_evaluated = self.status in ('complete','operator_required')
        self.cycles += 1

    def vision_evidence(self):
        return dict(profile=self.sensor_profile,camera_captures=dict(self.camera_captures),
                    part_fixes=dict(self.policy.fixes), head_tag_fixes=self.nav.fixes,
                    last_tag_ids=self.nav.tag_ids, events=self.events, gait='sonic-aisle' if self.policy.tracker else 'unitree',
                    sonic_tracker_calls=self.policy.tracker.tracker.calls if self.policy.tracker else 0,
                    proprioception=['joint encoder position and velocity','pelvis gyroscope','pelvis accelerometer'],
                    motor_effort='calibrated robot-only model plus encoder PD',
                    robot_fk_bodies=self.policy.model.nbody,physical_bodies=self.model.nbody)

    def close(self):
        self.imager.close()
