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

    def __init__(self, model, orders, gait, models, sensor_profile, guarded_aisle=False,
                 reset_rack_velocity=False):
        from .onboard_vision import OnboardVision, surveyed_tag_corners
        self.model = model
        self.data = mujoco.MjData(model)
        self.kin = mujoco.MjData(model)
        self.odometry = Odometry()
        self.vision = OnboardVision()
        self.tags = surveyed_tag_corners()
        self.cameras = ('head','wrist') if sensor_profile=='head-wrist-rgbd' else ('head',)
        self.camera_frames = {}
        self.frame_stamps = {}
        self.part_exposure = None
        self.pending_optics = {}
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
        self.path_since_fix = 0.
        self.last_odom = None
        self.rejects = Counter()
        self.seen_lift = None
        self.clock = 0.
        self.guarded_aisle = guarded_aisle
        self.reset_rack_velocity = reset_rack_velocity or guarded_aisle
        self.velocity_station = None if guarded_aisle else self.nav.active_station
        tracker_type = AisleSonic
        if guarded_aisle:
            from .onboard_locomotion import GuardedAisleSonic
            tracker_type = GuardedAisleSonic
        self.tracker = tracker_type(self,models) if gait=='sonic-aisle' else None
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
        self.release_last_exposure = -np.inf
        self.rot = np.eye(3)
        self.closure = 0.
        self.order_start = self.clock
        self.turn_attempts = 0

    def _read_navigation_pose(self):
        self.pose_estimate = local(self.nav.active_station, self.odometry.pos)
        self.map_yaw = -self.nav.control_yaw_world
        if self.reset_rack_velocity and self.velocity_station != self.nav.active_station:
            # Previous local coordinates and integral trim belong to the other rack.
            self.previous_xy = self.pose_estimate[:2].copy()
            self.filtered_v.fill(0.)
            self.velocity_integral.fill(0.)
            self.velocity_station = self.nav.active_station

    def _in_native(self,point):
        return world(self.nav.active_station,point)

    def _in_map(self,point):
        return local(self.nav.active_station,point)

    def _view(self, around, prior):
        results = []
        self.part_exposure = None
        for name in self.cameras:
            frame = self.camera_frames.get(name)
            if frame is None:
                continue
            self.part_exposure = frame.timestamp
            camera = self.data.cam('g1_head_rgb' if name=='head' else 'grasp_face_depth')
            unit = self.orders[self.order_index].get('serial')
            pose = self.vision.locate_part(frame, camera.xpos.copy(), camera.xmat.reshape(3,3).copy(),
                                          self.part_type, around, prior, unit=unit)
            if pose is not None:
                self.fixes[name+'_part'] += 1
                self.fixes[name+'_'+self.vision.last_part_method] += 1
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

    def _check_lift(self):
        pose = self._inspect_held()
        if pose is not None and self.initial_object is not None and pose[0][2]-self.initial_object[2]>=.012:
            self.seen_lift = self.clock
            return True
        self._fail('lift_unverified_by_camera')
        return False

    def _goto(self,phase):
        if phase=='extract' and not self._check_lift():
            return
        d = self.data
        self.pending_optics.clear()
        self.stage_age = 0.
        self.phase_start = self.clock
        self.hand_start = self._in_map(d.site_xpos[self.tool_id])
        self.events.append(dict(t=round(self.clock,3),phase=phase))
        if phase=='reach_pre' and self.part_type!='lh_upper_b_pillar':
            self.pick = self._in_map(self.initial_object + self.measured_pick_rotation @ FLANGE_OFFSET)
            self.rot = self.measured_pick_rotation @ FLANGE_WRIST
        if phase=='carry':
            self.carry_wrist_body = d.body('pelvis').xmat.reshape(3,3).T @ d.site_xmat[self.tool_id].reshape(3,3)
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
        if reason in ('source_observation_missing','load_observation_missing','orientation_unobserved','lift_unverified_by_camera'):
            key = (self.order_index,self.phase,reason)
            since,exposures = self.pending_optics.setdefault(key,(self.clock,set()))
            if self.part_exposure is not None:
                exposures.add(self.part_exposure)
            waited = self.clock-since
            if waited < .8 or (len(exposures)<4 and waited<2.):
                self._leg(np.zeros(3))
                return
            self.events.append(dict(t=round(self.clock,3),event=reason,
                                    observation_wait_s=round(waited,3),distinct_exposures=len(exposures)))
            if len(exposures)<4:
                reason='camera_timeout_'+reason
        if self.status!='operator_required':
            self._record(False,reason)
        self.status = 'operator_required'
        self.phase = reason

    def _release_observation(self):
        """Return True/False when a new image measures a pose, None otherwise."""
        expected = world('target', self.dest)
        target_R = rz(YAW['target'])@self.place_rotation
        pose = self._view(expected,target_R)
        fresh = self.part_exposure is not None and self.part_exposure>self.release_last_exposure
        if fresh:
            self.release_last_exposure=self.part_exposure
        if fresh and pose is not None:
            p,r = pose
            err = np.rad2deg(np.arccos(np.clip((np.trace(target_R.T@r)-1)/2,-1,1)))
            if np.linalg.norm(p-expected)<.045 and err <= 20 and np.linalg.norm(p-self.data.site_xpos[self.tool_id])>.13:
                self.release_samples.append(p.copy())
                return True
            else:
                self.release_samples.clear()
                return False
        return None

    def _placement_stable(self):
        return len(self.release_samples)>=3 and np.max(np.linalg.norm(np.diff(self.release_samples[-3:],axis=0),axis=1))<.006

    def _verify(self):
        prev=self.release_last_exposure
        observed=self._release_observation()
        if self.release_last_exposure>prev and observed is None:
            self.release_samples.clear()
        if self._placement_stable():
            self._accept_release()
        elif self.stage_age>3.:
            self._fail('placement_unverified_by_camera')

    def _accept_release(self):
        self._record(True,'released_part_seen_in_requested_pocket')
        if self.order_index+1==len(self.orders):
            self.status='complete'
            self.phase='finished'
        else:
            self.egress_quat=quaternion(self.rot)
            if self.egress_quat[0]<0:self.egress_quat *= -1
            self._goto('return_to_aisle')

    def _run_task_policy(self):
        RackJob._policy(self)

    def update(self, sample, frames):
        self.clock = sample.time
        self.stage_age = self.clock - self.phase_start
        # Our hardware transport synchronizes image exposures and encoders. An
        # older frame would use the wrong head-to-rack transform as the G1 moves.
        self.camera_frames = {
            name: frame for name,frame in frames.items()
            if name in self.cameras and frame.timestamp is not None and
               abs(frame.timestamp-self.clock)<=1e-5 and
               frame.timestamp>self.frame_stamps.get(name,-np.inf)
        }
        self.frame_stamps.update({name:f.timestamp for name,f in self.camera_frames.items()})
        self.part_exposure = None
        d, m = self.data, self.model
        odom = self.odometry
        odom.update(sample, m, d, self.qadr, self.vadr)
        if self.last_odom is not None:
            self.path_since_fix += np.linalg.norm(odom.pos[:2]-self.last_odom)
        previous_yaw = np.arctan2(rotation(odom.quat)[1,0],rotation(odom.quat)[0,0])
        if 'head' in self.camera_frames:
            frame = self.camera_frames['head']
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
                    self.path_since_fix=0.
        d.qpos[:3],d.qpos[3:7] = odom.pos,odom.quat
        mujoco.mj_kinematics(m,d)
        mujoco.mj_comPos(m,d)
        mujoco.mj_camlight(m,d)
        self.nav.pose = np.r_[odom.pos[:2],np.arctan2(d.xmat[m.body('pelvis').id,3],d.xmat[m.body('pelvis').id,0])]
        self.last_odom=odom.pos[:2].copy()
        # At contact the rack lip can occlude the last tag while the feet hold
        # station. Bound both blind travel and elapsed dead-reckoning time.
        self.nav.lost = not self.nav.valid or self.clock-self.nav.last_fix>11. or self.path_since_fix>1.5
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
            self._verify()
        elif self.phase=='hold_for_localization':
            self._leg(np.zeros(3))
            if self.stage_age>=1:
                self._fail('head_localization_lost')
        elif self.status=='running':
            self._run_task_policy()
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

    def __init__(self,*args,sensor_profile='head-rgbd',gait='sonic-aisle',models=None,
                 inspection_recovery=False,serial_stock=False,posture_seating=False,
                 wide_hatch_cradle=False,guarded_aisle=False,reset_rack_velocity=False,
                 flush_serials=False,hatch_flange_clearance=False,metric_serials=False,
                 hatch_free_turn=False,use_encoder_arrival=False,backdoor_grip=False,
                 turn_through_insertion=False,hatch_lateral_release=False,mixed_workcell=False,
                 rack_relative_pillar_release=False,**kwargs):
        from .onboard_vision import OnboardImager
        self.sensor_profile = sensor_profile
        self.mixed_workcell = mixed_workcell
        self.rack_relative_pillar_release = rack_relative_pillar_release
        if rack_relative_pillar_release and not mixed_workcell:
            raise ValueError('Rack-relative pillar verification requires the common cart.')
        self.serial_stock = serial_stock
        self.flush_serials = flush_serials
        self.metric_serials = metric_serials
        if metric_serials and not flush_serials:
            raise ValueError("Metric serial fitting requires flush-label optics.")
        if flush_serials and not serial_stock:
            raise ValueError("Flush-label optics require an operator stock manifest.")
        self.posture_seating = posture_seating
        self.wide_hatch_cradle = wide_hatch_cradle
        self.hatch_flange_clearance = hatch_flange_clearance
        self.hatch_free_turn = hatch_free_turn or turn_through_insertion
        self.turn_through_insertion = turn_through_insertion
        self.hatch_lateral_release = hatch_lateral_release
        self.backdoor_grip = backdoor_grip
        if hatch_flange_clearance and wide_hatch_cradle:
            raise ValueError('Select one receiving guide design for the hatch.')
        self.guarded_aisle = guarded_aisle
        self.reset_rack_velocity = reset_rack_velocity
        self.inspection_recovery = inspection_recovery or posture_seating
        if mixed_workcell and (not inspection_recovery or not serial_stock or flush_serials or
                               posture_seating or wide_hatch_cradle or hatch_flange_clearance):
            raise ValueError('The common cart requires serial stock and its family-specific fixtures and inspection skills.')
        kwargs['fixture_set']='shipment' if mixed_workcell else 'pilot'
        super().__init__(*args,**kwargs)
        self.nav.close()
        self.upper[:] = False
        self.imager = OnboardImager(self.model,sensor_profile)
        self.motor_bus = MotorBus(self.model)
        requested=[{k:o[k] for k in ('source','target','family')} for o in self.orders]
        if serial_stock:
            # The load manifest specifies which printed serial the operator ordered.
            for order in requested:
                order['serial']='part_%02d'%(order['source']+1)
        policy=OnboardPolicy
        if mixed_workcell:
            from .onboard_mixed import MixedShipmentPolicy
            policy=MixedShipmentPolicy
        elif posture_seating:
            from .onboard_seating import SeatingPolicy
            policy=SeatingPolicy
        elif inspection_recovery:
            from .onboard_recovery import InspectionPolicy
            policy=InspectionPolicy
        self.policy = policy(calibration_model(self.xml),tuple(requested),gait,
                             models or Path(__file__).parent/'.sonic-models',sensor_profile,
                             guarded_aisle=guarded_aisle,reset_rack_velocity=reset_rack_velocity)
        self.policy.measured_dwell = use_encoder_arrival
        self.policy.rack_relative_pillar_release = rack_relative_pillar_release
        if flush_serials:
            from .onboard_flush import FlushSerialVision
            self.policy.vision = FlushSerialVision(metric_depth=metric_serials)
        if self.hatch_free_turn:
            from .onboard_hatch_turn import enable_hatch_turn
            enable_hatch_turn(self.policy,through_insertion=turn_through_insertion)
        if backdoor_grip:
            from .onboard_trim_grip import enable_backdoor_grip
            enable_backdoor_grip(self.policy)
        if hatch_lateral_release:
            from .onboard_hatch_release import enable_hatch_lateral_release
            enable_hatch_lateral_release(self.policy)
        self.nav = self.policy.nav
        self.next_frame = 0.
        self.attempt_log = self.policy.attempt_log
        self.events = self.policy.events
        self.phase = self.policy.phase
        self.camera_captures = Counter()

    def _make_scene(self,*args):
        from .onboard_vision import prepare_onboard_scene
        xml = super()._make_scene(*args)
        if self.wide_hatch_cradle:
            from .onboard_fixture import install_wide_hatch_cradles
            xml=install_wide_hatch_cradles(xml,self.pocket_part_types)
        elif self.hatch_flange_clearance:
            from .onboard_fixture import clear_hatch_flange
            xml=clear_hatch_flange(xml,self.pocket_part_types)
        if self.sensor_profile == 'head-wrist-rgbd':
            from .wrist_mount import install_wrist_camera
            xml = install_wrist_camera(xml)
        if self.mixed_workcell:
            from .onboard_mixed import prepare_mixed_scene
            xml=prepare_mixed_scene(xml,self.stock,self.pocket_part_types)
        elif self.flush_serials:
            from .onboard_flush import prepare_flush_scene
            xml = prepare_flush_scene(xml,self.stock)
        else:
            xml = prepare_onboard_scene(xml,self.stock if self.serial_stock else None)
        root = ET.fromstring(xml)
        add_encoders(root)
        return ET.tostring(root,encoding='unicode')

    def control_tick(self):
        p = self.policy
        sample = self.motor_bus.read(self.data)
        frames = {}
        perception = p.phase in ('walk_to_source','close','lift','extract','carry','orient_payload',
                                 'withdraw','verify_placement','retry_backout','inspect_load')
        if self.inspection_recovery and p.phase in ('enter','reach'):
            perception = True
        # A transition can request a fresh exposure. All controller poses use an
        # image and FK from this same instant, including between periodic updates.
        need_pose = (bool(p.pending_optics) or
                     (p.phase=='verify_placement' and (self.posture_seating or
                      (self.mixed_workcell and p.part_type=='back_door_finisher'))) or
                     (p.phase in ('walk_to_source','carry') and p.nav.at_goal) or
                     (p.phase=='lift' and p.stage_age>=.96) or
                     (p.phase=='orient_payload' and p.stage_age>=2.9))
        last = getattr(self,'last_capture_time',-np.inf)
        if sample.time-last>=1/30-1e-7 and (sample.time>=self.next_frame-1e-6 or need_pose):
            self.last_capture_time = sample.time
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
                    mixed_workcell=self.mixed_workcell,rack_relative_pillar_release=self.rack_relative_pillar_release,
                    stock_optics_by_family=({'upper_hatch_finisher':'serial and visible raised marks',
                                             'back_door_finisher':'flush serial only',
                                             'lh_upper_b_pillar':'flush serial only'} if self.mixed_workcell else {}),
                    rack_velocity_reset=self.policy.reset_rack_velocity,
                    loaded_aisle_guard=self.policy.tracker.stats() if self.guarded_aisle and self.policy.tracker else None,
                    experimental_inspection=self.inspection_recovery,physical_serial_labels=self.serial_stock,
                    flush_serial_labels_only=self.flush_serials,raised_part_markers=not self.flush_serials,
                    metric_serial_pose=self.metric_serials,
                    waist_arm_seating=self.posture_seating,wide_hatch_cradle=self.wide_hatch_cradle,
                    hatch_flange_clearance=self.hatch_flange_clearance,
                    hatch_free_turn=self.hatch_free_turn,
                    turn_through_insertion=self.turn_through_insertion,
                    hatch_lateral_release=self.hatch_lateral_release,
                    backdoor_grip=self.backdoor_grip,
                    part_fixes=dict(self.policy.fixes), head_tag_fixes=self.nav.fixes,
                    last_tag_ids=self.nav.tag_ids, events=self.events, gait='sonic-aisle' if self.policy.tracker else 'unitree',
                    sonic_tracker_calls=self.policy.tracker.tracker.calls if self.policy.tracker else 0,
                    proprioception=['joint encoder position and velocity','pelvis gyroscope','pelvis accelerometer'],
                    motor_effort='calibrated robot-only model plus encoder PD',
                    robot_fk_bodies=self.policy.model.nbody,physical_bodies=self.model.nbody)

    def close(self):
        self.imager.close()
