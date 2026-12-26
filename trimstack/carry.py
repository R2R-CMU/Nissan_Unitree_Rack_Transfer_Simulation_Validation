"""Policy-side transfer after a verified hold (simulation development only).

Starts when the Pick reaches 'visual lift confirmation required' and keeps the part in the right hand:
  1. The right arm and hand keep the Pick's own final targets and gains (gravity feedforward from the hold,
     PD on encoders and rates). The navigation skill's arm holding is not used for these joints.
  2. The legs and waist come from the SONIC skill of the navigation mission, seeded from the nominal source dock
     (design data) and the integrated pelvis IMU. Leg 2 runs: step back, turn -90, walk to the destination y,
     turn +90, destination approach to D01 on head depth.
  3. At the destination dock the controller reports 'docked with part' and stops. Insertion is not part of this file.

Inputs: joint encoders, joint rates, pelvis gyro and accelerometer, head depth (540x960, decimated 2x to the
navigation resolution), and the design data. Never simulator truth.
"""
import json
import math
import os
from . import run_record as _run_record
from . import waist_law as WL

import mujoco as mj
import numpy as np

from .motion import observe_qpos
from .navigation import Mission as NavMission, MissionSkill, STEP_BACK_LEG1_M, STAND_S, HALF_PI, rack_front_gap, SEQ_ON as _SEQ_ON
from . import locomotion
from . import navigation as _nav
from . import window_band as _wb
from . import grip as grip_law
from . import transfer_place as tplace
from .unloaded_dock import rack_front as _rack_front
from . import place_base_gate as pbg
from .motion import _model as _approach_model
from .locomotion import VIS_LEAD
from .unloaded import sonic

HOLD_REASON = 'visual lift confirmation required'
ARM_WORDS = ('shoulder', 'elbow', 'wrist', '_hand_')


PLAN_DUMP = os.environ.get('TRIM_PLACE_PLAN_DUMP', '')   # DIAGNOSTIC, default off: planner inputs pickled once per plan
DEST_FIT_IMU_YAW = os.environ.get('TRIM_DEST_FIT_IMU_YAW', '0') == '1'   # DEVELOPMENT, default off: placement dest fit uses the policy's own attitude (yaw included)
STAND_HEADING_HOLD = os.environ.get('TRIM_STAND_HEADING_HOLD', '0') == '1'   # DEVELOPMENT, default off: placement stand faces the dock-ready heading
STAND_TEST_S = float(os.environ.get('TRIM_CARRY_STAND_TEST', '0'))   # drift isolation experiment (default off)
CARRY_STEP_SPEED = float(os.environ.get("TRIM_CARRY_STEP", ".20"))  # m/s, visual step back (navigation: BACK_SPEED 0.20). Experiment knob.


# Outer velocity loop on the visual step back (experiment, default off: TRIM_CARRY_PI=1).
# Sensor-only estimate: rate of change of the head-depth rack-front range (never sim base velocity).
# PI on (target - estimate) adds to a feed-forward speed; the integral is frozen when the command saturates.
PI_ON = os.environ.get('TRIM_CARRY_PI', '0') == '1'
PI_TGT = float(os.environ.get('TRIM_PI_TGT', '0.30'))
PI_KP = float(os.environ.get('TRIM_PI_KP', '1.0'))
PI_KI = float(os.environ.get('TRIM_PI_KI', '0.5'))
PI_MAX = float(os.environ.get('TRIM_PI_MAX', '0.40'))
PI_WINDOW = 0.5
PI_LAT = os.environ.get('TRIM_CARRY_PI_LAT', '0') == '1'     # lateral and yaw-rate PI (sensor-only leg kinematics)
PI_KY = float(os.environ.get('TRIM_PI_KY', '1.0'))
PI_KIY = float(os.environ.get('TRIM_PI_KIY', '0.5'))
PI_LPF = float(os.environ.get('TRIM_PI_LPF', '1.0'))
PI_YMAX = float(os.environ.get('TRIM_PI_YMAX', '0.15'))
PI_KW = float(os.environ.get('TRIM_PI_KW', '0.5'))
PI_KIW = float(os.environ.get('TRIM_PI_KIW', '0.2'))
PI_WMAX = float(os.environ.get('TRIM_PI_WMAX', '0.20'))



class CarryStepSkill(MissionSkill):
    """Skill for the carry: the visual step back uses CARRY_STEP_SPEED, or the PI velocity loop when enabled."""

    def _pi_command(self, p):
        st = self.__dict__.setdefault('_pi', dict(hist=[], I=0., last_t=None, log=[]))
        t = float(self.t)
        r = p.get('r')
        if r is not None and (not st['hist'] or st['hist'][-1][1] != r):
            st['hist'].append((t, float(r)))
            st['hist'] = st['hist'][-20:]
        est = None
        if len(st['hist']) >= 2:
            t_now, r_now = st['hist'][-1]
            old = [h for h in st['hist'] if t_now - h[0] >= PI_WINDOW]
            ref = old[-1] if old else st['hist'][0]
            if t_now - ref[0] > 1e-6:
                est = (r_now - ref[1]) / (t_now - ref[0])   # + when walking backward
        if est is None:
            est = CARRY_STEP_SPEED
        dt = 0. if st['last_t'] is None else max(0., t - st['last_t'])
        st['last_t'] = t
        e = PI_TGT - est
        raw = PI_TGT + PI_KP * e + PI_KI * st['I']
        cmd = float(np.clip(raw, 0., PI_MAX))
        if cmd == raw:                       # anti-windup: integrate only when not saturated
            st['I'] = float(np.clip(st['I'] + e * dt, -2., 2.))
        st['log'].append([round(t, 3), round(cmd, 4), round(est, 4), round(st['I'], 4), round(float(r) if r is not None else -1, 4)])
        return cmd

    def block(self, joints, rates, gyro, accel, t_end, override=None, depth=None):
        # Keep the block's sensor inputs for the sensor-only leg-kinematic estimate used by the PI.
        self._io = (np.asarray(joints, float).copy(), np.asarray(rates, float).copy(), np.asarray(gyro[-1], float).copy())
        return super().block(joints, rates, gyro, accel, t_end, override=override, depth=depth)

    def _leg_velocity(self):
        """Body-frame base velocity from the stance ankle: v_body = -(J_stance qdot + omega x p_stance).
        Uses encoders and the pelvis IMU rate only (no sim base state)."""
        joints, rates, omega = self._io
        k = self.kin
        k.qpos[:] = 0.
        k.qpos[3] = 1.
        k.qpos[7:] = joints
        k.qvel[:] = 0.
        k.qvel[6:18] = rates[:12]
        mj.mj_kinematics(self.m, k)
        feet = k.xpos[self.feet].copy()
        s = int(np.argmin(feet[:, 2]))
        jacp = np.zeros((3, self.m.nv))
        mj.mj_jacBody(self.m, k, jacp, None, int(self.feet[s]))
        v_foot = jacp @ k.qvel
        return -(v_foot + np.cross(omega, feet[s]))

    def _lat_command(self, vy_est, wz_est):
        """PI on lateral velocity and yaw rate toward zero. Anti-windup by freezing the integral at saturation."""
        st = self.__dict__.setdefault('_lat', dict(Iy=0., Iw=0., last_t=None, fy=None, fw=None))
        t = float(self.t)
        dt = 0. if st['last_t'] is None else max(0., t - st['last_t'])
        st['last_t'] = t
        # First-order low-pass on the sensor estimates (PI_LPF=1 disables).
        a = PI_LPF if dt > 0 else 1.0
        st['fy'] = vy_est if st['fy'] is None else st['fy'] + a * (vy_est - st['fy'])
        st['fw'] = wz_est if st['fw'] is None else st['fw'] + a * (wz_est - st['fw'])
        vy_est, wz_est = st['fy'], st['fw']
        uy_raw = -(PI_KY * vy_est + PI_KIY * st['Iy'])
        uw_raw = -(PI_KW * wz_est + PI_KIW * st['Iw'])
        uy = float(np.clip(uy_raw, -PI_YMAX, PI_YMAX))
        uw = float(np.clip(uw_raw, -PI_WMAX, PI_WMAX))
        if uy == uy_raw:
            st['Iy'] = float(np.clip(st['Iy'] + vy_est * dt, -1., 1.))
        if uw == uw_raw:
            st['Iw'] = float(np.clip(st['Iw'] + wz_est * dt, -1., 1.))
        self.__dict__['_lat_log_last'] = (round(vy_est, 4), round(wz_est, 4), round(uy, 4), round(uw, 4))
        return uy, uw

    def _twist(self):
        p = self.prim
        if p is not None and p['kind'] == 'vis_back' and 'target_range' not in p and p.get('r0') is not None \
                and p['travel'] < p['distance'] - VIS_LEAD:
            if PI_ON:
                cmd = self._pi_command(p)
                uy, uw = 0., 0.
                if PI_LAT and getattr(self, '_io', None) is not None:
                    vb = self._leg_velocity()
                    uy, uw = self._lat_command(float(vb[1]), float(self._io[2][2]))
                    self._pi.setdefault('lat', []).append([round(float(self.t), 3), round(float(vb[0]), 4), round(float(vb[1]), 4), round(float(self._io[2][2]), 4), round(uy, 4), round(uw, 4)])
                return np.array([-cmd, uy, uw])
            return np.array([-CARRY_STEP_SPEED, 0., 0.])
        return super()._twist()


# Insertion base for D01 (design, from the insertion planner): the robot stands to the left of the slot so the right
# arm reaches in. The unloaded navigation dock (x -0.347, y -0.058) is too close with a part held forward.
INSERT_X = float(os.environ.get('TRIM_INSERT_X', '-0.51'))
INSERT_Y = float(os.environ.get('TRIM_INSERT_Y', '0.0725'))
STOP_SHIFT = float(os.environ.get('TRIM_TRANSIT_STOP_SHIFT') or '0.0')   # v11 runs set 0.03 (insertion map, not walk results)
# TRIM_TRANSIT_REST_AIM (default 0.0 = v15 behaviour): added to the no-back lateral stop point (y_stop) of every sideways leg, so the rest
# position moves by about the same amount. Parsed and checked at import; used only by the no-back transit branch. Bounded to +-0.20 m; a non-finite or out-of-range value
# stops the import.
REST_AIM = float(os.environ.get('TRIM_TRANSIT_REST_AIM') or '0.0')
if not (math.isfinite(REST_AIM) and abs(REST_AIM) <= 0.20): raise ValueError('TRIM_TRANSIT_REST_AIM must be finite and within +-0.20 m')
ONE_SPEC_PATH = os.environ.get('TRIM_ONE_SPEC') or None   # TRIM_ONE_NEW item 2: goal and window JSON (unset = current values)


LEG_MOVING_KINDS = ('lat_hold', 'range_move', 'range_back')      # result kinds of the moving items (trim_move reports range_move)
LEG_PLAN_KINDS = ('lat_hold', 'trim_move', 'range_trim', 'range_burst', 'range_move', 'range_check')   # plan items that still move or decide


def gate_position(nav, cont, odo):
    """Position for the stand at the gate: (position or None, further fields of the sensor feed). odo: the walking program's own position. Without TRIM_LEG_LOAD=1 it is passed on unchanged. With it: x of the program and
    y of the leg load, or None and the reason; the program's y never takes the place of a missing leg load. The gate reads the position once, after that the leg load is not calculated any more."""
    if (os.environ.get('TRIM_LEG_LOAD') or '0') != '1':
        return odo, {}
    skill = getattr(nav, 'skill', None)
    if getattr(cont, 'gate_open', None) is not None and getattr(skill, 'leg_load', None) is not None:
        skill.leg_load.stopped = True
    pos, why = skill.leg_load_position() if hasattr(skill, 'leg_load_position') else (None, 'no walking program')
    return pos, dict(odometry_note=why, program_xy=None if odo is None else [float(odo[0]), float(odo[1])])


def leg_done_gate(results, plan, act, stage):
    """Feet-gate trigger (pure). True when the transit legs, including any trim burst or continuation, have ended:
    an ok lat_hold exists, the last moving result is ok, no moving or deciding item is left in the plan, the stage has not
    failed, and the current action is a stand or the stage is done. Flags off, this equals the old rule (last result lat_hold)."""
    if stage == 'failed' or not results:
        return False
    if not any(r.get('kind') == 'lat_hold' and bool(r.get('ok')) for r in results):
        return False
    moving = [r for r in results if r.get('kind') in LEG_MOVING_KINDS]
    if not moving or not bool(moving[-1].get('ok')):
        return False
    if any(item and item[0] in LEG_PLAN_KINDS for item in (plan or [])):
        return False
    if stage == 'done':
        return True
    return act is not None and act[0] == 'stand'


def nobackup_legs(speeds, secs, insert_y, lead, floor, last_stand=2.0):
    """TRIM_TRANSIT_NOBACK plan after the first 2 s stand: per speed a timed lat_hold, then a 2 s stand; the final stand is
    last_stand (30 s by default with TRIM_INSERT_CONT, so it outlasts the take-over, the hold and the deadline). Pure: used by TransferMission.start."""
    legs = [('stand', 2.0)]
    for k, v in enumerate(speeds):
        legs += [('lat_hold', v, secs, insert_y + lead + STOP_SHIFT, floor), ('stand', last_stand if k == len(speeds) - 1 else 2.0)]   # STOP_SHIFT: v11 +0.03 (0 when unset)
    return legs


class TransferMission(NavMission):
    """Navigation mission that starts at leg 2 from a supplied dock state and stops at the destination dock."""

    carry = None                # set by Carry.__init__ (TRIM_DEST_RAMP_IN_HOLD installs the ramp hook from there)

    def __init__(self, root, weights, dest_slot='D01'):
        super().__init__(root, weights, dest_slot=dest_slot)
        self.stage = 'idle'

    def _held_roll(self):
        """The held left shoulder roll of this transfer (the carry's pick arm; None when the hold is off)."""
        pick = getattr(getattr(self, 'carry', None), 'pick', None)
        return getattr(getattr(pick, 'arm', None), 'left_roll', None)

    def _new_skill(self, quat, x_rack, y_rack, range_m, bias, joints):
        """Navigation's _new_skill with the carry skill class (same seeding)."""
        shared = self.ctrl if _nav.ONE_CONTROLLER else None
        skill = CarryStepSkill(self.root, self.weights, left_roll=self._held_roll(), shared=shared)
        if _nav.ONE_CONTROLLER:
            self.ctrl = skill.job      # TRIM_ONE_CONTROLLER: the carry's walk, dock hold and stands share one SONIC instance
        skill.noise_spec = self.noise_spec
        # Shared: attitude continuous with the walk (the estimate's bias is not a SONIC frame change); bias in last_bias.
        skill.quat = (np.asarray(shared.data.qpos[3:7], float).copy() if shared is not None
                      else np.asarray(quat, float).copy())
        skill.heading = float(np.arctan2(sonic.rotation(skill.quat)[1, 0], sonic.rotation(skill.quat)[0, 0]))
        skill.yaw_u = skill.heading
        skill.p = np.array([x_rack, y_rack], float)
        skill.anchor = None
        skill.stance = None
        skill.last_range = float(range_m)
        skill.last_bias = float(bias)
        skill.last_joints = np.asarray(joints, float).copy()
        if shared is None:
            skill.hold_arms()
        self.gyro_buf, self.accel_buf = [], []
        if TURN_WMAX_CARRY is not None:
            skill.turn_wmax = TURN_WMAX_CARRY          # this run's locomotion only (set once the skill exists)
        self.skill = skill
        return skill

    def start(self, quat, range_true, y, range_gate, joints):
        """range_true seeds the odometry x (-range). range_gate seeds the head-depth fit. The fit is acquired from
        about 0.5 m (ACQUIRE_RANGES), and the pick dock sits at 0.35 m, so the robot first steps back on odometry to
        the observe range (design data), where the visual step back starts. The S13 leg 2 starts there too."""
        if os.environ.get('TRIM_TRANSIT_NOBACK') == '1' and os.environ.get('TRIM_TRANSIT_TEST') == '1':
            floor = float(os.environ.get('TRIM_TRANSIT_NOBACK_FLOOR', '0.40'))
            if float(range_true) < floor + 0.05:
                raise ValueError('TRIM_TRANSIT_NOBACK: start range %.3f m is within 0.05 m of the floor %.2f m' % (float(range_true), floor))
        self._new_skill(quat, -float(range_true), float(y), float(range_gate), 0., joints)
        back = float(range_gate) - float(range_true)
        # Leg 2 without the S13 arm ramp: the arm and hand are held by the carry controller, not by ('arms',).
        self.plan = [('stand', STAND_S)] + ([('step_back_odo', back)] if back > .05 else []) + \
                    [('vis_back', STEP_BACK_LEG1_M), ('turn', -HALF_PI),
                     ('walk_to_y', INSERT_Y, -HALF_PI, 0.), ('turn', HALF_PI)]   # margin 0: full walk to the insertion y (navigation's default stops EARLY_STOP_M short)
        if os.environ.get('TRIM_TRANSIT_NOBACK') == '1' and os.environ.get('TRIM_TRANSIT_TEST') != '1':
            raise ValueError('TRIM_TRANSIT_NOBACK needs TRIM_TRANSIT_TEST=1')
        if os.environ.get('TRIM_TRANSIT_TEST') == '1' and os.environ.get('TRIM_TRANSIT_NOBACK') == '1':
            # TRIM_TRANSIT_NOBACK (default off): no odometry or visual step back. The sideways leg starts after a 2 s stand
            # from the carry; each leg is timed (TRIM_TRANSIT_NOBACK_S) and stops at the insertion y or at the range floor
            # (TRIM_TRANSIT_NOBACK_FLOOR, metres of odometry range) whichever comes first.
            speeds = [float(v) for v in os.environ.get('TRIM_TRANSIT_SPEEDS', '-0.40').split(',') if v.strip()]
            if not speeds or any(not (-0.60 <= v < 0.) for v in speeds): raise ValueError('TRIM_TRANSIT_SPEEDS: each speed in [-0.60, 0)')
            if STAND_TEST_S > 0: raise ValueError('transit no-back cannot combine with TRIM_CARRY_STAND_TEST')
            secs = float(os.environ.get('TRIM_TRANSIT_NOBACK_S', '10'))
            floor = float(os.environ.get('TRIM_TRANSIT_NOBACK_FLOOR', '0.40'))
            lead = float(os.environ.get('TRIM_TRANSIT_NOBACK_LEAD', '0.20'))   # coast after the zero command (S15 transit runs: 0.05 to 0.20 m)
            legs = [('stand', 2.0)]
            # TRIM_INSERT_CONT (S0-15): the LAST stand is TRIM_INSERT_STAND_S (30 s), longer than the take-over, the hold and the deadline, so navigation cannot reach
            # 'done' before the take-over or the FAILED end. Without the flag the plan is unchanged.
            # merge a0fb01e52: REST_AIM shifts the lateral stop point; it is added to the insertion y here (equal to INSERT_Y + lead + STOP_SHIFT + REST_AIM per leg)
            legs = nobackup_legs(speeds, secs, INSERT_Y + REST_AIM, lead, floor,
                                 last_stand=float(os.environ.get('TRIM_INSERT_STAND_S', '30')) if os.environ.get('TRIM_INSERT_CONT') else 2.0)
            self.plan = legs
            self.transit_test = True
        elif os.environ.get('TRIM_TRANSIT_TEST') == '1':
            # Sideways transit test (default off): from the vis_back step, two sideways legs toward the destination
            # (body right = -y), 3 s each, 2 s stands; each leg stops at the insertion y (never passes it).
            i = next(k for k, a in enumerate(self.plan) if a[0] == 'vis_back')     # prefix by content: no turn survives
            speeds = [float(v) for v in os.environ.get('TRIM_TRANSIT_SPEEDS', '-0.40,-0.60').split(',') if v.strip()]
            if not speeds: raise ValueError('TRIM_TRANSIT_SPEEDS is empty')
            if STAND_TEST_S > 0:
                raise ValueError('transit test cannot combine with TRIM_CARRY_STAND_TEST')
            legs = []
            for v in speeds:
                if not (-0.60 <= v < 0.): raise ValueError('TRIM_TRANSIT_SPEEDS: each speed in [-0.60, 0)')
                legs += [('lat_hold', v, 3.0, INSERT_Y), ('stand', 2.0)]
            self.plan = self.plan[:i + 1] + legs
            self.transit_test = True
        if STAND_TEST_S > 0:
            # Drift isolation (TRIM_CARRY_STAND_TEST=s, experiment, default off): SONIC stands in the carry posture for s
            # seconds with a zero velocity command, then the mission ends and the carry reports 'stand test complete'.
            self.plan = [('stand', STAND_TEST_S)]
        self.last_stand_s = self.plan[-1][1] if self.plan[-1][0] == 'stand' else None      # for stop_after_leg: the length that this plan gives its last stand
        self.stage = 'stand_test' if (STAND_TEST_S > 0 or getattr(self, 'transit_test', False)) else 'leg2_skill'   # transit test ends after its plan (no destination approach)   # 'stand_test' ends at the plan's end (no dest approach)
        return self._event('Carry leg 2 start')

    no_further_leg = False

    def stop_after_leg(self):
        """Grip watch: what moves now is finished, then the last stand (as long as that of the plan) follows: no further leg, no trim, no way back to the range. The step that navigation itself puts into the plan at the end of a leg goes, too (_advance)."""
        self.no_further_leg = True
        self._only_stand()

    def _only_stand(self):
        if self.stage in ('failed', 'done'):
            return
        if self.act is not None and self.act[0] == 'stand':
            self.act, self.plan = ('stand', self.act[1], self.last_stand_s), []
        else:
            self.plan = [('stand', self.last_stand_s)]

    def _advance(self, status, joints):
        super()._advance(status, joints)
        if self.no_further_leg:
            self._only_stand()

    def _start_dest(self):
        """Destination approach aimed at the insertion base: stop at the rack-front range for x = INSERT_X
        (visual range, as navigation's approach), lateral target INSERT_Y."""
        ev = super()._start_dest()
        from .left_rest import ref_hold_on, write_ref_roll     # TRIM_LEFT_REF_HOLD: the destination approach's own SONIC job (built with HOME)
        if ref_hold_on():
            write_ref_roll(self.dest.job, self.dest.m, self._held_roll())
        self.dest.goal = np.asarray(self.dest.goal, float).copy()
        self.dest.goal[0], self.dest.goal[1] = INSERT_X, INSERT_Y
        if _nav.DEST_WINDOW_BAND:
            # TRIM_DEST_WINDOW_BAND: aim at the centre of this grasp's reach band; the window is re-expressed in the aim coordinate.
            # The grasp is the carry's pick (this mission has no pick attribute; review M1).
            pick = getattr(getattr(self, 'carry', None), 'pick', None)
            grasp = (getattr(pick, 'candidate', None) or {}).get('id')
            d = _wb.derive(grasp) if grasp else None
            t_ev = round(float(self.dest.t), 3)
            if d is None:
                self.dest.retry_log.append(dict(t=t_ev, event='window band: no band for grasp %s, fixed range_tol' % grasp))
                self.band_record = dict(grasp=grasp, status='fixed range_tol', goal0=float(self.dest.goal[0]), band=None)
            else:
                c = d['centre']
                self.dest.goal[0] = INSERT_X - c
                self.dest.band = (d['ex_lo'] - c, d['ex_hi'] - c)
                if self.dest.band[1] > _nav.BRAKE_HOLD_X_M:
                    raise ValueError('TRIM_DEST_WINDOW_BAND: band upper edge above BRAKE_HOLD_X_M for %s' % grasp)
                # retry and done bound: a quarter of the band width (review: the done bound at the band edge stalls the retries)
                self.dest.retry_ex_m = (self.dest.band[1] - self.dest.band[0]) / 4.0
                self.band_record = dict(grasp=grasp, status='band', goal0=float(self.dest.goal[0]), band=[float(v) for v in self.dest.band],
                                        retry_ex_m=float(self.dest.retry_ex_m))
                self.dest.retry_log.append(dict(t=t_ev, event='window band', grasp=grasp, aim_offset=round(c, 4), band=[round(v, 4) for v in self.dest.band], retry_ex_m=round(self.dest.retry_ex_m, 4)))
        # Experiment knobs (default = navigation's values): brake lead and creep speed of the visual approach.
        if os.environ.get('TRIM_DEST_BRAKE_LEAD'):
            self.dest.brake_lead = float(os.environ['TRIM_DEST_BRAKE_LEAD'])
        if os.environ.get('TRIM_DEST_CREEP_VX'):
            self.dest.CREEP_VX = float(os.environ['TRIM_DEST_CREEP_VX'])
        # Transfer dock gate (opt-in with the transfer): NAV3 brake hold, a stop that waits for the visual window
        # (|y - INSERT_Y| <= 30 mm, |yaw| <= 3 deg), up to DEST_RETRIES corrective micro-approaches before the corridor check.
        self.dest.brake_hold = os.environ.get('TRIM_DEST_BRAKE_HOLD', '1') == '1'
        if self.carry is not None:
            self.carry.install_ramp_hook(self.dest)   # TRIM_DEST_RAMP_IN_HOLD (no-op unless the flag is set)
        self.dest.LAT_GAIN = float(os.environ.get('TRIM_DEST_LAT_GAIN', '1.35'))
        self.dest.LAT_CLIP = float(os.environ.get('TRIM_DEST_LAT_CLIP', '0.135'))
        self.dest.TWF = os.environ.get('TRIM_DEST_TWF', '0') == '1'   # turn-walk-turn lateral correction (experiment)
        self.dest.TWF_DIR = -1.0 if os.environ.get('TRIM_DEST_TWF_DIR', '1').strip().startswith('-') else 1.0   # sign only
        self.dest.TWF_FORCE_LAT = float(os.environ.get('TRIM_DEST_TWF_FORCE_LAT', '0') or 0)   # test knob: forced dock correction
        self.dest.FWD_MIN = float(os.environ.get('TRIM_DEST_FWD_MIN', '0') or 0)   # test knob: retry forward speed floor
        self.dest.TWF_BACK_W = float(os.environ.get('TRIM_DEST_TWF_BACK_W', '0.42') or 0.42)   # back-turn rate cap (experiment)
        self.dest.TWF_CL = os.environ.get('TRIM_DEST_TWF_CL', '0') == '1'   # closed-loop walk on leg odometry (experiment)
        self.dest.STATION = os.environ.get('TRIM_DEST_STATION', '0') == '1'   # turns only at the 1.0 m station (experiment)
        self.dest.TWF_COMP = os.environ.get('TRIM_DEST_TWF_COMP', '0') == '1'   # walk target shifted by the expected back-turn translation (loaded gait model, p117-p138)
        self.dest.PP = os.environ.get('TRIM_DEST_PP', '0') == '1'   # pure-pursuit re-approach (experiment)
        self.dest.PULSE = os.environ.get('TRIM_DEST_PULSE', '0') == '1' or self.dest.PP   # pulse servo for the retry phase (experiment)
        self.dest.PULSE_MAX = int(os.environ.get('TRIM_DEST_PULSE_MAX', '10')) if self.dest.PULSE else 10
        self.dest.LAT_MIN = min(float(os.environ.get('TRIM_DEST_LAT_MIN', '0')), self.dest.LAT_CLIP)   # floor never above the clip
        self.dest.window = (float(os.environ.get('TRIM_DEST_WINDOW_Y', '0.03')), float(os.environ.get('TRIM_DEST_WINDOW_YAW', '0.0524')))
        if DOCK_ACCEPT_TIGHT:
            # Tight policy acceptance (experiment, default off): lateral 2 cm, yaw 1.5 deg, range 2 cm (same bounds as the placement gate).
            self.dest.window = (TIGHT_LAT_M, math.radians(TIGHT_YAW_DEG))
            self.dest.range_tol = TIGHT_RANGE_M
        if _nav.ONE_NEW and not os.environ.get('TRIM_DEST_CREEP_VX'):
            self.dest.CREEP_VX = _nav.ONE_CREEP_VX      # item 1 creep speed on the instance (the run record reads it)
        if _nav.ONE_NEW and not os.environ.get('TRIM_DEST_BRAKE_LEAD'):
            self.dest.brake_lead = _nav.ONE_STOP_DIST_M  # brake at the goal plus the stopping distance (start value 0.11 m)
        if ONE_SPEC_PATH:
            # TRIM_ONE_SPEC (item 2, opt-in on its own so both arms can share one goal file): goal and window from the JSON spec (strict schema; defaults equal the values above).
            if _nav.DEST_WINDOW_BAND:
                raise ValueError('TRIM_ONE_SPEC does not combine with TRIM_DEST_WINDOW_BAND')
            spec = _nav.read_one_spec(ONE_SPEC_PATH)
            self.dest.goal[0], self.dest.goal[1] = -spec['range_m'], spec['lateral_m']
            self.dest.window = (spec['tol_lat_m'], math.radians(spec['tol_yaw_deg']))
            self.dest.range_tol = spec['tol_range_m']
            self.dest.retry_log.append(dict(t=0., event='one spec', spec=spec))
            self.dest.retry_ex_m, self.dest.retry_yaw_rad = 0.015, 0.02   # retry servo follows the tight window
        self.dest.MAX_RETRIES = int(os.environ.get('TRIM_DEST_RETRIES', '2'))
        if _nav.ONE_NEW:
            self.dest.MAX_RETRIES = _nav.ONE_MAX_RETRIES     # TRIM_ONE_NEW (3): three retries, the walk-back attempts
        if DOCK_REAPPROACH:
            # Lateral re-approach (TRIM_DOCK_REAPPROACH, experiment, default off): the measured miss is lateral walk drift that
            # the close-range servo does not realise (NOTES, dock error source). Use the turn-walk-turn lateral correction on
            # the retry path, at most 2 attempts. Trigger is the lateral error above TWF_MIN_M (3 cm), from policy estimates only.
            self.dest.TWF = True
            self.dest.MAX_RETRIES = 2
        if DOCK_STEER:
            self.dest.STEER = True   # policy estimates only; the target heading blends to 0 over the last 0.3 m
        # Record only: the effective destination settings as a retry-log event (no value is changed).
        self.dest.retry_log.append(dict(t=round(float(self.dest.t), 3), event='settings', effective=_run_record.dest_effective(self.dest, _nav)))
        return ev

    def _dest_done(self, joints):
        # The destination dock ends the transfer. Leg 3 (return) is not part of this phase.
        self.stage = 'docked'
        return self._event('Destination dock ready')


def _ramp_flags_check():
    """TRIM_DEST_RAMP_IN_HOLD refuses to start when it cannot act (a silent no-op would hide a failed experiment)."""
    if not (TRANSFER_PLACE and tplace.LEFT_HOLD and pbg.REESTIMATE):
        raise ValueError('TRIM_DEST_RAMP_IN_HOLD needs TRIM_TRANSFER_PLACE, TRIM_PLACE_LEFT_HOLD and TRIM_PLACE_REESTIMATE')
    if os.environ.get('TRIM_DEST_BRAKE_HOLD', '1') != '1':
        raise ValueError('TRIM_DEST_RAMP_IN_HOLD needs TRIM_DEST_BRAKE_HOLD=1')
    if _SEQ_ON:
        raise ValueError('TRIM_DEST_RAMP_IN_HOLD and TRIM_DOCK_SEQ are exclusive (the sequenced law has no brake hold)')


def _window_band_flags_check():
    """TRIM_DEST_WINDOW_BAND (NOTES 39p) refuses the flag combinations it cannot honour, and the mapping assumptions it uses.
    No-op when the flag is off."""
    if not _nav.DEST_WINDOW_BAND:
        return
    if _nav.ABOVE_ON:
        raise ValueError('TRIM_DEST_WINDOW_BAND and TRIM_DOCK_ABOVE_THRESHOLD are exclusive (the band replaces the window test)')
    if DOCK_ACCEPT_TIGHT:
        raise ValueError('TRIM_DEST_WINDOW_BAND and TRIM_DOCK_ACCEPT_TIGHT are exclusive (the band ignores the 2 cm range bound)')
    if INSERT_X != -0.51:
        raise ValueError('TRIM_DEST_WINDOW_BAND mapping assumes INSERT_X = -0.51 (got %r)' % INSERT_X)


class _RampHook:
    """TRIM_DEST_RAMP_IN_HOLD: carry's left-arm ramp (TRIM_PLACE_LEFT_HOLD state, self._left) started from the destination
    brake hold. The navigation calls start() on its first quiet tick and done() before dock-ready."""
    def __init__(self, carry):
        self.c = carry

    def _global(self, t_local):
        # navigation's dest clock is approach-local (dest.t = t - nav.dest_t0); the carry's ramp state is on the global clock
        return float(t_local) + float(self.c.nav.dest_t0)

    def start(self, t_local, joints):
        c = self.c
        tg = self._global(t_local)
        if c._left is None:
            c._left = dict(t0=tg, a0=np.asarray(joints, float)[15:22].copy(), a1=c.left_hold.copy())
            c._left_early = True     # as TRIM_PLACE_LEFT_EARLY: the readiness check waits for the dock
            c.events.append([round(tg - c.t_hold, 3), 'left arm to hold start (brake hold)'])
        c._left_ref(tg)

    def done(self, t_local):
        c = self.c
        return c._left is not None and tplace.left_hold_done(self._global(t_local), c._left['t0'])


def dest_fit_attitude(imu, roll, pitch, imu_yaw=False):
    """Attitude (wxyz) for the placement dest fit. Default: yaw-free from the IMU roll and pitch (unchanged).
    imu_yaw=True (TRIM_DEST_FIT_IMU_YAW): the policy's own IMU attitude, yaw included, normalised. Never truth."""
    if imu_yaw:
        q = np.asarray(imu, float)
        return q / np.linalg.norm(q)
    return tplace.level_quat(roll, pitch)


def quat_yaw(q):
    """Yaw (rad) of a wxyz quaternion (policy-side IMU state)."""
    w, x, y, z = np.asarray(q, float)
    return float(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def held_indices(m):
    """Actuator (motor) indices held by the Pick law: the right shoulder, elbow, wrist and hand, and the waist.
    The waist carries the held arm. Navigation's own waist target is zero and would move the part out of the hold."""
    out = []
    for i in range(m.nu):
        name = m.joint(m.actuator_trnid[i, 0]).name
        if ('right' in name and any(w in name for w in ARM_WORDS)) or 'waist' in name:
            out.append(i)
    return np.array(out, int)


POSTURE_S = float(os.environ.get('TRIM_CARRY_POSTURE_S') or '1.5')   # s, smooth ramp of the right arm and waist to the carry posture (experiment knob; unset = 1.5)
if not (np.isfinite(POSTURE_S) and POSTURE_S > 0):
    raise ValueError('TRIM_CARRY_POSTURE_S must be a finite positive number of seconds')
# Amendment 13 (experiment, default off): dock in-hand selection. Unset = the current dock estimate (unchanged).
DOCK_SELECTION = os.environ.get('TRIM_INHAND_DOCK_SELECTION') or None
if DOCK_SELECTION not in (None, '4l'):
    raise ValueError("TRIM_INHAND_DOCK_SELECTION must be unset or '4l'")
POSTURE_STEPS = 16       # waypoints for the gravity feedforward (arm model, Pick-style)
LEFT_TO_HOME = os.environ.get('TRIM_LEFT_HOME', '1') == '1'   # left shoulder, elbow, wrist ramp toward zero (experiment knob)
LEFT_WORDS = tuple(os.environ.get('TRIM_LEFT_WORDS', 'shoulder elbow wrist').split())   # experiment knob
# DEVELOPMENT, default off (TRIM_CARRY_TILT_GATE=1): the carry level gate uses the |pitch| tilt rule instead of the band.
CARRY_TILT_GATE = os.environ.get('TRIM_CARRY_TILT_GATE', '0') == '1'

# Tight dock acceptance (TRIM_DOCK_ACCEPT_TIGHT=1, experiment, default off): the navigation window and the placement gate
# both use lateral 2 cm, yaw 1.5 deg, range error 2 cm (rack-front fit, policy estimates only).
DOCK_ACCEPT_TIGHT = os.environ.get('TRIM_DOCK_ACCEPT_TIGHT', '0') == '1'
# DEVELOPMENT, default off (TRIM_PLACE_LEFT_EARLY=1, needs TRIM_PLACE_LEFT_HOLD and TRIM_PLACE_REESTIMATE): the left-arm
# ramp starts during the destination approach, so it finishes and the balance settles before dock-ready.
LEFT_EARLY = os.environ.get('TRIM_PLACE_LEFT_EARLY', '0') == '1'
TIGHT_LAT_M, TIGHT_YAW_DEG, TIGHT_RANGE_M = 0.02, 1.5, 0.02
DOCK_REAPPROACH = os.environ.get('TRIM_DOCK_REAPPROACH', '0') == '1'   # lateral re-approach on the dock retry path (default off)
DOCK_STEER = os.environ.get('TRIM_DOCK_STEER', '0') == '1'   # heading pure pursuit on the approach walk (experiment, default off)
RAMP_IN_HOLD = os.environ.get('TRIM_DEST_RAMP_IN_HOLD', '0') == '1'   # experiment (default off): left-arm ramp during the transfer brake hold; dock-ready waits for it
TICK_LOG = os.environ.get('TRIM_TICK_LOG', '0') == '1'   # per-tick command log, 50 Hz, logging only (default off)
# In-hand drift experiments (default off, unchanged when unset). TRIM_CARRY_SQUEEZE=s overdrives the finger targets
# past the closed hold by s times the open-to-closed span, applied at the start of the walk (the re-squeeze after the
# posture ramp). TRIM_CARRY_TURN_WMAX caps the turn yaw rate in the transfer (locomotion.TURN_WMAX).
SQUEEZE = float(os.environ.get('TRIM_CARRY_SQUEEZE', '0'))
INDEX_SQUEEZE = float(os.environ.get('TRIM_CARRY_INDEX_SQUEEZE', '0'))   # experiment (default off): extra overdrive on the index finger joints only
HOLD_HAND = os.environ.get('TRIM_CARRY_HOLD_HAND', '0') == '1'   # experiment (default off): right-hand joints stay at the pick-time closure targets and feedforward through the posture ramp and the carry
TRANSFER_PLACE = os.environ.get('TRIM_TRANSFER_PLACE', '0') == '1'   # experiment (default off): after the dock, the policy plans and runs the insert (transfer_place.py)
GRIP_EFFORT = os.environ.get('TRIM_CARRY_GRIP_EFFORT', '0') == '1'   # experiment (default off): right-hand finger targets hold the hold-law effort, proprioception only (grip.py)
GRIP_MODE = os.environ.get('TRIM_CARRY_GRIP_MODE') or 'literal'      # literal (sensed + tau/kp) or floor (more closed of that and the hold target)
GRIP_RATE = float(os.environ.get('TRIM_CARRY_GRIP_RATE') or '0.002')  # rad per 1 ms tick, rate limit on the finger targets
GRIP_MAX_NM = os.environ.get('TRIM_CARRY_GRIP_MAX_NM') or None       # per-joint overdrive cap: the target may go at most cap/kp past the hold target; unset = actuator force limit
if GRIP_EFFORT and (SQUEEZE != 0.0 or INDEX_SQUEEZE != 0.0):
    raise ValueError('TRIM_CARRY_GRIP_EFFORT replaces the squeeze overdrive; unset TRIM_CARRY_SQUEEZE and TRIM_CARRY_INDEX_SQUEEZE')
if GRIP_EFFORT and GRIP_MODE not in grip_law.MODES:
    raise ValueError('TRIM_CARRY_GRIP_MODE must be one of ' + ', '.join(grip_law.MODES))
if GRIP_EFFORT and not (np.isfinite(GRIP_RATE) and GRIP_RATE > 0.):
    raise ValueError('TRIM_CARRY_GRIP_RATE must be a positive number of rad per tick')
if GRIP_EFFORT and GRIP_MAX_NM is not None and not (np.isfinite(float(GRIP_MAX_NM)) and float(GRIP_MAX_NM) > 0.):
    raise ValueError('TRIM_CARRY_GRIP_MAX_NM must be a positive effort in N m')
HAND_TRACE = os.environ.get('TRIM_CARRY_TRACE', '0') == '1'   # evaluation-side record of the right-hand targets, feedforward and commands (default off)
NO_RAMP_ARM = os.environ.get('TRIM_CARRY_NO_RAMP', '0') == '1'   # experiment (default off): right shoulder, elbow, wrist and waist stay on the pick hold target
WRIST_AXIS = os.environ.get('TRIM_CARRY_WRIST_AXIS', '')
assert WRIST_AXIS in ('', 'x', 'y', 'z'), 'TRIM_CARRY_WRIST_AXIS must be x, y or z'          # experiment (default off): wrist-frame axis x|y|z for the carry IK orientation
WRIST_DEG = float(os.environ.get('TRIM_CARRY_WRIST_DEG') or '0')    # experiment: rotation (deg) about WRIST_AXIS applied to the hand orientation goal
WRIST_ROTVEC = [float(v) for v in os.environ['TRIM_CARRY_WRIST_ROTVEC'].split(',')] if os.environ.get('TRIM_CARRY_WRIST_ROTVEC') else None   # experiment: hand-frame rotation vector (rad) applied to the carry orientation goal
assert WRIST_ROTVEC is None or len(WRIST_ROTVEC) == 3, 'TRIM_CARRY_WRIST_ROTVEC needs three values'
assert WRIST_ROTVEC is None or not (WRIST_AXIS and WRIST_DEG), 'set either TRIM_CARRY_WRIST_ROTVEC or TRIM_CARRY_WRIST_AXIS/DEG, not both'
TURN_WMAX_CARRY = float(os.environ['TRIM_CARRY_TURN_WMAX']) if os.environ.get('TRIM_CARRY_TURN_WMAX') else None   # per-skill, not process-wide
CARRY_F = float(os.environ.get('TRIM_CARRY_F', '1.0'))                       # tolerance map: right arm fraction of HOME->hold
CARRY_F_FULL = [w for w in os.environ.get('TRIM_CARRY_F_FULL', '').split(',') if w]  # joint-name fragments kept at F=1
CARRY_REF = os.environ.get('TRIM_CARRY_REF', 'home')   # 'home' (default) or 'hold': SONIC arm/waist reference
QPLAN_GRAV_DEG = float(os.environ['TRIM_QPLAN_GRAV_DEG']) if os.environ.get('TRIM_QPLAN_GRAV_DEG') else None   # gravity-in-hand limit (experiment)
QPLAN_GRAV_REF = os.environ.get('TRIM_QPLAN_GRAV_REF') or 'hold'   # experiment: hold (default), thumb|index|middle (digit->part direction, the digit ends on top of the part), or x,y,z wrist-frame vector
CARRY_QPLAN = os.environ.get('TRIM_CARRY_QPLAN', '0') == '1'   # collision-aware posture planner (experiment)
_GRAV_REF_NAMES = ('hold', 'thumb', 'index', 'middle')
if QPLAN_GRAV_REF not in _GRAV_REF_NAMES:
    try:
        _v = [float(t) for t in QPLAN_GRAV_REF.split(',')]
    except ValueError:
        _v = []
    if len(_v) != 3 or not np.all(np.isfinite(_v)) or np.linalg.norm(_v) <= 1e-6:
        raise ValueError('TRIM_QPLAN_GRAV_REF must be one of %s, or three finite floats x,y,z (wrist frame); got %r'
                         % (', '.join(_GRAV_REF_NAMES), QPLAN_GRAV_REF))
if QPLAN_GRAV_REF != 'hold' and (QPLAN_GRAV_DEG is None or not CARRY_QPLAN):
    raise ValueError('TRIM_QPLAN_GRAV_REF needs TRIM_QPLAN_GRAV_DEG and TRIM_CARRY_QPLAN=1 (the reference only enters the planner)')
_QW = os.environ.get('TRIM_QPLAN_WAIST', 'fixed')                 # fixed (0), free, or a number
CARRY_QPLAN_WAIST = None if _QW == 'free' else (0.0 if _QW == 'fixed' else float(_QW))
LEFT_DELAY = float(os.environ.get('TRIM_CARRY_LEFT_DELAY', '0'))
LEFT_TGT = os.environ.get('TRIM_CARRY_LEFT_TGT', 'zero')
LEFT_FRAC = float(os.environ.get('TRIM_LEFT_FRAC', '0.5'))     # fraction of the left arm's hold angle removed (zero = full HOME)
WAIST_TO_ZERO = os.environ.get('TRIM_CARRY_WAIST0', '0') == '1'   # experiment knob (default off): waist ramps to zero with the arm
POSTURE_DROP_M = .15    # the carry posture lowers the hand this far (world z), keeping its orientation


def _smooth(u):
    u = min(1., max(0., u))
    return (3. - 2.*u)*u*u


def dock_wrist_allowed(stage, has_depth):
    """Gate for the dock wrist frame: only after the dock state, and only the one frame the engine sends then."""
    return bool(has_depth and stage == 'docked')


REST_S_MIN, REST_S_MAX = 6.0, 20.0
GRIP_STAND_S = 3.0          # stand after a finding of the grip watch before the take-over, as the hold after a refusal in run B (run_b_live.HOLD_AFTER_S)


def insert_timing_rules(env, constant):
    """Start-time rules of the insert continuation, from the environment only (no simulation); raises ValueError by name.
    Returns dict(arm_t, hold_s, rest_s). TRIM_RUN_B=rest is its own mode: the arm is never started (arm_t is set after the run
    end), the run ends at takeover + TRIM_RUN_B_REST_S (6 to 20 s), and the constant-path length rule does not apply.
    Every other mode: hold at least arm start + the law switch and blend for the constant path, else arm start + cap + seated hold."""
    if env.get('TRIM_RUN_B') == 'rest':
        if not constant:
            raise ValueError('TRIM_RUN_B=rest needs TRIM_INSERT_ARM_PATH=constant (the run end is the constant-path hold)')
        rest_s = float(env.get('TRIM_RUN_B_REST_S', '8'))
        if not (REST_S_MIN - 1e-9 <= rest_s <= REST_S_MAX + 1e-9):
            raise ValueError('TRIM_RUN_B_REST_S must be %.0f to %.0f s (got %s)' % (REST_S_MIN, REST_S_MAX, rest_s))
        return dict(arm_t=rest_s + 1.0, hold_s=rest_s, rest_s=rest_s)
    if env.get('TRIM_RUN_B') == '1':
        from .run_b_live import start_rules
        run_s = start_rules(env)['run_s']         # the live driver ends the run itself; arm_t is not used (the arm starts with stage 1)
        return dict(arm_t=2.0, hold_s=run_s, rest_s=None)
    from .insert_cont import INS_LAW_SWITCH_S, INS_LAW_BLEND_S
    arm_t = float(env.get('TRIM_INSERT_ARM_T', '2.0'))
    cap_s = float(env.get('TRIM_INSERT_ARM_CAP_S', '60'))
    seated_hold = float(env.get('TRIM_INSERT_SEATED_HOLD_S', '3.0'))
    run_hold = (arm_t + INS_LAW_SWITCH_S + INS_LAW_BLEND_S) if constant else arm_t + cap_s + seated_hold
    hold = float(env.get('TRIM_INSERT_HOLD_S', '1'))
    if hold < run_hold - 1e-9:
        raise ValueError('TRIM_INSERT_HOLD_S must be at least %.1f s (arm start + cap + seated hold)' % run_hold)
    return dict(arm_t=arm_t, hold_s=hold, rest_s=None)


def insert_path_file(env):
    """The path file of the insert mode, from the environment only (no simulation): (its sha256 for the log, path provider or None); raises ValueError by name. TRIM_RUN_B=1 with the constant path takes no file: none is
    opened, a set variable is refused. Every other mode: the template of the constant path (for the posture) or the stored stop path, and only the registered one."""
    import hashlib
    from . import insert_arm as IA
    constant = env.get('TRIM_INSERT_ARM_PATH') == 'constant'
    if env.get('TRIM_RUN_B') == '1':
        IA.no_template_rule(env)
        if constant:
            return IA.NO_TEMPLATE, IA.no_path
    path = env.get('TRIM_INSERT_CONSTANT_TEMPLATE', '') if constant else env.get('TRIM_INSERT_ARM_PATH')
    if constant and not path:
        raise ValueError('TRIM_INSERT_ARM_PATH=constant needs TRIM_INSERT_CONSTANT_TEMPLATE (the S0-16 path file, for the posture)')
    sha = hashlib.sha256(open(path, 'rb').read()).hexdigest()
    if not sha.startswith('6f5960ef7a07889e') and env.get('TRIM_TEST_PATH') != '1':
        raise ValueError('insert path refused: only lead_OUT2_stop8_slow14 (sha256 6f5960ef7a07889e...) is allowed (TRIM_TEST_PATH=1 for tests only)')
    return sha, (IA.constant_provider(path) if constant else None)


class Carry:
    """Owns the post-hold ticks. The Pick object is finished and supplies its final targets, gains and arm model.

    Phases: 'posture' (legs and hand on the Pick hold law; right shoulder, elbow, wrist and waist ramp to the
    carry posture with gravity feedforward from the arm model), then 'walk' (navigation SONIC drives the legs;
    the held joints keep the final carry posture on the Pick law).
    """

    _left = None          # class defaults: the left-arm ramp state and hold posture (TRIM_PLACE_LEFT_HOLD); set per run in __init__
    left_hold = None
    _base_gate = None      # DEVELOPMENT (TRIM_PLACE_REESTIMATE): policy-side base stability gate (place_base_gate)
    _gate_log = ()         # DEVELOPMENT (TRIM_PLACE_REESTIMATE): per-frame fits while waiting (diagnostics; replaced per instance)
    _place_fit0 = None     # DEVELOPMENT (TRIM_PLACE_REESTIMATE): (range, heading) fit the plan was made from
    _dock_yaw = None      # DEVELOPMENT (TRIM_STAND_HEADING_HOLD): policy-side (IMU) yaw captured on the dock-ready tick
    _sonic_fh = None      # DEVELOPMENT (TRIM_SONIC_LOG): the per-tick SONIC request log, opened on first use
    _left_early = False   # DEVELOPMENT (TRIM_PLACE_LEFT_EARLY): the ramp was started during the approach
    _gate_ready = False   # DEVELOPMENT (TRIM_PLACE_LEFT_HOLD): the level gate has passed once

    def __init__(self, nav, pick, imu, root, slot, t_hold, dock_inhand=None, order=None, hold_joints=None):
        self.nav = nav
        nav.carry = self                    # back-reference for the destination's ramp hook (TRIM_DEST_RAMP_IN_HOLD)
        self._ramp_hooked = False           # the ramp hook is installed on the destination approach
        self._hook_stand = False            # the placement stand was started at dock-ready by the ramp path
        if RAMP_IN_HOLD:
            _ramp_flags_check()
        _window_band_flags_check()
        self.order = dict(order or {})      # work order from the engine: part id and destination (placement stage)
        self.dock_inhand = dock_inhand      # opt-in dock wrist estimate (calibration dict) or None
        self.dock_pending = None            # one estimate record, read and cleared by the policy
        self.inhand_est = None              # the same estimate, kept for the placement stage (policy side)
        self.place = None                   # SegmentTrack of the insert (TRIM_TRANSFER_PLACE)
        self.place_status = None            # set when the insert is not planned: the hold stays and the run stops
        self.place_wait = 0                 # ticks waiting for a head-depth frame before the insert is planned (cap 150)
        self.place_report = None
        self.level_gate = None              # DEVELOPMENT (TRIM_PLACE_LEVEL_GATE): gate state, set at the first gate tick
        self._rack_model = None
        self.dock_done = False
        self.dock_wait = 0                  # docked ticks spent waiting for the frame (capped)
        self._legs = None                   # last walking leg command, held while the dock frame is pending
        self._leg_ids = np.array([int(pick.arm.m.actuator(n).id) for n in sonic.NAMES[:12]])
        # TRIM_WAIST_LAW (default off, waist_law.py): waist roll and pitch get the change of their nominal gravity torque from the leg take-over
        self._waist_mode = WL.mode()
        self._waist, self._waist_refused = None, False
        self._waist_ids = np.array([int(pick.arm.m.actuator(n).id) for n in WL.OUT_JOINTS])
        self.pick = pick
        self.imu = np.asarray(imu, float).copy()
        self.root = root
        self.slot = slot
        self.t_hold = float(t_hold)
        self.m = pick.arm.m
        self.idx = held_indices(self.m)                   # right arm, hand and waist
        self._ref_ids = set(int(self.m.actuator(n).id) for n in sonic.NAMES[12:] if int(self.m.actuator(n).id) in set(self.idx.tolist()))
        self.arm_idx = np.array([i for i in self.idx if '_hand_' not in self.m.joint(self.m.actuator_trnid[i, 0]).name])
        # DEVELOPMENT (TRIM_PLACE_LEFT_HOLD): the hold left arm (joints 15..21 of the hold posture) and its SONIC slots.
        self.left_hold = None if hold_joints is None else np.asarray(hold_joints, float)[15:22].copy()
        self.left_ids = [int(self.m.actuator(n).id) for n in sonic.NAMES[15:22]]
        # DEVELOPMENT (TRIM_INSERT_CONT, S0-15): continuation after the transit test; default off, nothing changes when unset.
        self._cont = None
        self._insert_mode = False     # truth is read and stored only in mode insert (S0-15 point 3)
        self._last_legs = None
        self._last_tau = None
        if os.environ.get('TRIM_INSERT_CONT'):
            if os.environ.get('TRIM_TRANSIT_TEST') != '1' or os.environ.get('TRIM_TRANSIT_NOBACK') != '1' or os.environ.get('TRIM_LEFT_FOLD') != '1':
                raise ValueError('TRIM_INSERT_CONT needs TRIM_TRANSIT_TEST=1, TRIM_TRANSIT_NOBACK=1 and TRIM_LEFT_FOLD=1')
            _stand = float(os.environ.get('TRIM_INSERT_STAND_S', '30'))
            _hold = float(os.environ.get('TRIM_RUN_B_REST_S', '8')) if os.environ.get('TRIM_RUN_B') == 'rest' else float(os.environ.get('TRIM_INSERT_HOLD_S', '1'))
            if os.environ.get('TRIM_RUN_B') == '1':
                _hold = insert_timing_rules(os.environ, os.environ.get('TRIM_INSERT_ARM_PATH') == 'constant')['hold_s']
            if _stand <= 3.0 + _hold:
                raise ValueError('TRIM_INSERT_STAND_S (%.1f) must exceed the 3 s deadline plus TRIM_INSERT_HOLD_S (%.1f)' % (_stand, _hold))
            from . import insert_cont as IC
            path = os.environ['TRIM_INSERT_CONT']
            hold_only = path == 'hold'          # intermediate run: take-over and hold only, no path, no arm command
            move_mode = path == 'move'          # S0-15 run 2: hold law, then the table law at TRIM_INSERT_SWITCH_T, arm held
            kp, kd, lim = IC.arm_gains(self.m, self.pick.arm)
            move = None
            insert = None
            insert_mode = path == 'insert'      # S0-15 run 3: hold law for the legs, the arm module plays its path after the take-over
            if insert_mode:
                from .insert_arm import ArmInsertion
                stop_path = os.environ.get('TRIM_INSERT_ARM_PATH')
                if not stop_path:
                    raise ValueError('TRIM_INSERT_CONT=insert needs TRIM_INSERT_ARM_PATH (the stop path file, e.g. lead_R1_stop6.npz)')
                constant = stop_path == 'constant'     # S0-16a: the path is built at the arm start from the present pose (provider 'constant')
                timing = insert_timing_rules(os.environ, constant)     # start-time rules from the environment (also run by the dry launch check)
                arm_t = timing['arm_t']
                cap_s = float(os.environ.get('TRIM_INSERT_ARM_CAP_S', '60'))
                seated_hold = float(os.environ.get('TRIM_INSERT_SEATED_HOLD_S', '3.0'))
                planned = os.environ.get('TRIM_INSERT_NO_RETARGET') == '1'
                if constant and not planned:
                    raise ValueError('TRIM_INSERT_ARM_PATH=constant needs TRIM_INSERT_NO_RETARGET=1 (no retarget with a constant path)')
                retarget = os.environ.get('TRIM_INSERT_RETARGET_FN')   # no retarget function is in the tree yet
                if not retarget and not planned:
                    raise ValueError('TRIM_INSERT_CONT=insert: no retarget function (TRIM_INSERT_RETARGET_FN) and no TRIM_INSERT_NO_RETARGET=1: refused at start')
                path_sha, path_provider = insert_path_file(os.environ)      # run B takes no file
                from . import arm_fk
                import hashlib
                fk = arm_fk.build_arm_model_from_design(str(self.pick.arm.root))   # design export: approach.xml + part body from scene.json; not the policy model
                part_kg, part_com = arm_fk.part_scene_json(str(self.pick.arm.root))
                import importlib
                retarget_fn = None
                if retarget:                     # module:factory; the factory takes the path (or nothing) and returns the function
                    mod_name, _, fn_name = retarget.partition(':')
                    factory = getattr(importlib.import_module(mod_name), fn_name)
                    try:
                        retarget_fn = factory(stop_path)
                    except TypeError:
                        retarget_fn = factory()
                    if not callable(retarget_fn):
                        raise ValueError('TRIM_INSERT_RETARGET_FN factory did not return a callable for the path')
                module = ArmInsertion(None if constant else stop_path, fk, part_kg, part_com, retarget_fn=retarget_fn,
                                      planned=planned, part_geom_model=fk)
                from . import armhold_law as AH
                from .insert_cont import PATH_JOINTS
                wrist_id = self.m.body('right_wrist_yaw_link').id
                insert_state_mode = os.environ.get('TRIM_INSERT_STATE', 'truth')
                if insert_state_mode not in ('own', 'truth'):
                    raise ValueError('TRIM_INSERT_STATE must be own or truth (got %r)' % insert_state_mode)
                if insert_state_mode == 'own' and not constant:
                    raise ValueError('TRIM_INSERT_STATE=own needs TRIM_INSERT_ARM_PATH=constant (a stored path is built in the reference frame, not the policy frame)')
                insert = dict(module=module, arm_delay_s=arm_t, cap_s=cap_s, seated_hold_s=seated_hold, path_sha=path_sha, stop_path=(None if constant else stop_path),
                              path_provider=path_provider,
                              require_retarget=not planned, correction=('constant path at the present pose (S0-16a)' if constant else ('path as planned, no correction' if planned else 'retarget')),
                              # TRIM_INSERT_STATE: 'own' (policy side only, default off) or 'truth' (harness channel, DIAGNOSTIC)
                              state_mode=insert_state_mode,
                              truth=(None if insert_state_mode == 'own' else (lambda _t: self._fresh_truth(_t))),
                              state=(self._own_state if insert_state_mode == 'own' else None),
                              state_src=(self._own_src if insert_state_mode == 'own' else (lambda: 'engine truth (DIAGNOSTIC)')),
                              # S0-16: arm hold law from the policy model (robot only, no part body), built at the take-over
                              law_build=lambda joints, imu, pxyz, W: AH.build_hold_law(self.m, module.q, PATH_JOINTS, joints, imu, pxyz,
                                                                                       wrist_id, part_kg, W, part_com),
                              # S0-16a3: H law for the take-over, a constant two-row table at the stand pose (only with TRIM_INSERT_TAKEOVER_H=1)
                              h_build=((lambda joints, imu, pxyz, W: AH.build_hold_law(
                                  self.m, np.tile(np.asarray(joints, float)[[self.m.joint(n).qposadr[0] - 7 for n in PATH_JOINTS]], (2, 1)),
                                  PATH_JOINTS, joints, imu, pxyz, wrist_id, part_kg, W, part_com, split_prep=True,
                                  ki_att=float(os.environ.get('TRIM_INSERT_KI_ATT', '0')))) if os.environ.get('TRIM_INSERT_TAKEOVER_H') == '1' else None))
            if move_mode:
                from . import tablelaw as TL
                table = os.environ.get('TRIM_INSERT_TABLE')
                disp = os.environ.get('TRIM_INSERT_EXPECT_DISP')
                if not table or not disp:
                    raise ValueError('TRIM_INSERT_CONT=move needs TRIM_INSERT_TABLE and TRIM_INSERT_EXPECT_DISP (json, m)')
                part_kg = float(os.environ.get('PART_KG', '0.135'))
                import hashlib
                table_sha = hashlib.sha256(open(table, 'rb').read()).hexdigest()
                # loaded here, at start: a bad table file fails the run before the control loop (not at the switch)
                law = TL.TableLaw(self.m, table, self.m.body('right_wrist_yaw_link').id, part_kg)
                lag_t, lag_deg = np.array([0.0, 1.0]), np.zeros(2)     # placeholder: lag rules are off (IC.MONITOR_RULE_A/B)
                with np.load(table, allow_pickle=True) as tz:
                    if IC.MONITOR_RULE_A or IC.MONITOR_RULE_B:
                        if 'lag_t' not in tz.files or 'lag_deg' not in tz.files:
                            raise ValueError('TRIM_INSERT_CONT=move: the table file has no expected attitude-lag curve (lag_t, lag_deg)')
                        lag_t, lag_deg = np.asarray(tz['lag_t'], float), np.asarray(tz['lag_deg'], float)
                        if lag_t.shape != lag_deg.shape or lag_t.size < 2 or not (np.all(np.isfinite(lag_t)) and np.all(np.isfinite(lag_deg))):
                            raise ValueError('TRIM_INSERT_CONT=move: the expected attitude-lag curve in the table is not finite or not paired')
                move = dict(table_law=law, table_sha256=table_sha, lag_t=lag_t, lag_deg=lag_deg,
                            switch_t=float(os.environ.get('TRIM_INSERT_SWITCH_T', '35.0')),
                            expect_disp=np.asarray(json.load(open(disp)), float), part_kg=part_kg,
                            wrist_id=self.m.body('right_wrist_yaw_link').id,
                            arm_dofs=np.array([self.m.joint(n).dofadr[0] for n in IC.PATH_JOINTS]))
            self._insert_mode = insert_mode
            self._cont = IC.Continuation(None if (hold_only or move_mode or insert_mode) else path, self.m, self._leg_ids, self._make_balance,
                                         (kp, kd), lim, IC.leg_limits(self.m, self._leg_ids), IC.feet_fn(self.m),
                                         hold_s=(timing['hold_s'] if insert_mode else float(os.environ.get('TRIM_INSERT_HOLD_S', '10' if hold_only else '1'))),
                                         log_file=os.environ.get('TRIM_INSERT_LOG'), move=move, insert=insert)
            if os.environ.get('TRIM_RUN_B') not in (None, '', 'rest', '1') and insert_mode:
                raise ValueError('TRIM_RUN_B must be unset, rest or 1 (got %r)' % os.environ.get('TRIM_RUN_B'))
            if insert_mode and os.environ.get('TRIM_RUN_B') == 'rest':
                # DEVELOPMENT (TRIM_RUN_B=rest): the rest pose only, from the live continuation (run_b_rest.py); no plan steps
                from . import run_b_rest as _rbr
                self._cont.tick_hook = _rbr.make_rest_hook(self._cont, self.root)
                self._cont.log('run B rest switch active (TRIM_RUN_B=rest): rest pose only, plan not entered')
            if insert_mode and os.environ.get('TRIM_RUN_B') == '1':
                # DEVELOPMENT (TRIM_RUN_B=1, default off): the live parts are built here, before the walk; what is missing or wrong is a refusal by name
                self._run_b = True
                from . import run_b_assembly as _rba
                _rba.start(self._cont, self.m, self.root, self.slot, self.dock_inhand, self.pick.candidate, (kp, kd), lim)
        self._left = None                   # dict(t0, a0, a1) once the left-arm ramp has started
        self.target = np.array(pick.target, float)        # actuator order, current hold target
        self.ff = np.array(pick.ff, float)
        self.phase = 'posture'
        self.t_posture = None
        self.t_imu = float(t_hold)     # carry owns the ticks now: integrate the IMU attitude here
        self.t_seed = None
        self.ticks = 0
        self.done = False
        self.reason = ''
        self.events = []
        self.dest_log = []
        self.tick_log = []                  # TRIM_TICK_LOG: per-tick command record (logging only)
        self.posture = dict(status=None)
        self.dock_est = None
        self.ramp_idx = np.array([], int)
        self.hand_idx = np.array([i for i in self.idx if '_hand_' in self.m.joint(self.m.actuator_trnid[i, 0]).name], int)
        self.hand_trace = [] if HAND_TRACE else None
        self.grip = None          # TRIM_CARRY_GRIP_EFFORT state, set at the first carry tick
        self.plan = None          # planned at the first posture tick, from the encoders (the Pick's own target differs)
        if getattr(self, '_run_b', False):
            from .grip_watch import GripWatch, watch_rule
            if watch_rule(os.environ):
                self.grip_watch = GripWatch(pick.arm, self.target, pick.grip_effort)
                live = self._cont.insert.get('run_b')
                if live is not None:
                    live.grip_watch = self.grip_watch

    grip_watch = _still_t = None      # run B with TRIM_RUN_B_GRIP_WATCH=1: watch for the loss of the part, one object from the first tick of the carry to the end of the run; otherwise None

    def _watch_grip(self, obs):
        """Grip watch, once per tick and before every law of the tick, so that run B gets the finding in the same tick. In the walk: the leg is finished, no further leg, no trim, the long last stand. The posture phase looks for itself (tick)."""
        live = self._cont.insert.get('run_b')
        where = 'the carry posture' if self.phase == 'posture' else 'the walk' if self._cont.state == 'wait' else 'run B, state %s' % ('?' if live is None else live.conn.state)
        if not self.grip_watch.tick(float(obs.t), obs.joints, self.target, where):
            return
        w = self.grip_watch
        self.events.append([round(obs.t - self.t_hold, 3), 'grip watch: ' + w.reason])
        self._cont.earlier = (w.reason,) if live is None or live.conn.state != 'refused' else (str(live.conn.reason), w.reason)      # after another refusal that one stays the first
        if live is not None:
            live.grip_finding(float(obs.t), w.reason, w.loss)
        if self.phase == 'walk' and self._cont.state == 'wait':
            self.nav.stop_after_leg()

    def _posture_end(self, obs):
        """The grip watch found something in the posture phase: the arm movement is finished, the walk does not start, GRIP_STAND_S of standing on the hold of the pick, then the run ends by name."""
        u = obs.t - self.t_posture
        if self.plan is None:
            moved, cmd = 0., self._pick_law(obs.joints, obs.rates)
        else:
            moved, cmd = POSTURE_S, self._posture_law(obs.joints, obs.rates, u)[0]
        if round(1000 * (u - max(moved, self.grip_watch.t - self.t_posture))) >= round(1000 * GRIP_STAND_S):
            self._cont.fail('FAILED: run B refused by name: ' + '; then: '.join(self._cont.earlier))
            self.done, self.reason = True, self._cont.reason
        return cmd, 'Carry posture', float(self.pick.grip_effort), self.reason, None

    def _no_take_over(self, obs, leg_done):
        """After a finding in the walk: when the robot stands but the feet gate will not come (no finished leg, or a leg that ended early), the run ends by name after GRIP_STAND_S of standing. With the gate the driver holds and ends."""
        stands = self.nav.act is not None and self.nav.act[0] == 'stand' and not leg_done
        self._still_t = None if not stands else self._still_t if self._still_t is not None else float(obs.t)
        if stands and round(1000 * (obs.t - self._still_t)) >= round(1000 * GRIP_STAND_S):
            self._cont.fail('FAILED: run B refused by name: ' + '; then: '.join(self._cont.earlier))

    def _plan_posture(self, base):
        """Carry posture by inverse kinematics on the arm model, then a smooth joint ramp with gravity feedforward.

        base: actuator-order encoder angles at the start of the posture (the real pose). The hand keeps its wrist
        orientation and drops POSTURE_DROP_M. A failed plan (IK, contact, support or torque limit) is recorded and
        the carry starts the walk from the hold as before.
        """
        a = self.pick.arm
        m = self.m
        q = observe_qpos(self.root, self.slot).copy()     # nominal base pose and attitude, as the Pick's model
        full = np.zeros(43); full[a.order] = base
        q[7:] = full
        try:
            a.d.qpos[:] = q
            mj.mj_kinematics(m, a.d)
            hand_p = a.d.xpos[a.hand].copy(); hand_R = a.d.xmat[a.hand].reshape(3, 3).copy()
            if WRIST_AXIS and WRIST_DEG:
                ax = {'x': [1., 0., 0.], 'y': [0., 1., 0.], 'z': [0., 0., 1.]}[WRIST_AXIS]
                ang = np.radians(WRIST_DEG)
                Kx = np.array([[0., -ax[2], ax[1]], [ax[2], 0., -ax[0]], [-ax[1], ax[0], 0.]])
                hand_R = hand_R @ (np.eye(3) + np.sin(ang) * Kx + (1. - np.cos(ang)) * (Kx @ Kx))   # rotate about the hand's own axis
            if WRIST_ROTVEC is not None:
                from scipy.spatial.transform import Rotation
                hand_R = hand_R @ Rotation.from_rotvec(WRIST_ROTVEC).as_matrix()
            goal_q = a.solve(q.copy(), hand_p + np.array([0., 0., -POSTURE_DROP_M]), hand_R)
        except Exception as exc:
            self.posture = dict(status='failed', stage='ik', reason=str(exc))
            return None
        goal = np.array(base, float)
        ramp = np.array([i for i in self.arm_idx if 'waist' not in m.joint(m.actuator_trnid[i, 0]).name])
        for i in ramp:
            goal[i] = goal_q[m.jnt_qposadr[m.actuator_trnid[i, 0]]]
        qplan_waist = False
        if CARRY_QPLAN:
            # Collision-aware planner (carry_plan): right arm and waist from the planned posture, with the clearance
            # and path checks it runs at the hold. Experiment knob TRIM_CARRY_QPLAN=1.
            from .carry_plan import CarryPlanner, inhand_from_library, set_inhand
            qh = q.copy(); qh[7:] = full
            if self.__dict__.get('_planner') is None:
                self._planner = CarryPlanner(self.root, 'D01', qh, left_roll=getattr(getattr(getattr(self, 'pick', None), 'arm', None), 'left_roll', None))
                # Policy path: the selected grasp library candidate (design info). Experiment only: an override
                # 'x,y,z,qw,qx,qy,qz' (TRIM_QPLAN_INHAND, e.g. measured values for a cross-check).
                if os.environ.get('TRIM_QPLAN_INHAND'):
                    v = [float(t) for t in os.environ['TRIM_QPLAN_INHAND'].split(',')]
                    inhand, src = (v[:3], v[3:]), 'override'
                else:
                    inhand, src = inhand_from_library(self.pick.candidate['T_part_hand']), 'library'
                self.inhand_source = dict(source=src, pos=[round(float(t), 4) for t in inhand[0]],
                                          quat=[round(float(t), 4) for t in inhand[1]])
                set_inhand(self._planner, *inhand)
            gref = None
            if QPLAN_GRAV_REF != 'hold':
                try:
                    gref = self._planner.grasp_normal(qh, self.pick.candidate, QPLAN_GRAV_REF) if QPLAN_GRAV_REF in ('thumb', 'index', 'middle') else [float(v) for v in QPLAN_GRAV_REF.split(',')]
                except Exception as exc:    # as the IK block: a bad candidate is a posture failure, not a crash
                    self.posture = dict(status='failed', stage='grav_ref', reason='%s: %s' % (type(exc).__name__, exc))
                    return None
            res = self._planner.plan(qh, waist_yaw=CARRY_QPLAN_WAIST, gravity_deg=QPLAN_GRAV_DEG, gravity_ref=gref)
            self.qplan = {k: (round(float(v), 4) if isinstance(v, float) else v) for k, v in res.items() if k != 'joints'}
            self.qplan['inhand'] = self.inhand_source
            self.qplan['grav_ref'] = QPLAN_GRAV_REF
            self.qplan['grav_deg'] = QPLAN_GRAV_DEG
            if not res['success'] or not res['path_ok']:
                self.posture = dict(status='failed', stage='qplan', reason=res['message'], path_ok=res['path_ok'])
                return None
            for k, i in enumerate(self._planner.act):
                goal[i] = float(res['x'][k])
            qplan_waist = True
        # Tolerance map (experiment, default F=1): right arm at HOME + F*(hold - HOME). Joints whose name matches
        # TRIM_CARRY_F_FULL keep the full hold offset.
        if CARRY_F != 1.0 or CARRY_F_FULL:
            home = {int(m.actuator(n).id): float(sonic.HOME[k]) for k, n in enumerate(sonic.NAMES)}
            for i in ramp:
                name = m.joint(m.actuator_trnid[i, 0]).name
                if 'right' not in name or 'waist' in name or i not in home:
                    continue
                f = 1.0 if any(w in name for w in CARRY_F_FULL) else CARRY_F
                goal[i] = home[i] + f * (goal[i] - home[i])
        # Waist to zero, as navigation's own stance (WAIST_TO_ZERO). Holding -0.2 rad conditions SONIC on a leaning torso.
        waist = np.array([i for i in self.arm_idx if 'waist' in m.joint(m.actuator_trnid[i, 0]).name], int)
        if WAIST_TO_ZERO:
            goal[waist] = 0.
            ramp = np.concatenate([ramp, waist])
        if qplan_waist:
            ramp = np.concatenate([ramp, waist])
        # Legs ramp to SONIC's HOME stance. The navigation starts SONIC from HOME; from the pick's stance its gait
        # drifted forward (diagnosed: hip -0.10 / knee 0.30 at hand-off, against HOME -0.31 / 0.67).
        legs = []
        for k in range(12):
            act = m.actuator(sonic.NAMES[k]).id
            goal[act] = float(sonic.HOME[k])
            legs.append(act)
        ramp = np.concatenate([ramp, np.array(legs, int)])
        # Left shoulder, elbow and wrist to zero (hanging, as navigation's control). The left forearm held forward adds
        # forward mass; in the control the left arm hangs. The left hand is not moved.
        left = [i for i in range(m.nu) if 'left' in m.joint(m.actuator_trnid[i, 0]).name
                and any(w in m.joint(m.actuator_trnid[i, 0]).name for w in LEFT_WORDS)] if LEFT_TO_HOME else []
        left_home = {int(m.actuator(n).id): float(sonic.HOME[k]) for k, n in enumerate(sonic.NAMES)}
        for i in left:
            # TRIM_CARRY_LEFT_TGT=home: left arm to SONIC HOME instead of hanging at zero (experiment, default zero).
            goal[i] = left_home[i] if (LEFT_TGT == 'home' and i in left_home) else float(base[i]) * (1. - LEFT_FRAC)
        ramp = np.concatenate([ramp, np.array(left, int)])
        if NO_RAMP_ARM:
            ramp = np.array([i for i in ramp if not any(w in m.joint(m.actuator_trnid[i, 0]).name for w in ('right_shoulder', 'right_elbow', 'right_wrist', 'waist'))], int)
        self.ramp_idx = ramp
        tgts, ffs = [], []
        try:
            for u in np.linspace(0., 1., POSTURE_STEPS):
                ang = base + _smooth(u)*(goal - base)
                if LEFT_DELAY > 0 and left:
                    # Left arm starts after the right arm and waist (TRIM_CARRY_LEFT_DELAY, fraction of the ramp).
                    ang[left] = base[left] + _smooth(float(np.clip((u - LEFT_DELAY) / (1. - LEFT_DELAY), 0., 1.)))*(goal[left] - base[left])
                joints = full.copy()
                joints[a.order[ramp]] = ang[ramp]          # only the right shoulder, elbow and wrist move
                q[7:] = joints
                ffs.append(a.ff(q.copy(), 0., None))       # actuator order, gravity only (part weight not modelled)
                tgts.append(ang)
        except Exception as exc:                            # Unreachable (contact, support, torque limit)
            self.posture = dict(status='failed', stage='ramp', waypoint=len(ffs), reason=str(exc))
            return None
        self.posture = dict(status='planned', steps=POSTURE_STEPS, drop_m=POSTURE_DROP_M,
                            hand_from=[round(float(v), 3) for v in hand_p],
                            hand_to=[round(float(v), 3) for v in hand_p + np.array([0., 0., -POSTURE_DROP_M])],
                            goal_arm_rad=[round(float(goal[i]), 3) for i in ramp], **({'inhand': self.inhand_source} if self.__dict__.get('inhand_source') else {}))
        return dict(t=np.linspace(0., POSTURE_S, POSTURE_STEPS), tgt=np.array(tgts), ff=np.array(ffs), goal=goal)

    def _pick_law(self, joints, rates):
        a = self.pick.arm
        sensed = np.asarray(joints, float)[a.order]
        qd = np.asarray(rates, float)[a.order]
        tgt, ff = self.target, self.ff
        tgt_law, ff_law = self.target, self.ff
        if self.grip is not None:
            tgt_law, ff_law = self._grip_apply(self.target, self.ff, sensed)
        cmd = ff_law + a.kp*(tgt_law - sensed) - a.kd*qd
        if self.hand_trace is not None:
            self._hand_row('hold_or_walk', tgt_law, ff_law, sensed, cmd)
        return np.clip(cmd, -a.limit, a.limit)

    def _hand_row(self, phase, tgt, ff, sensed, cmd):
        """Evaluation-side record (TRIM_CARRY_TRACE=1): right-hand target, feedforward, sensed position and command every
        50 ticks. Read only by the evaluator through the carry end record; never used by the policy."""
        if self.ticks % 50:
            return
        h = self.hand_idx
        self.hand_trace.append(dict(k=int(self.ticks), phase=phase, tgt=[round(float(v), 4) for v in np.asarray(tgt)[h]],
                                    ff=[round(float(v), 4) for v in np.asarray(ff)[h]],
                                    sensed=[round(float(v), 4) for v in np.asarray(sensed)[h]],
                                    cmd=[round(float(v), 4) for v in np.asarray(cmd)[h]]))

    def _posture_law(self, joints, rates, u_t):
        """Pick law on every joint, with the posture ramp on the right arm and waist (not the hand)."""
        a = self.pick.arm
        plan = self.plan
        tgt = np.array(self.target)
        ff = np.array(self.ff)
        k = np.interp(u_t, plan['t'], np.arange(len(plan['t'])))
        i0 = int(np.floor(k)); i1 = min(i0 + 1, len(plan['t']) - 1); f = k - i0
        ang = plan['tgt'][i0] + f*(plan['tgt'][i1] - plan['tgt'][i0])
        ffw = plan['ff'][i0] + f*(plan['ff'][i1] - plan['ff'][i0])
        tgt[self.ramp_idx] = ang[self.ramp_idx]
        ff[self.ramp_idx] = ffw[self.ramp_idx]
        if HOLD_HAND:
            # Right hand stays at the pick-time closure target and feedforward (hold), never the ramp or any carry goal.
            tgt[self.hand_idx] = self.target[self.hand_idx]
            ff[self.hand_idx] = self.ff[self.hand_idx]
        sensed = np.asarray(joints, float)[a.order]
        qd = np.asarray(rates, float)[a.order]
        tgt_law, ff_law = tgt, ff
        if self.grip is not None:
            tgt_law, ff_law = self._grip_apply(tgt, ff, sensed)   # the grip overlay drives the command only
        cmd = ff_law + a.kp*(tgt_law - sensed) - a.kd*qd
        if self.hand_trace is not None:
            self._hand_row('posture', tgt_law, ff_law, sensed, cmd)
        return np.clip(cmd, -a.limit, a.limit), tgt, ff

    def _waist_apply(self, tau, obs):
        """TRIM_WAIST_LAW=diff: waist roll and pitch torque + change of their nominal gravity torque since the first call (the leg take-over).
        Own model, measured joints and the IMU attitude of the carry (waist_law.py). Clipped to the actuator limits.
        When it cannot start, the run is refused by name and tau stays as without the switch: nothing has moved yet, and the legs are held by their law."""
        from . import arm_fk
        if self._waist_refused:
            return tau
        if self._waist is None:
            try:
                last = getattr(self, '_last_own', None)
                W = None if last is None else np.asarray(last[0], float)        # taken once, at the first call (no jump later)
                wrong = 'missing' if W is None else 'not a 4 x 4 matrix' if W.shape != (4, 4) else 'not finite' if not np.all(np.isfinite(W)) else ''
                if not wrong and (np.abs(W[:3, :3] @ W[:3, :3].T - np.eye(3)).max() > 1e-6 or np.linalg.det(W[:3, :3]) < 0 or not np.array_equal(W[3], (0., 0., 0., 1.))):
                    wrong = 'not a pose'
                if wrong:
                    raise ValueError('own part pose W at the take-over of the legs: ' + wrong)
                kg, com = arm_fk.part_scene_json(str(self.pick.arm.root))
                com_w = W[:3, :3] @ np.asarray(com, float) + W[:3, 3]   # part centre in the wrist frame (as run_b_parts._table)
                self._waist = WL.WaistLaw(self.m, kg, com_w, self.m.body('right_wrist_yaw_link').id)
            except Exception as e:
                self._waist_refused = True
                why = 'waist law (TRIM_WAIST_LAW=diff): %s: %s' % (type(e).__name__, e)
                live = self._cont.insert.get('run_b') if self._cont.insert is not None else None
                if live is not None:
                    live.refuse_from_outside(why)
                else:
                    self._cont.fail('FAILED: ' + why)
                return tau
            live = self._cont.insert.get('run_b') if self._cont.insert is not None else None
            if live is not None:
                live.waist_added = self._waist.added                    # the same object: the log of the run shows what the law added
        off = self._waist.offset(obs.joints, self.imu)
        ids = self._waist_ids
        lim = np.asarray(self.pick.arm.limit, float)[ids]
        tau = np.array(tau, float)
        tau[ids] = np.clip(tau[ids] + off, -lim, lim)
        return tau

    def _grip_start(self, obs):
        """TRIM_CARRY_GRIP_EFFORT: the right-hand hold effort from encoders, rates and the hold law (proprioception only)."""
        a = self.pick.arm
        h = self.hand_idx
        jid = a.motor[h]
        sensed = np.asarray(obs.joints, float)[a.order][h]
        qd = np.asarray(obs.rates, float)[a.order][h]
        if not np.all(a.kp[h] > 0.):
            raise ValueError('grip: hand position gains must be positive')
        # Static hold effort (feedforward and position term). The damping term is the controller's own, not part of the closure.
        tau = grip_law.hold_effort(self.ff[h], a.kp[h], self.target[h], sensed, np.zeros_like(qd), a.kd[h], a.limit[h])
        cap = np.array(a.limit[h], float) if GRIP_MAX_NM is None else np.minimum(a.limit[h], float(GRIP_MAX_NM))
        lo = np.asarray(self.m.jnt_range[jid, 0], float); hi = np.asarray(self.m.jnt_range[jid, 1], float)
        hold = np.array(self.target[h], float)
        tgt = grip_law.initial_target(tau, a.kp[h], sensed, hold, lo, hi, cap, GRIP_MODE)
        self.grip = dict(h=h, tau=tau, cap=cap, kp=np.array(a.kp[h], float), lo=lo, hi=hi, hold=hold, tgt=tgt,
                         hits=np.zeros(len(h), int), max_off=np.zeros(len(h)), ticks=0,
                         names=[self.m.joint(int(j)).name for j in jid], mode=GRIP_MODE, rate=GRIP_RATE)
        self.events.append([round(obs.t - self.t_hold, 3), 'grip effort start ' + json.dumps(dict(
            tau_nm=[round(float(v), 4) for v in tau], cap_nm=[round(float(v), 4) for v in cap]))])

    def _grip_apply(self, tgt, ff, sensed):
        """TRIM_CARRY_GRIP_EFFORT: right-hand finger targets from the hold effort, one update per carry tick.
        The hold effort already includes the feedforward, so the hand feedforward is zero. Other joints are unchanged."""
        g = self.grip
        h = g['h']
        t_new, hit = grip_law.grip_target(g['tau'], g['kp'], sensed[h], g['hold'], g['tgt'], g['lo'], g['hi'], g['cap'],
                                          GRIP_RATE, GRIP_MODE)
        t_new = np.where(np.isfinite(t_new), t_new, g['tgt'])     # a non-finite encoder value keeps the previous target
        g['tgt'] = t_new
        g['hits'] = g['hits'] + hit
        g['max_off'] = np.fmax(g['max_off'], np.abs(t_new - sensed[h]))   # NaN-safe for the report
        g['ticks'] += 1
        tgt = np.array(tgt, float)
        ff = np.array(ff, float)
        tgt[h] = t_new
        ff[h] = 0.
        return tgt, ff

    def _dock_in_hand_call(self, obs, prior, estimate_in_hand, cad_path):
        if getattr(self, '_run_b', False):      # run B has its own estimate of this picture, with a slot and judged time; the H law of the take-over uses the library value
            return dict(ok=False, T_wrist_part=None, reason='not computed: run B has its own estimate')
        if DOCK_SELECTION is None:
            return estimate_in_hand(self.root, 'wrist_cam', obs.wrist_depth, obs.joints, prior, cad_path(self.root, self.slot),
                                    float(obs.t - obs.wrist_frame_s), calibration=self.dock_inhand['calibration'])
        # Amendment 13 (experiment, default off): selection 4l over the fixed seed set, accepted only by the consistency check.
        from .inhand import consistent_estimate
        return consistent_estimate(self.root, 'wrist_cam', obs.wrist_depth, obs.joints, prior, cad_path(self.root, self.slot),
                                   float(obs.t - obs.wrist_frame_s), calibration=self.dock_inhand['calibration'],
                                   selection=DOCK_SELECTION)

    def _dock_in_hand(self, obs):
        """One in-hand estimate from the dock wrist frame (sensor-only: wrist depth, joints, library prior, calibration)."""
        from .inhand import estimate_in_hand
        from .policy import cad_path
        self.dock_done = True
        prior = np.linalg.inv(np.asarray(self.pick.candidate['T_part_hand'], float))
        try:
            res = self._dock_in_hand_call(obs, prior, estimate_in_hand, cad_path)
        except Exception as e:      # an estimator failure is a refusal with its reason, not a dead policy process
            res = dict(ok=False, T_wrist_part=None, reason='estimator error: %s: %s' % (type(e).__name__, e))
        T = res.get('T_wrist_part')
        est = dict(ok=bool(res.get('ok')), T_wrist_part=None if T is None else np.asarray(T, float).tolist(), reason=res.get('reason'))
        if DOCK_SELECTION is not None:
            # Diagnostics for the experiment: cluster size, registrations and envelope offsets (no truth).
            est.update({k: res[k] for k in ('n_registered', 'cluster', 'envelope_off_mm', 'envelope_rot_deg', 'second_cluster') if k in res})
        self.dock_pending = est
        self.inhand_est = est
        self.events.append([round(obs.t - self.t_hold, 3), 'dock in-hand estimate ' + json.dumps(dict(ok=est['ok'], reason=est['reason']))])

    def _rack_heading(self, obs, b):
        """Bias-free rack-front heading (rad): the fit on a model with zero base yaw and IMU roll and pitch. None if no fit."""
        fit = self._rack_fit(obs, b)
        return None if fit is None else fit[1]

    def _rack_fit(self, obs, b):
        """Rack-front fit from the head depth frame (policy sensors only): (range, heading), or None if no fit."""
        if self._rack_model is None:
            self._rack_model = _approach_model(self.root)
        m = self._rack_model
        d0 = mj.MjData(m)
        roll, pitch = tplace.imu_roll_pitch(self.imu)
        d0.qpos[0:3] = [0., 0., tplace.PLACE_BASE_Z]
        d0.qpos[3:7] = tplace.level_quat(roll, pitch)
        d0.qpos[7:] = np.asarray(obs.joints, float)
        depth = np.ascontiguousarray(obs.depth[::2, ::2]).astype(np.float32)
        hit = _rack_front(m, d0, depth, float(b), 0.0, noise_spec=getattr(self.nav, 'noise_spec', None))
        return None if hit is None else (float(hit[0]), float(hit[1]))

    def _dest_fit(self, obs, b):
        """DEVELOPMENT (TRIM_PLACE_REESTIMATE): (range, heading, lateral) from navigation's dock fit (rack_front_gap, the
        same estimator as the dock window), lateral = the rack post edge minus the fitted edge. Policy sensors only."""
        dest = getattr(self.nav, 'dest', None)
        if dest is None or getattr(dest, 'edge_y', None) is None:
            return None
        if self._rack_model is None:
            self._rack_model = _approach_model(self.root)
        m = self._rack_model
        d0 = mj.MjData(m)
        roll, pitch = tplace.imu_roll_pitch(self.imu)
        d0.qpos[0:3] = [0., 0., tplace.PLACE_BASE_Z]
        d0.qpos[3:7] = dest_fit_attitude(self.imu, roll, pitch, imu_yaw=DEST_FIT_IMU_YAW)
        d0.qpos[7:] = np.asarray(obs.joints, float)
        depth = np.ascontiguousarray(obs.depth[::2, ::2]).astype(np.float32)
        hit = rack_front_gap(m, d0, depth, float(b), 0.0, noise_spec=getattr(self.nav, 'noise_spec', None))
        if hit is None:
            return None
        return float(hit[0]), float(hit[1]), float(dest.edge_y - hit[2])

    def _held_roll(self):
        """The held left shoulder roll of this carry's pick arm (None when the hold is off)."""
        return getattr(getattr(getattr(self, 'pick', None), 'arm', None), 'left_roll', None)

    def _left_ref(self, t):
        """DEVELOPMENT (TRIM_PLACE_LEFT_HOLD): SONIC's left-arm reference follows the ramp, then holds the hold posture."""
        skill = getattr(self.nav, 'skill', None)
        if self._left is None or skill is None:
            return
        job, owner = skill.job, skill
        dest = getattr(self.nav, 'dest', None)
        if getattr(self.nav, 'stage', None) == 'dest_approach' and dest is not None and getattr(dest, 'job', None) is not None:
            job, owner = dest.job, dest     # the approach's own SONIC job (the walk skill is not running there; TRIM_PLACE_LEFT_EARLY)
        vals = tplace.left_hold_ramp(self._left['a0'], self._left['a1'], t, self._left['t0'])
        for aid, v in zip(self.left_ids, vals):
            job.targetq[aid] = float(v)
        from .left_rest import ref_hold_on, write_ref_roll     # TRIM_LEFT_REF_HOLD: the ramp must not replace the held roll reference
        if ref_hold_on():
            write_ref_roll(job, owner.m, self._held_roll())

    def install_ramp_hook(self, dest):
        """TRIM_DEST_RAMP_IN_HOLD: the left-arm ramp runs from the destination brake hold (no-op when the flag is off)."""
        if not RAMP_IN_HOLD:
            return
        _ramp_flags_check()
        if not getattr(dest, 'brake_hold', False):
            raise ValueError('TRIM_DEST_RAMP_IN_HOLD needs the brake hold (TRIM_DEST_BRAKE_HOLD=1)')
        dest.ramp_hook = _RampHook(self)
        self._ramp_hooked = True

    def _place_begin(self, obs):
        """Plan the insert once, from the dock estimates only. Any rejection holds the part and stops the run.
        Returns False while waiting for a head-depth frame (no plan yet), None once planned or rejected."""
        if getattr(self, '_ramp_hooked', False) and not getattr(self, '_hook_stand', False) and getattr(self.nav, 'dest', None) is not None and self.level_gate is None:
            # TRIM_DEST_RAMP_IN_HOLD: the stand starts on the first placement tick. _place_active() is False while the dock
            # wrist estimate is pending (dock_wait <= 50 ticks, 1 ms each), so the left arm has no SONIC reference for at most
            # that gap after dock-ready. Starting earlier would change the stage that the in-hand estimate waits on.
            self._hook_stand = True
            self.events.append([round(obs.t - self.t_hold, 3), 'hook stand start (dock wait %d ticks)' % self.dock_wait])
            self._start_stand(self.nav.dest, obs.joints, pbg.WAIT_MAX_S + 3.0, self.imu)
        def reject(why):
            self.place_status = dict(status='not placed', reason=why)
            if pbg.REESTIMATE and self._base_gate is not None:   # DEVELOPMENT: keep the gate diagnostics on a rejection
                self.place_status['base_gate'] = dict(frames=list(self._gate_log), misses=getattr(self._base_gate, 'n_miss', 0))
            self.events.append([round(obs.t - self.t_hold, 3), 'place not placed: ' + why])
        est = self.inhand_est
        if est is None or not est.get('ok') or est.get('T_wrist_part') is None:
            return reject('in-hand estimate rejected (%s)' % (None if est is None else est.get('reason')))
        dest = getattr(self.nav, 'dest', None)
        if dest is None:
            return reject('no destination fit')
        order_dest = self.order.get('destination')
        if order_dest is not None and order_dest != getattr(self.nav, 'dest_slot', None):
            return reject('destination mismatch: order %s, navigation %s' % (order_dest, getattr(self.nav, 'dest_slot', None)))
        if DOCK_ACCEPT_TIGHT:
            # Explicit tight acceptance (TRIM_DOCK_ACCEPT_TIGHT): the rack-front fit at the dock, not the navigation window.
            lat_err = abs(float(dest.goal[1]) - float(dest.y))
            rng_err = abs(float(dest.range) + float(dest.goal[0]))
            # Same yaw the window gate used (gyro-integrated dest quaternion + bias); missing fails closed.
            gy = getattr(dest, 'gate_yaw', None)
            yaw_err = math.degrees(abs(float(gy))) if gy is not None else float('inf')
            if lat_err > TIGHT_LAT_M or rng_err > TIGHT_RANGE_M or yaw_err > TIGHT_YAW_DEG:
                return reject('dock acceptance tight: lateral %.1f mm (limit %.0f), range %.1f mm (limit %.0f), yaw %.2f deg (limit %.1f)'
                              % (lat_err * 1e3, TIGHT_LAT_M * 1e3, rng_err * 1e3, TIGHT_RANGE_M * 1e3, yaw_err, TIGHT_YAW_DEG))
        if tplace.MEASURED_BASE and tplace.LEVEL_GATE:       # DEVELOPMENT, default off: wait for a settled in-band pelvis (every tick, before the depth wait)
            if self.level_gate is None:
                self.level_gate = tplace.LevelGate(obs.t, tilt=CARRY_TILT_GATE)
                # The gate waits on the SONIC stand it measures (same skill as the insert stand), not on frozen walk legs.
                # Seeded from the current integrated IMU, not the dock-time fit attitude.
                self._start_stand(dest, obs.joints, tplace.LEVEL_TIMEOUT_S + 1.0 + (tplace.LEFT_HOLD_S if tplace.LEFT_HOLD else 0.) + (pbg.WAIT_MAX_S if pbg.REESTIMATE else 0.), self.imu)
            if tplace.LEFT_HOLD and self._gate_ready:
                status, why = 'ready', None        # TRIM_PLACE_LEFT_HOLD: a gate that has passed stays passed (the ramp moves the pelvis)
            else:
                status, why = self.level_gate.update(obs.t, self.imu)
                if tplace.LEFT_HOLD and status == 'ready':
                    self._gate_ready = True
            if status == 'timeout':
                return reject('level gate: ' + why)
            if status == 'wait':
                return False
        if tplace.LEFT_HOLD and self.left_hold is not None:
            # DEVELOPMENT (TRIM_PLACE_LEFT_HOLD): the left arm moves to the hold posture before the plan (planner input below).
            if self._left is None:
                self._left = dict(t0=float(obs.t), a0=np.asarray(obs.joints, float)[15:22].copy(), a1=self.left_hold.copy())
                self.events.append([round(obs.t - self.t_hold, 3), 'left arm to hold start'])
                if self.level_gate is None:
                    # Docked navigation ignores the arm reference (zero output), so SONIC must stand for the ramp to act.
                    # The stand covers the ramp, the depth wait (cap 150 ticks) and margin; the plan then continues it.
                    self._start_stand(dest, obs.joints, tplace.LEFT_HOLD_S + 3.0 + (pbg.WAIT_MAX_S if pbg.REESTIMATE else 0.), self.imu)
            if not tplace.left_hold_done(obs.t, self._left['t0']):
                return False
        if getattr(obs, 'depth', None) is None:
            # The engine sends head depth every 100 ticks, not on the dock-ready tick: wait (legs held) for a depth frame.
            self.place_wait += 1
            if self.place_wait > (5000 if (pbg.REESTIMATE or _nav.ONE_NEW) else 150):   # flag on: the base gate's own timeout governs once it runs
                return reject('no head depth at dock (waited 150 ticks)' if not (pbg.REESTIMATE or _nav.ONE_NEW) else 'no head depth at dock (waited %d ticks)' % self.place_wait)
            return False
        part_id = self.order.get('part', 'part1')
        dest_slot = order_dest or getattr(self.nav, 'dest_slot', 'D01')
        try:
            if _nav.ONE_NEW:
                # TRIM_ONE_NEW item 3: rest is judged IN this stand. The stand holds for at least pbg.HOLD_MIN_S; the window is
                # scored at the END of the hold (place_base_gate.hold_judge); the plan base is the fit at the end of the hold
                # (fresh: the fit is taken on the tick the plan is made, no odometry drift is allowed since then).
                if getattr(self, '_one_hold', None) is None:
                    self._one_hold = []
                    self._one_hold_t0 = float(obs.t)
                    if self.level_gate is None and (self._left is None or self._left_early) and not getattr(self, '_hook_stand', False):
                        self._start_stand(dest, obs.joints, pbg.HOLD_MIN_S + 3.0, self.imu)
                fit = self._dest_fit(obs, dest.range)
                if fit is None:
                    if float(obs.t) - self._one_hold_t0 > pbg.HOLD_MIN_S + pbg.WAIT_MAX_S:
                        return reject('no fit during the %.0f s hold' % pbg.HOLD_MIN_S)
                    return False
                self._one_hold.append((float(obs.t), float(fit[0]) + float(dest.goal[0]), float(dest.goal[1]) - float(fit[2]), float(fit[1])))
                judged = pbg.hold_judge(self._one_hold, dest.range_tol, dest.window[0], dest.window[1])
                if not judged['ok'] and judged['reason'].startswith(('hold ', 'fewer')):
                    return False                      # still holding
                judged['dock_rest'] = bool(getattr(self.nav.dest, 'dock_rest', False))   # approach: at rest at the settle or timeout
                judged['accepted_at_rest'] = bool(judged['ok'] and judged['dock_rest'])  # TRIM_ONE_NEW (a)
                self.events.append([round(obs.t - self.t_hold, 3), 'hold judged: ' + json.dumps(judged)])
                if not judged['ok']:
                    return reject('window failed at the end of the %.0f s hold: %s' % (pbg.HOLD_MIN_S, judged['reason']))
                self._place_fit0 = fit
                base = tplace.base_estimate(fit[0], fit[2], fit[1])
                heading = fit[1]
                self.hold_record = judged
            elif pbg.REESTIMATE:
                # DEVELOPMENT, default off: the plan base uses a fresh range and heading from the head depth, after the base
                # estimate has been steady for pbg.STABLE_S. The lateral y stays the dock fit (not refit here).
                if self._base_gate is None:
                    self._base_gate = pbg.BaseGate()
                    self._gate_log = []
                    if self.level_gate is None and (self._left is None or self._left_early) and not getattr(self, '_hook_stand', False):
                        # the legs need a standing controller during the wait; the insert continues this stand
                        self._start_stand(dest, obs.joints, pbg.WAIT_MAX_S + 3.0, self.imu)
                fit = self._dest_fit(obs, dest.range)
                # diagnostics only (not in the gate): both fits on every waited frame, for the miss rates per component
                try:
                    rk = self._rack_fit(obs, dest.range)
                except Exception:
                    rk = None
                self._gate_log.append([round(float(obs.t), 3), None if fit is None else [round(v, 4) for v in fit],
                                       None if rk is None else [round(v, 4) for v in rk]])
                if fit is None:
                    # a missing fit is "not yet steady": the stability window and the WAIT_MAX_S timer are unchanged
                    if self._base_gate.miss(obs.t):
                        return reject('base estimate not steady within %.1f s (%d missed fits)' % (pbg.WAIT_MAX_S, self._base_gate.n_miss))
                    return False
                self._base_gate.update(obs.t, fit[0], fit[1], fit[2])
                if not self._base_gate.stable(obs.t):
                    if self._base_gate.waiting_too_long(obs.t):
                        return reject('base estimate not steady within %.1f s' % pbg.WAIT_MAX_S)
                    return False
                self._place_fit0 = fit
                base = tplace.base_estimate(fit[0], fit[2], fit[1])
                heading = fit[1]
            else:
                heading = self._rack_heading(obs, dest.range)
                if heading is None:
                    return reject('rack-front fit failed at dock')
                if tplace.MEASURED_BASE:          # DEVELOPMENT, default off: IMU tilt and leg-encoder height (policy sensors only)
                    base = tplace.measured_base_estimate(self.root, self.imu, obs.joints, dest.range, dest.y, heading)
                else:
                    base = tplace.base_estimate(dest.range, dest.y, heading)
            plan_joints = np.asarray(obs.joints, float).copy()
            if self._left is not None:
                plan_joints[15:22] = self._left['a1']         # the planner takes the hold left arm (TRIM_PLACE_LEFT_HOLD)
            if PLAN_DUMP:
                # DIAGNOSTIC (TRIM_PLACE_PLAN_DUMP=<file>): the exact planner inputs, for offline replay. Changes no command.
                import pickle
                with open(PLAN_DUMP, 'wb') as fh:
                    pickle.dump(dict(base=np.asarray(base, float), T_wrist_part=np.asarray(est['T_wrist_part'], float),
                                     plan_joints=plan_joints, candidate=self.pick.candidate, order=self.pick.arm.order,
                                     dest_slot=dest_slot, part_id=part_id, root=str(self.root), t=float(obs.t),
                                     dest_range=float(dest.range), dest_y=float(dest.y), fit0=self._place_fit0,
                                     heading_dock=float(heading), reestimate=bool(pbg.REESTIMATE)), fh)
            segs, rep = tplace.plan_insert(self.root, base, est['T_wrist_part'], plan_joints, self.pick.candidate,
                                           self.pick.arm.order, dest_slot=dest_slot, part_id=part_id,
                                           left_roll=getattr(self.pick.arm, 'left_roll', None))
            _pb_log = os.environ.get('TRIM_PLACE_BEGIN_LOG', '')
            if _pb_log:
                # Policy-side place-begin record (the planner's inputs as the policy holds them; no evaluator-side values). The engine
                # reads this file on the same tick (engine.py, the logging side) and never sends it back to the policy.
                _src = ('reestimate_imu_yaw_fit' if (pbg.REESTIMATE and DEST_FIT_IMU_YAW) else
                        'reestimate_fit' if pbg.REESTIMATE else 'dock_rack_heading')
                try:
                    with open(_pb_log, 'w') as _fh:
                        json.dump(dict(t=round(float(obs.t), 4), dest_slot=dest_slot, reestimate=bool(pbg.REESTIMATE),
                                       heading_source=_src, base_xyz=[float(base[0]), float(base[1]), float(base[2])],
                                       base_wxyz=[float(v) for v in base[3:7]], yaw_rad=float(heading),
                                       dest_range=float(dest.range), dest_y=float(dest.y)), _fh)
                except OSError:
                    pass          # logging only: a failed write changes no command
        except Exception as exc:                       # any setup or planner failure (Unreachable, hand-part check, ...): hold
            return reject('placement setup: %s: %s' % (type(exc).__name__, str(exc)[:200]))
        a = self.pick.arm
        self.place = tplace.SegmentTrack(segs, a.kp, a.kd, a.limit, insert_len_m=rep.get('insert_len_m'))
        # Legs: navigation returns zero torque in its docked stage, so the insert runs under the same SONIC stand that the
        # stand experiment uses (navigation stage 'stand_test', one stand item for the whole insert plus a margin).
        # A fresh skill from the dock, as navigation's own leg-3 handover does (the walking skill is stale here).
        if self.level_gate is None and self._left is None and not (pbg.REESTIMATE and self._base_gate is not None):
            skill = self.nav._new_skill(dest.imu, -float(dest.range), float(dest.y), float(dest.range), 0., obs.joints)
            if STAND_HEADING_HOLD:
                skill.network.heading_hold = float(self._dock_yaw if self._dock_yaw is not None else quat_yaw(dest.imu))
            if _nav.ONE_NEW and getattr(dest, 'brake_hold_set', False) and dest.network.heading_hold is not None:
                skill.network.heading_hold = float(dest.network.heading_hold)   # TRIM_ONE_NEW (1b): the held reference (with any shift) carries into the placement stand
        elif self.nav.act is not None and self.nav.act[0] == 'stand':
            # Gate active: the stand the gate measured continues on the same skill (no restart). Drop the gate's stand
            # item so the insert's stand item starts on the next block.
            self.nav.act = None
        # margin: the stand outlasts a stall hold and the backout (at most the insert time again)
        insert_s = max((float(sg[1]) for sg in segs if sg[0] == 'insert'), default=0.)
        self.nav.plan = [('stand', sum(float(sg[1]) for sg in segs) + 1.0 + tplace.STALL_HOLD_S + insert_s)]
        self.nav.stage = 'stand_test'
        self.place_report = dict(hold=getattr(self, 'hold_record', None), base=[round(float(v), 4) for v in base], range_m=round(float(dest.range), 4),
                                 lateral_m=round(float(dest.y), 4), heading_rad=round(heading, 5),
                                 part=part_id, dest_slot=dest_slot, level_gate_rule=(self.level_gate.rule if self.level_gate is not None else None),
                                 segments=[[n, round(float(s), 3)] for n, s, _, _ in segs],
                                 planner={k: v for k, v in rep.items() if isinstance(v, (int, float, str))})
        if pbg.REESTIMATE:   # DEVELOPMENT: the gate's per-frame log (diagnostics), flag on only
            self.place_report['base_gate'] = dict(frames=list(self._gate_log), misses=getattr(self._base_gate, 'n_miss', 0))
        self.events.append([round(obs.t - self.t_hold, 3), 'place planned: ' + json.dumps(dict(base=self.place_report['base'], heading_rad=self.place_report['heading_rad']))])

    def _place_active(self):
        """True while the placement stage owns the stop decision (insert, gate wait, or the dock wait for the insert)."""
        if not TRANSFER_PLACE or getattr(self, '_run_b', False):      # run B: never, also not when the navigation docks
            return False
        if self.place is not None or self.place_status is not None or self.level_gate is not None or self._base_gate is not None:
            return True
        if self._left is not None and not self._left_early:
            return True                                  # _left: the left-arm ramp (TRIM_PLACE_LEFT_HOLD) has started
        if getattr(self, '_hook_stand', False):
            return True                                  # TRIM_DEST_RAMP_IN_HOLD: the stand is up (stage 'stand_test'); the placement owns the stop
        return self.nav.stage == 'docked' and (self.dock_inhand is None or self.dock_done or self.dock_wait > 50)

    def _start_stand(self, dest, joints, seconds, quat):
        """Fresh SONIC stand for `seconds` at the dock (navigation's stand_test stage), seeded from `quat`."""
        skill = self.nav._new_skill(quat, -float(dest.range), float(dest.y), float(dest.range), 0., joints)
        if STAND_HEADING_HOLD:
            # the stand faces the dock-ready heading for its whole life (no xy re-anchor: heading only)
            skill.network.heading_hold = float(self._dock_yaw if self._dock_yaw is not None else quat_yaw(quat))
        self.nav.plan = [('stand', float(seconds))]
        self.nav.stage = 'stand_test'

    def _place_reason(self, obs, status):
        """Stop reason for the placement stage ('' while the insert runs). Navigation failures stop the run first."""
        if status.get('fail') or self.nav.stage == 'failed':
            return 'carry failed: ' + str(status.get('reason', 'navigation failed'))
        if self.place is None and self.place_status is None:
            if self.nav.stage != 'docked' and self._left is None and self.level_gate is None and self._base_gate is None:
                # the plan uses the dock estimates only: no planning while the carry walks. Once _place_begin has started a
                # stand (level gate or LEFT_HOLD ramp) the stage is 'stand_test', so the guard only holds before that start.
                return ''
            if self._place_begin(obs) is False and self.place_status is None:
                return ''                            # no depth frame yet: legs held, try again next tick
        if self.place_status is not None:
            return 'place not placed: ' + self.place_status['reason']
        if not self.place.done and self.nav.stage == 'done':
            return 'place aborted: the stand ended before the insert'
        if pbg.REESTIMATE and self._place_fit0 is not None and not self.place.done and getattr(obs, 'depth', None) is not None:
            # DEVELOPMENT, default off: the live base fit left the plan's fit: stop, do not continue on a stale plan
            dest = getattr(self.nav, 'dest', None)
            try:
                fit = None if dest is None else self._dest_fit(obs, dest.range)
            except Exception as exc:                  # a fit error stops the insert (never continues on the plan unchecked)
                return 'place base drift abort: fit error %s' % type(exc).__name__
            if fit is None:
                return 'place base drift abort: no fit'
            exceeded, dev = pbg.drift(self._place_fit0, fit)
            if exceeded:
                self.events.append([round(obs.t - self.t_hold, 3), 'place base drift: ' + json.dumps(dev)])
                return 'place base drift abort'
        if not self.place.done:
            return ''
        if self.place.stall is not None:
            self.events.append([round(obs.t - self.t_hold, 3), 'place stall: ' + json.dumps(self.place.stall)])
            return 'place stall abort'
        return 'place sequence complete'

    def _place_law(self, obs):
        """Placement segments on the actuator-order PD law (arm, hand and waist; legs stay with navigation)."""
        a = self.pick.arm
        cmd, stalled = self.place.step(obs.joints, obs.rates, a.order)
        if stalled:
            self.events.append([round(obs.t - self.t_hold, 3), 'place stall tick'])
        return cmd

    def _squeeze(self, tgt):
        """Overdrive the finger targets past the closed hold by SQUEEZE times the open-to-closed span (experiment)."""
        if SQUEEZE == 0.0 and INDEX_SQUEEZE == 0.0:
            return tgt
        a = self.pick.arm
        m = self.m
        cand = self.pick.candidate
        span_joint = a.fingers_q(cand['close']) - a.fingers_q(cand['open'])     # joint order (a.fingers)
        out = np.array(tgt, float)
        span = np.zeros(7); lo = np.zeros(7); hi = np.zeros(7); frac = np.zeros(7)
        for k in range(7):                                                      # actuator order (the Pick target's order)
            jid = int(a.motor[-7 + k])                                          # a.motor holds joint ids, actuator order
            j = a.fingers.index(m.joint(jid).name)
            span[k] = span_joint[j]; lo[k], hi[k] = m.jnt_range[jid]
            frac[k] = SQUEEZE + (INDEX_SQUEEZE if 'index' in m.joint(jid).name else 0.)
        out[-7:] = np.clip(out[-7:] + frac * span, lo, hi)                  # overdrive, within the finger joint range
        self.squeeze_log = dict(fraction=SQUEEZE, index_fraction=INDEX_SQUEEZE, span_rad=[round(float(v), 4) for v in span])
        return out

    def _walk_start(self, obs):
        base = observe_qpos(self.root, self.slot)
        rng = -float(base[0])
        self.nav.start(self.imu.copy(), rng, float(base[1]), rng, obs.joints)
        self.t_seed = float(obs.t)

    def _log_sonic(self, obs):
        """DEVELOPMENT logging only (TRIM_SONIC_LOG=<file>): one JSON line per control tick with the navigation stage, the
        active action, and the SONIC request the walking and approach networks last received. Reads state only."""
        if self._sonic_fh is None:
            self._sonic_fh = open(os.environ['TRIM_SONIC_LOG'], 'a', buffering=1)
        rec = dict(t=round(float(obs.t), 4), stage=str(self.nav.stage),
                   act=None if self.nav.act is None else str(self.nav.act[0]))
        rec['imu'] = [round(float(v), 6) for v in self.imu]   # the policy's own attitude (wxyz), logging only
        for name in ('skill', 'dest'):
            obj = getattr(self.nav, name, None)
            net = getattr(obj, 'network', None) if obj is not None else None
            req = getattr(net, 'last_request', None) if net is not None else None
            rec[name] = None if req is None else dict(req)
        self._sonic_fh.write(json.dumps(rec, default=float) + '\n')

    def _make_balance(self, t, joints, imu_quat):
        """DEVELOPMENT (TRIM_INSERT_CONT): balance hold for the legs, LQR, switched in later by the continuation."""
        import trimstack.standhold as SH
        return SH.BalanceHold(self.m, 'right_wrist_yaw_link', float(os.environ.get('PART_KG', '0.135')), self._leg_ids,
                              None, request_t=float(t), controller='lqr')

    def _own_state(self, t, joints, imu_quat):
        """Policy-side state (TRIM_INSERT_STATE=own): attitude = the policy's IMU attitude; pelvis from the encoders, that attitude and
        the planted soles (insert_cont.own_pelvis); W = the dock in-hand estimate if ok, else the library prior inv(T_part_hand).
        Never reads the harness channel."""
        from . import insert_cont as IC
        from .foot_flat import FootFlat
        if getattr(self, '_own_ff', None) is None:
            self._own_ff = FootFlat(self.m)
        p, q = IC.own_pelvis(self._own_ff, joints, imu_quat)
        est = self.inhand_est
        if est and est.get('ok') and est.get('T_wrist_part') is not None:
            W = np.asarray(est['T_wrist_part'], float); self._own_w_src = 'dock in-hand estimate'
        else:
            # the library value is a labelled fallback only (run.json 'W source: library prior' through the insert log state_src)
            W = np.linalg.inv(np.asarray(self.pick.candidate['T_part_hand'], float))
            why = 'no dock estimate yet' if est is None else ('dock estimate refused: %s' % est.get('reason'))
            self._own_w_src = 'library prior (W source: library prior; ' + why + ')'
        self._last_own = (np.asarray(W, float).copy(), np.asarray(p, float).copy(), np.asarray(q, float).copy(), self._own_w_src)
        return W, p, q

    def _own_src(self):
        return ('own: attitude policy IMU, pelvis encoders + planted soles, W ' + getattr(self, '_own_w_src', 'not yet set'))

    def feed_truth(self, truth):
        """Harness-only (S0-15 insert mode): stores the diagnostic truth for the insert arm (see policy.Mission.feed_truth)."""
        if os.environ.get('TRIM_INSERT_STATE', 'truth') == 'own':
            raise ValueError('harness truth refused: TRIM_INSERT_STATE=own')
        if not self._insert_mode:
            raise ValueError('harness truth refused: not TRIM_INSERT_CONT=insert')
        if truth is None:
            self._truth_now = None; self._truth_t = None
            return
        if len(truth) != 4:
            raise ValueError('harness truth must carry its time (W, pelvis pos, pelvis quat, t)')
        self._truth_now = (np.asarray(truth[0], float), np.asarray(truth[1], float), np.asarray(truth[2], float))
        self._truth_t = float(truth[3])

    def _fresh_truth(self, t):
        """The harness truth at time t, or None when it is missing or older than one tick (N4): a stale value is never used."""
        if getattr(self, '_truth_now', None) is None or getattr(self, '_truth_t', None) is None:
            return None
        return self._truth_now if abs(float(t) - self._truth_t) <= 1.5e-3 else None

    def _push_leg_load(self, cmd):
        """L2 ring: the command this tick returns (TRIM_LEG_LOAD=1 only; the ring lives on the walk's skill)."""
        if (os.environ.get('TRIM_LEG_LOAD') or '0') != '1':
            return
        lg = getattr(getattr(self.nav, 'skill', None), 'leg_load', None)
        if lg is not None:
            lg.ring_push(cmd)

    def tick(self, obs):
        self.ticks += 1
        # Insert mode only: diagnostic engine truth (W, pelvis pos, pelvis quat) supplied with the observation, never read otherwise.
        if getattr(obs, 'truth', None) is not None:
            raise ValueError('a truth field on the sensor sample is refused: truth comes only from the harness message (feed_truth)')
        if os.environ.get('TRIM_SONIC_LOG'):
            self._log_sonic(obs)     # logging only: reads the request state, changes no command
        insert_wrist = bool(getattr(self, '_insert_mode', False) and getattr(self, '_wrist_asked', False))
        if self.dock_inhand is not None and not self.dock_done and (dock_wrist_allowed(self.nav.stage, getattr(obs, 'wrist_depth', None) is not None)
                                                                    or (insert_wrist and getattr(obs, 'wrist_depth', None) is not None)):
            self._dock_in_hand(obs)
        if obs.t > self.t_imu:
            mj.mju_quatIntegrate(self.imu, np.asarray(obs.gyro, float), float(obs.t) - self.t_imu)
        self.t_imu = max(self.t_imu, float(obs.t))
        if STAND_HEADING_HOLD and self._dock_yaw is None and self.nav.stage == 'docked':
            self._dock_yaw = quat_yaw(self.imu)   # policy estimate only (IMU integration), never truth
        if self.t_posture is None:
            self.t_posture = float(obs.t)
            self.events.append([round(obs.t - self.t_hold, 3), 'carry posture start'])
        if GRIP_EFFORT and self.grip is None:
            self._grip_start(obs)
        if self.phase == 'posture' and self.t_posture is not None and self.plan is None and self.posture.get('status') is None:
            self.plan = self._plan_posture(np.asarray(obs.joints, float)[self.pick.arm.order])
            self.events.append([round(obs.t - self.t_hold, 3), 'posture plan: ' + str(self.posture)])
        if self.grip_watch is not None:
            self._watch_grip(obs)
            if self.phase == 'posture' and self.grip_watch.reason:
                return self._posture_end(obs)
        if self.phase == 'posture':
            if self.plan is None and os.environ.get('TRIM_CHAR'):
                # Characterisation (TRIM_CHAR only): the segment must start from the carry posture, so a failed plan ends the run.
                self.done = True
                self.reason = 'char carry posture not planned: ' + str(self.posture.get('reason', self.posture.get('stage')))
                tau = np.zeros(43)
                tau[self.idx] = self._pick_law(obs.joints, obs.rates)[self.idx]
                return tau, 'Carry posture', 0., self.reason, dict(carry=dict(t=round(obs.t, 4), event=None))
            if self.plan is None:
                # No feasible posture: hold as before and start the walk immediately.
                self.phase = 'walk'
                self._walk_start(obs)
            else:
                u = obs.t - self.t_posture
                cmd, tgt, ff = self._posture_law(obs.joints, obs.rates, u)
                if u >= POSTURE_S:
                    self.target, self.ff = self._squeeze(tgt), ff
                    self.phase = 'walk'
                    self._walk_start(obs)
                    self.events.append([round(obs.t - self.t_hold, 3), 'carry walk start'])
                    if SQUEEZE != 0.0 or INDEX_SQUEEZE != 0.0:
                        self.events.append([round(obs.t - self.t_hold, 3), 'finger squeeze ' + json.dumps(self.squeeze_log)])
                self._push_leg_load(cmd)
                return cmd, 'Carry posture', 0., '', None
        # Walk phase: navigation drives the legs. Held joints stay on the Pick law at the final carry posture.
        depth = None if obs.depth is None else np.ascontiguousarray(obs.depth[::2, ::2])
        frame = None if depth is None else obs.frame_s
        if (LEFT_EARLY and pbg.REESTIMATE and TRANSFER_PLACE and tplace.LEFT_HOLD and self._left is None
                and self.left_hold is not None and self.nav.stage == 'dest_approach'):
            # DEVELOPMENT (TRIM_PLACE_LEFT_EARLY): start the left-arm ramp during the approach, not at the dock
            self._left = dict(t0=float(obs.t), a0=np.asarray(obs.joints, float)[15:22].copy(), a1=self.left_hold.copy())
            self._left_early = True
            self.events.append([round(obs.t - self.t_hold, 3), 'left arm to hold start (approach)'])
        self._left_ref(obs.t)                 # DEVELOPMENT (TRIM_PLACE_LEFT_HOLD): no-op unless the left-arm ramp has started
        live_place = tplace.SONIC_REF_LIVE and self.place is not None and not self.place.done
        if live_place:
            # DEVELOPMENT (TRIM_PLACE_SONIC_REF=live): SONIC's arm/waist reference follows the placement segment's last
            # commanded posture. Written before nav.step so SONIC reads it this tick (one-tick lag from the PD law).
            skill = getattr(self.nav, 'skill', None)
            if skill is not None and self.place.last_target is not None:
                tplace.live_ref_update(skill.job.targetq, self.pick.arm.order, self._ref_ids, self.place.last_target)
        elif CARRY_REF == 'hold':
            # SONIC's reference for arm/waist slots comes from job.targetq (navigation sets HOME).
            # Point it at the actual carry hold target so the tracker's reference matches the held arm.
            for j, jid in enumerate(self.pick.arm.order):
                if jid in self._ref_ids:
                    self.nav.skill.job.targetq[jid] = self.target[j]
        tau, status = self.nav.step(obs.t, obs.joints, obs.rates, obs.gyro, obs.accel, depth, frame, None)
        tau = np.array(tau, float)
        if self._cont is not None and self.nav.stage == 'done' and self._cont.state == 'wait':
            # navigation finished with no take-over (S0-15): end FAILED; this tick applies the previous command, not zero
            self._cont.fail('FAILED: transit stand ended with no take-over (navigation done)')
            if self._last_tau is not None:
                tau = self._last_tau.copy()
        if getattr(self, '_run_b', False):
            from .run_b_live import placing_started
            why = placing_started(self)
            if why:                       # before any law of this tick: the last command stays, the run ends by name
                self._cont._finish('FAILED: run B stopped: the placing path of the carry has started (%s) at %.3f s' % (why, obs.t))
                self.done, self.reason = True, self._cont.reason
                return (tau if self._last_tau is None else self._last_tau.copy()), 'Carry walk', float(self.pick.grip_effort), self.reason, None
        dest = getattr(self.nav, 'dest', None)
        if dest is not None and TICK_LOG and int(round(obs.t * 1000)) % 20 == 0:
            # Per-tick command study (TRIM_TICK_LOG, logging only, default off, 50 Hz): navigation's output twist, the request
            # locomotion received (sim_kitting SonicRackLocomotion.last_request), and the approach state.
            tw = getattr(dest, 'last_twist', None)
            # 8th field (logging only): servo terms of the dock window at this tick: ex, ey, and the window test.
            ex_l = float(dest.range + dest.goal[0])
            ey_l = float(dest.goal[1] - dest.y)
            yaw_l = float(getattr(dest, 'gate_yaw', None) or 0.)     # the window gate's yaw (the decision's own term)
            self.tick_log.append([round(float(obs.t), 4), self.nav.stage, getattr(dest, 'stage', None),
                                  bool(getattr(dest, 'retry_stage', False)), getattr(dest, 'halt', None),
                                  None if tw is None else [round(float(x), 5) for x in np.asarray(tw, float)],
                                  getattr(dest.network, 'last_request', None),
                                  dict(ex=round(ex_l, 4), ey=round(ey_l, 4), yaw=round(yaw_l, 4),
                                       win=None if getattr(dest, 'window', None) is None else bool(dest._window_ok(yaw_l)),
                                       ramp=bool(getattr(dest, 'ramp_started', False)),
                                       u=None if self._left is None else round(min(1., max(0., (float(obs.t) - self._left['t0']) / tplace.LEFT_HOLD_S)), 4))])
        if dest is not None and os.environ.get('TRIM_DEST_LOG') and int(round(obs.t * 1000)) % 100 == 0:
            # Per-100-ms record of the destination approach's visual state (experiment log, default off).
            self.dest_log.append([round(float(obs.t), 3), self.nav.stage, round(float(dest.range), 4),
                                  round(float(dest.y), 4), bool(dest.acquired), round(float(self.nav.skill.p[0]), 4),
                                  round(float(self.nav.skill.p[1]), 4), dest.info.get('dest_fit'),
                                  getattr(dest, 'reason', None), round(float(getattr(self.nav.skill, 'yaw_u', 0.)), 4),
                                  round(float(dest.bias), 5),   # 11th field: rack-front fit heading (evaluation log; the accepted fit's bias)
                                  None if getattr(dest, 'gate_yaw', None) is None else round(float(dest.gate_yaw), 5),   # 12th: window-gate yaw (None before the first walk tick)
                                  round(float(getattr(self.nav.skill, 'heading', 0.)), 5),  # 13th: skill heading (frozen at approach start if not updated)
                                  None if getattr(dest, 'steer_target', None) is None else round(float(dest.steer_target), 5)])  # 14th: steering target heading (STEER only)
            if int(round(obs.t * 1000)) % 5000 == 0 and os.environ.get('TRIM_DEST_LOG'):
                # Periodic flush (logging only, TRIM_DEST_LOG set): a run cut by the trial clock still leaves its approach log.
                with open(os.environ['TRIM_DEST_LOG'], 'w') as f:
                    json.dump(dict(rows=self.dest_log, reason='periodic', lat_pulse=getattr(dest, 'lp_log', None)), f, default=str)
                if getattr(dest, 'retry_log', None) is not None:
                    with open(os.environ['TRIM_DEST_LOG'] + '.retry.json', 'w') as f:
                        json.dump(dict(retry=list(dest.retry_log)), f, default=str)
                if TICK_LOG:
                    # Periodic flush of the tick log too: a trial-clock timeout skips the end-of-phase write.
                    with open(os.path.join(os.path.dirname(os.environ['TRIM_DEST_LOG']), 'tick_log.json'), 'w') as f:
                        json.dump(dict(rows=self.tick_log, reason='periodic'), f, default=str)
        if _nav.ONE_CONTROLLER:
            # TRIM_ONE_CONTROLLER: the legs are the shared SONIC output in every stage; no constant hold.
            if self.dock_inhand is not None and not self.dock_done and self.nav.stage == 'docked':
                self.dock_wait += 1
        elif self.dock_inhand is not None and not self.dock_done and self.nav.stage == 'docked':
            # Waiting for the dock frame: keep the last walking leg command, not zero torque. Capped at 0.5 s.
            self.dock_wait += 1
            if self._legs is not None:
                tau[self._leg_ids] = self._legs
        elif TRANSFER_PLACE and self.nav.stage == 'docked' and self.place is None and self.place_status is None and self._legs is not None:
            # Placement waiting for its depth frame (or the tick the dock completes): hold the last leg command.
            tau[self._leg_ids] = self._legs
        elif self.nav.stage != 'docked':
            self._legs = tau[self._leg_ids].copy()
        if self.place is not None and not self.place.done:
            tau[self.idx] = self._place_law(obs)[self.idx]
        else:
            tau[self.idx] = self._pick_law(obs.joints, obs.rates)[self.idx]
        cont_reason = ''
        if self._cont is not None:
            if self.nav.stage == 'done' and self._last_tau is not None:
                # navigation is finished: the actuators outside the carry's arm/hand/waist and the legs hold their last applied command
                # the legs are NOT held here (coordinator 2026-12-23): they keep navigation's output
                other = np.setdiff1d(np.arange(len(tau)), np.concatenate([self.idx, self._leg_ids]))
                tau[other] = self._last_tau[other]
            res = self.nav.results
            leg_done = leg_done_gate(res, self.nav.plan, self.nav.act, self.nav.stage)
            if self.grip_watch is not None and self.grip_watch.reason and self._cont.state == 'wait':
                self._no_take_over(obs, leg_done)
            if getattr(self, '_run_b', False):
                from .run_b_live import further_picture
                further_picture(self, obs.t)
            if getattr(self._cont, 'wrist_request', False) and not getattr(self, '_wrist_asked', False) and self.dock_inhand is not None:
                self._wrist_asked = True; self.wrist_out = True; self._cont.wrist_request = False
                self.events.append([round(obs.t - self.t_hold, 3), 'insert: wrist frame requested at the feet gate (one frame)'])
            prev_legs = self._last_legs if self._last_legs is not None else tau[self._leg_ids].copy()
            prev_arm = None if self._last_tau is None else self._last_tau[self._cont.arm_ids]
            if getattr(self._cont, 'tick_hook', None) is not None:   # run B hook only (flag on): copies, never read back
                new_depth = getattr(obs, 'depth', None) is not None     # a depth frame exists on its own tick only
                odo = getattr(getattr(self.nav, 'skill', None), 'p', None)
                odo, by_load = gate_position(self.nav, self._cont, odo)
                self._cont.sensor_feed = dict(t=float(obs.t), gyro=np.array(obs.gyro, float, copy=True),
                                              accel=np.array(obs.accel, float, copy=True),
                                              rates=np.array(obs.rates, float, copy=True),
                                              joints=np.array(obs.joints, float, copy=True),
                                              imu=np.array(self.imu, float, copy=True),
                                              odometry_xy=None if odo is None else [float(odo[0]), float(odo[1])], **by_load,
                                              depth=(np.array(obs.depth, np.float32) if (os.environ.get('TRIM_RUN_B') in ('rest', '1') and os.environ.get('TRIM_RUN_B_DEPTH', 'full') != 'half') else np.ascontiguousarray(obs.depth[::2, ::2]).astype(np.float32)) if new_depth else None,
                                              depth_t=float(obs.t) if new_depth else None,
                                              depth_joints=np.array(obs.joints, float, copy=True) if new_depth else None)
                if getattr(self, '_run_b', False):
                    from .run_b_live import wrist_feed
                    self._cont.sensor_feed.update(wrist_feed(obs))
            legs, arm_t, cont_reason = self._cont.update(obs.t, obs.joints, obs.rates, obs.gyro, self.imu, leg_done,
                                                         prev_legs, prev_arm)
            if legs is not None:
                tau[self._leg_ids] = legs
                if arm_t is not None:
                    tau[self._cont.arm_ids] = arm_t
                if getattr(self, '_waist_mode', 'off') == 'diff':
                    tau = self._waist_apply(tau, obs)
            if getattr(self, '_run_b', False):
                live = self._cont.insert.get('run_b')
                self.run_b_out = live.new_events() if live is not None else []
                if live is not None:
                    live.note_fingers(self)
            last = getattr(self, '_last_own', None)
            self._cont.record_tick(t=obs.t, joints=obs.joints, rates=obs.rates, gyro=obs.gyro, attitude=self.imu,
                                   leg_done=leg_done, W=None if last is None else last[0], pelvis=None if last is None else np.r_[last[1], last[2]],
                                   W_src=('none' if last is None else last[3]), prev_legs=prev_legs, prev_arm=prev_arm,
                                   out_legs=legs, out_arm=arm_t)
        packet = None
        if status.get('event'):
            self.events.append([round(obs.t - self.t_hold, 3), status['event']])
            packet = {'carry': dict(t=round(obs.t, 4), event=status['event'])}
        vis = self.nav.pop_char_visual() if hasattr(self.nav, 'pop_char_visual') else None   # TRIM_CHAR only
        if vis is not None:
            packet = dict(packet or {'carry': dict(t=round(obs.t, 4), event=None)}, char_visual=vis)
        reason = ''
        if STAND_TEST_S > 0 and self.nav.stage == 'done':
            reason = 'stand test complete'
        if getattr(self.nav, 'transit_test', False):
            # Transit test: leg records go to TRIM_TRANSIT_LOG as each leg finishes (survives a timeout or fall);
            # the carry ends when its plan is done (no destination approach, no zero-torque tail).
            if os.environ.get('TRIM_TRANSIT_LOG') and len(self.nav.results) != getattr(self, '_tlog_n', -1):
                os.makedirs(os.path.dirname(os.path.abspath(os.environ['TRIM_TRANSIT_LOG'])), exist_ok=True)
                with open(os.environ['TRIM_TRANSIT_LOG'], 'w') as _f:
                    json.dump(list(self.nav.results), _f, indent=1, default=float)
                self._tlog_n = len(self.nav.results)
            if self.nav.stage == 'done' and self._cont is None:
                reason = 'transit test complete'
        if self._place_active():
            reason = self._place_reason(obs, status)      # '' while the insert runs
        elif self.nav.stage == 'docked' and (self.dock_inhand is None or self.dock_done or self.dock_wait > 50):
            # With the dock wrist estimate on, the stop waits one tick for the frame and the estimate (dock_done).
            reason = 'docked with part'
        elif status.get('fail'):
            reason = 'carry failed: ' + str(status.get('reason', ''))
        if self._cont is not None and cont_reason:
            reason = cont_reason
        elif self._cont is not None and reason and self._cont.state != 'done':
            self._cont.fail('carry ended: ' + str(reason))        # every other exit still writes TRIM_INSERT_LOG
            reason = self._cont.reason
        if not reason and getattr(self.nav, 'char_done', False):   # TRIM_CHAR only: segment and hold finished
            reason = 'char segment complete'
        if reason:
            self.done = True
            self.reason = reason
            if os.environ.get('TRIM_DEST_LOG'):
                with open(os.environ['TRIM_DEST_LOG'], 'w') as f:
                    json.dump(dict(rows=self.dest_log, reason=reason, lat_pulse=getattr(getattr(self.nav, 'dest', None), 'lp_log', None)), f, default=str)
            if TICK_LOG and os.environ.get('TRIM_DEST_LOG'):
                # Beside the dest log (same run folder): one record per 20 ticks.
                with open(os.path.join(os.path.dirname(os.environ['TRIM_DEST_LOG']), 'tick_log.json'), 'w') as f:
                    json.dump(dict(rows=self.tick_log, reason=reason), f, default=str)
            if PI_ON and os.environ.get('TRIM_PI_LOG'):
                with open(os.environ['TRIM_PI_LOG'], 'w') as f:
                    pi = self.nav.skill.__dict__.get('_pi', {})
                    json.dump(dict(rows=pi.get('log', []), lat=pi.get('lat', []), reason=reason), f)
            self.dock_est = dict(odometry_xy=[round(float(v), 4) for v in self.nav.skill.p],
                                 heading_rad=round(float(self.nav.skill.heading), 4),
                                 stage=self.nav.stage, events=self.events,
                                 # Handoff for the insertion side: encoders (motor order), the visual/odometry dock estimate
                                 # above, the in-hand prior (grasp library, design info) and the carry posture used.
                                 encoders=[round(float(v), 5) for v in np.asarray(obs.joints, float)],
                                 in_hand_prior=self.inhand_source if self.__dict__.get('inhand_source') else None,
                                 carry_posture=self.qplan if self.__dict__.get('qplan') else None,
                                 insert_target=dict(x=INSERT_X, y=INSERT_Y, yaw=0.0),
                                 window_band=getattr(self.nav, 'band_record', None),   # TRIM_DEST_WINDOW_BAND: grasp, goal[0], band (None when off)
                                 dest_goal0=float(self.nav.dest.goal[0]) if getattr(self.nav, 'dest', None) is not None else None,
                                 dest_retries=list(getattr(self.nav.dest, 'retry_log', [])) if getattr(self.nav, 'dest', None) is not None else [])
            _lg = getattr(getattr(self.nav, 'skill', None), 'leg_load', None)
            if (os.environ.get('TRIM_LEG_LOAD') or '0') == '1' and _lg is not None:
                # switch 1 record (review finding 1): the leg-load position, refused blocks, blocks used, the program's own p at the end
                self.dock_est['leg_load'] = dict(p=[round(float(v), 4) for v in _lg.p], refused=int(_lg.refused), blocks=len(_lg.rows), dropped=int(_lg.dropped), no_load=int(_lg.no_load), stopped_at_the_gate=bool(_lg.stopped),
                                                 program_p=[round(float(v), 4) for v in self.nav.skill.p])
            if self.hand_trace is not None:
                self.dock_est['hand_trace'] = list(self.hand_trace)   # evaluation record only (TRIM_CARRY_TRACE=1)
            if self.place is not None or self.place_status is not None:
                self.dock_est['place'] = dict(status=self.place_status, report=self.place_report,
                                              segments=None if self.place is None else self.place.names,
                                              stall=None if self.place is None else self.place.stall)
            if self.grip is not None:
                g = self.grip
                self.dock_est['grip'] = dict(mode=g['mode'], rate=g['rate'], names=g['names'], ticks=g['ticks'],
                                             tau_nm=[round(float(v), 4) for v in g['tau']], cap_nm=[round(float(v), 4) for v in g['cap']],
                                             cap_hit_ticks=[int(v) for v in g['hits']], max_offset_rad=[round(float(v), 4) for v in g['max_off']])
            packet = dict(packet or {}, carry_end=self.dock_est)
        phase = 'Carry walk'
        self._push_leg_load(tau)
        self._last_legs = tau[self._leg_ids].copy()
        self._last_tau = tau.copy()
        return tau, phase, float(self.pick.grip_effort), reason, packet
