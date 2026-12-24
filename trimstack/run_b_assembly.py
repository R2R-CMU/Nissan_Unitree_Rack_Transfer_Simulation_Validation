"""Run B, assembly of the live parts for run_b_live (DEVELOPMENT, simulation only, TRIM_RUN_B=1). Runs in the policy process while the carry is
built, before the walk: everything that takes long and does not depend on the run (geometry, wrist model, files) is ready then.

SOURCES. Per tick: run_b_live.INPUTS (encoders, gyro, policy attitude, head and wrist picture). Design: approach.xml, scene.json, part mesh, grip
library, camera calibration, stage 1 file (hash given in the environment). Nothing else: the simulator is in another process, and the harness
channel for the true part pose is closed in the state mode 'own' (carry.feed_truth refuses it).
WRIST. The part pose in the hand comes from the wrist pictures of this run only. A refused picture ends the run by name (the flow allows one new
picture at the waiting point and at the stop); there is no fallback to the library pose or to a recorded value.
"""
import os

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from . import run_b_connection as RC
from . import run_b_live as RL
from . import run_b_parts as RP
from . import run_b_planner as RPL
from . import run_b_wrist as RW

GRASP_LINK = {'thumb': 'right_hand_thumb_2_link', 'middle': 'right_hand_middle_1_link', 'index': 'right_hand_index_1_link'}     # links that carry the grip


def grasp_links(candidate):
    """Links of the grip, from the contacts of the grip library."""
    digits = [c['digit'] for c in candidate.get('contacts', ())]
    if not digits or any(d not in GRASP_LINK for d in digits):
        raise ValueError('run B: grip contacts %s have no known link' % digits)
    return [GRASP_LINK[d] for d in dict.fromkeys(digits)]


# The part turns in the hand while the robot stands: its front sinks about a fixed line through the grip. Axis, point (wrist frame) and angles were
# measured in ONE development walk (evaluation data of dry run A, grip of that walk): 0.56 deg/s at the picture, 0.10 deg/s 8.5 s later, 2.7 deg in
# all; the picture pose turned like this follows the true pose with a constant 1.8 mm and 0.1 deg. Used only to ask for more distance, never to steer.
TURN_AXIS = np.array([-0.259, 0.598, 0.758])
TURN_POINT_M = np.array([0.150, 0.056, 0.008])
TURN_DEG = (0.0, 2.7, 6.0)           # as in the picture; measured until 8.5 s after it; allowance until the end of stage 1, about 21 s after it


def turned(W, deg):
    """Part pose in the hand after the part has turned by deg about the grip line."""
    W = np.asarray(W, float)
    R = Rot.from_rotvec(np.radians(deg) * TURN_AXIS / np.linalg.norm(TURN_AXIS)).as_matrix()
    X = np.eye(4)
    X[:3, :3], X[:3, 3] = R @ W[:3, :3], TURN_POINT_M + R @ (W[:3, 3] - TURN_POINT_M)
    return X


class StageOneCheck:
    """Rows of stage 1 (a file for one stand) at the measured stand and posture, against the distance rules of the planner, for the part pose of the
    picture and for the poses it can have turned to since then. Limits unchanged, each pose must keep all of them. A breach is a refusal by name
    with rule, pair, distance, row and turning."""

    def __init__(self, sp, geo):
        self.sp, self.geo, self.pts = sp, geo, geo.part_points()

    def __call__(self, stage1, state, W):
        least = {}
        for deg in TURN_DEG:
            out = self.sp.check_rows(self.geo, np.asarray(stage1['q'], float), state['posture'], np.asarray(state['pelvis_pos'], float),
                                     np.asarray(state['pelvis_quat'], float), turned(W, deg), self.pts)
            if set(out) != set(self.sp.RULE_MM):
                raise RuntimeError('stage 1 check: rules %s measured, %s expected' % (sorted(out), sorted(self.sp.RULE_MM)))
            bad = [k for k, v in out.items() if v['breaches'] or not np.isfinite(v['min_mm'])]
            if bad:
                v = out[bad[0]]
                raise RC.RBF.PathRefusal('stage 1 at the measured stand, part turned by %.1f deg since the picture: %s %.1f mm, limit %.1f mm, row %s '
                                         '(rules broken: %s)' % (deg, bad[0], v['min_mm'], self.sp.RULE_MM[bad[0]], v['row'], ', '.join(bad)), v['pair'])
            for k, v in out.items():
                least[k] = min(least.get(k, np.inf), round(float(v['min_mm']), 2))
        return least


def wrist_parts(fit, record, shots=None):
    """dock_fit and wrist_fit of the driver from WristFit; record collects computing time and outcome of every picture, shots the pictures themselves."""
    from . import wrist_fit_bg as WB
    shots = [] if shots is None else shots

    def dock_fit(depth, joints, t_picture):
        RW.keep_picture(shots, 'first', depth, joints, t_picture)
        job = WB.WalkEndJob(fit, RL.DOCK_SLOT_S)
        job.start(depth, joints, 0.0, t_picture)              # depth and joints are of the same tick
        r = job.result
        record.append(dict(picture='dock', t_picture=float(t_picture), ok=bool(r['ok']), reason=r.get('reason'), compute_s=r['compute_s'], used_mm=r['used_mm'], used_deg=r['used_deg']))
        if not r['ok'] or r.get('T_wrist_part') is None:
            raise RW.refusal(r.get('reason'))
        return np.array(r['T_wrist_part'], float)

    def wrist_fit(depth, joints, last, t_picture):
        RW.keep_picture(shots, 'later', depth, joints, t_picture)
        job = WB.WaitingPointJob(fit, RW.SLOT_S)
        job.poll = lambda now_s: job.result                   # the driver judges the computing time (SlotJob); here a late result would become a refused estimate
        return np.array(RW.picture_estimate(job, depth, joints, last, 0.0, t_picture, record=record)[1], float)
    return dock_fit, wrist_fit


class NotInRunB:
    """Stands in for a part that run B must not use (its test is not part of the start check): every use raises by name."""
    def __init__(self, name): object.__setattr__(self, '_name', name)
    def __getattr__(self, key): raise RuntimeError('%s was used in run B (%s)' % (object.__getattribute__(self, '_name'), key))
    def __setattr__(self, key, value): self.__getattr__(key)
    def __call__(self, *a, **k): self.__getattr__('call')


def lock_pressure_point(cont):
    """pressure_point belongs to the move mode, which excludes the insert mode of run B. The continuation creates only its trigger; that one is locked here."""
    if cont._pp is not None:
        raise ValueError('the pressure point estimator exists; run B does not use it and its test is not part of the start check')
    cont._pp_trig = NotInRunB('pressure_point')


def assemble(cont, m, root, slot, calibration, candidate, gains, lim, env=None):
    """The driver with its real parts. cont: the insert continuation (its hook and its driver are set here); m: policy model (robot only)."""
    from . import arm_fk, insert_cont as IC, wrist_fit
    from .foot_flat import FootFlat
    from .policy import cad_path
    from .run_b_rest import make_rest_hook
    env = os.environ if env is None else env
    rules = RL.start_rules(env)
    RL.length_rule(env, rules['run_s']); RL.cpu_rule(env); RL.memory_rule(env)
    if slot != 'S15':
        raise ValueError('run B is built for the part of S15 (got %s)' % slot)
    if m.nq != 50 or m.nv != 49:                              # pelvis and 43 joints: no movable part, whose pose could be read
        raise ValueError('the policy model holds more than the robot (nq %d, nv %d)' % (m.nq, m.nv))
    stage1 = RP.load_stage1(env.get('TRIM_RUN_B_STAGE1') or '', env.get('TRIM_RUN_B_STAGE1_SHA256'))
    links = grasp_links(candidate)
    design = arm_fk.build_arm_model_from_design(str(root))
    sp = RPL._load_sp()
    entry = RPL.load_entry(sp, env.get('TRIM_RUN_B_ENTRY') or '', env.get('TRIM_RUN_B_ENTRY_SHA256'))
    plan, correct = RPL.make_planner(design, links, sp=sp, slots=RC.RUN_SLOTS, entry=entry)
    kg, com = arm_fk.part_scene_json(str(root))
    soles = FootFlat(m)
    odometry = RP.StandOdometry(m, sp.base_shift_of)
    fit = wrist_fit.WristFit(str(root), cad_path(root, slot), calibration, np.linalg.inv(np.asarray(candidate['T_part_hand'], float)))
    pictures, shots = [], []
    dock, wrist = wrist_parts(fit, pictures, shots)
    arm_q = np.array([int(m.joint(n).qposadr[0]) - 7 for n in IC.PATH_JOINTS])
    arm_v = np.array([int(m.joint(n).dofadr[0]) - 6 for n in IC.PATH_JOINTS])
    rest = make_rest_hook(cont, root, plan_follows=True)
    live = RL.RunBLive(dict(
        plan=plan, correct=correct, rest=rest, dock_fit=dock, picture_fit=wrist, stage1=stage1,
        plan_state=lambda s1, record, joints, imu: RP.plan_state(m, s1, odometry, joints, imu),
        base_shift=odometry.base_shift, base_anchor=odometry.anchor, feedforward=RP.ArmFeedforward(m, kg, com), still=RP.StandStill(m),
        legs=RP.PathLaw(m, kg, com, lambda joints, imu: IC.own_pelvis(soles, joints, imu)), stage1_check=StageOneCheck(sp, sp.Geometry(design, links)),
        guard=None, takeover_late=lambda: cont.h_timing_mark, takeover_law=lambda: (float(cont.h_built_at), IC.H_BUILD_S, float(cont.h_build_wall)), arm_q=arm_q, arm_v=arm_v, arm_gain=gains, arm_lim=lim, held_q=[int(m.joint(RPL.LEAN).qposadr[0]) - 7]), flag=env.get('TRIM_RUN_B') == '1', slots=RC.RUN_SLOTS, picture_after_s=rules['picture_after_s'], stop_picture_after_s=rules['stop_picture_after_s'], late=rules['late'], cap_s=rules['cap_s'], log=cont.log)
    lock_pressure_point(cont)
    live.pictures, live.shots = pictures, shots
    cont.insert['run_b'] = live
    cont.tick_hook = live.observe
    cont.log('run B: live parts built; %s; planner sha256 %s; library entry sha256 %s; grip links %s; late results: %s; pictures %.3f s after the stop of the arm and at the earliest %.3f s after the 0.20 m stop; guard: NOT in the loop (evaluation line only)' % (
        stage1['label'], RPL.PINNED_SHA256[:16], env['TRIM_RUN_B_ENTRY_SHA256'][:16], links, rules['late'], rules['picture_after_s'], rules['stop_picture_after_s']))
    return live


def start(cont, m, root, slot, dock_inhand, candidate, gains, lim, env=None):
    """Called by the carry. Anything missing or wrong ends the insert run at once by name: no walk with half a flow."""
    try:
        if not dock_inhand or dock_inhand.get('calibration') is None:
            raise ValueError('no camera calibration (dock wrist estimate is off)')
        return assemble(cont, m, root, slot, dock_inhand['calibration'], candidate, gains, lim, env)
    except Exception as e:
        cont.insert.pop('run_b', None); cont.tick_hook = None
        cont._finish('FAILED: run B refused at start: %s: %s' % (type(e).__name__, e))
        return None
