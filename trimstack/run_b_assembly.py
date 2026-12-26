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

GRASP_LINK = {'thumb': 'right_hand_thumb_2_link', 'middle': 'right_hand_middle_1_link', 'index': 'right_hand_index_1_link'}     # last link of each digit
HAND_BODY = 'right_wrist_yaw_link'   # wrist and palm
TOUCH_M = 0.003                      # a hand link touches the part up to this distance: the grip library calls a digit touching up to 3 mm from the part surface (grasps._contact_review, 'skin-gap');
#                                      it must stay below the 5 mm that the planner asks of every link that is not named here (slot_plan.RULE_MM hand_links)


def only_public(candidate):
    """Refuses a grip that holds more than sensor_contract.public_job lets through (simulator contacts, trial data): then the library came another way than in the run. rank() adds T_world_hand."""
    from .sensor_contract import public_job
    kept = public_job(dict(source='', destination='', part='x'), dict(count=1, part_id='x', candidates=[candidate]))[1]['candidates'][0]
    more = sorted(set(candidate) - set(kept) - {'T_world_hand'})
    if more:
        raise ValueError('run B: the grip %s holds data that the policy must not have: %s' % (candidate.get('id'), ', '.join(more)))


def link_distances(design, candidate):
    """Smallest signed distance (m, negative: overlap) from the collision pieces of the part to every link of the right hand and to the wrist body, at the commanded closure of the grip.
    Data of the policy only: hand model and part CAD of the design tree (arm_fk.build_arm_model_from_design), of the grip its closure targets and T_part_hand. public_job drops the simulator contacts."""
    import copy

    import mujoco as mj
    from .arm_fk import PART_BODY
    from .carry_plan import FINGER_JOINTS
    close, T = candidate.get('close') or {}, np.asarray(candidate.get('T_part_hand', np.nan), float)
    if set(close) != set(FINGER_JOINTS) or not np.isfinite([float(v) for v in close.values()]).all():
        raise ValueError('run B: closure targets of the grip %s missing, unknown or not finite: %s' % (candidate.get('id'), sorted(close)))
    if T.shape != (4, 4) or not np.isfinite(T).all() or np.abs(T[:3, :3] @ T[:3, :3].T - np.eye(3)).max() > 1e-6 or np.linalg.det(T[:3, :3]) < 0 or not np.allclose(T[3], [0, 0, 0, 1]):
        raise ValueError('run B: T_part_hand of the grip %s is not a pose' % candidate.get('id'))
    m = copy.copy(design); d = mj.MjData(m)                    # a copy: the planner works on the model of the caller
    for n in FINGER_JOINTS:
        d.qpos[m.joint(n).qposadr[0]] = float(close[n])
    mj.mj_kinematics(m, d)
    w, p, Tw = m.body(HAND_BODY).id, m.body(PART_BODY).id, np.eye(4)
    Tw[:3, :3], Tw[:3, 3] = d.xmat[w].reshape(3, 3), d.xpos[w]
    X = Tw @ np.linalg.inv(T)
    m.body_pos[p] = X[:3, 3]; mj.mju_mat2Quat(m.body_quat[p], X[:3, :3].ravel())
    mj.mj_kinematics(m, d)
    shapes = [g for g in range(m.ngeom) if m.geom_contype[g] | m.geom_conaffinity[g]]
    name = lambda g: m.body(m.geom_bodyid[g]).name
    part, hand = [g for g in shapes if m.geom_bodyid[g] == p], [g for g in shapes if name(g) == HAND_BODY or name(g).startswith('right_hand')]
    if not part or not {name(g) for g in hand} >= set(GRASP_LINK.values()) | {HAND_BODY}:
        raise ValueError('run B: collision shapes of the part or of the hand are missing in the design model')
    out = {}
    for g in hand:
        out[name(g)] = min([out.get(name(g), np.inf)] + [mj.mj_geomDistance(m, d, q, g, 0.1, None) for q in part])      # 0.1 m: answer for everything further away
    return out


def grasp_links(design, candidate):
    """Links that carry the grip, from the geometry. Accepted is only a clear grip: the thumb and at least one finger touch, each with its last link and with nothing else, and the wrist body does not.
    Everything else is a refusal by name. (In the rigid model the commanded closure lies inside the part; a link further back that shows up here may be free in reality, the policy cannot tell.)"""
    near = {k: v for k, v in link_distances(design, candidate).items() if not v > TOUCH_M}
    links = [n for n in GRASP_LINK.values() if n in near]
    if GRASP_LINK['thumb'] not in links or len(links) < 2 or set(near) != set(links):
        raise ValueError('run B: grip %s not clear: within %.1f mm of the part are %s; wanted are the last link of the thumb and of one or more fingers, and nothing else' % (
            candidate.get('id'), 1e3 * TOUCH_M, ', '.join('%s %.1f mm' % (k, 1e3 * v) for k, v in sorted(near.items(), key=lambda x: x[1])) or 'none'))
    return links


# The part turns in the hand while the robot stands. Line, angles and shift are a setting (run_b_live.TURN), measured in another walk. Used only to ask for more distance, never to steer.
def turned(W, deg, turn):
    """Part pose in the hand after the part has turned by deg about the line of the setting, with its share of the shift along this line."""
    W, axis, point = np.asarray(W, float), np.array(turn['axis'], float), np.array(turn['point_m'], float)
    R = Rot.from_rotvec(np.radians(deg) * axis / np.linalg.norm(axis)).as_matrix()
    X = np.eye(4)
    X[:3, :3], X[:3, 3] = R @ W[:3, :3], point + R @ (W[:3, 3] - point)
    if turn['shift_m']:
        X[:3, 3] += turn['shift_m'] * deg / turn['deg'][0] * axis / np.linalg.norm(axis)
    return X


class StageOneCheck:
    """Rows of stage 1 (a file for one stand) at the measured stand and posture, against the distance rules of the planner, for the part pose of the
    picture and for the poses it can have turned to since then. Limits unchanged, each pose must keep all of them. A breach is a refusal by name
    with rule, pair, distance, row and turning."""

    def __init__(self, sp, geo, turn):
        self.sp, self.geo, self.pts, self.turn = sp, geo, geo.part_points(), turn

    def __call__(self, stage1, state, W):
        least = {}
        for deg in (0., *self.turn['deg']):                       # as in the picture; the turn that was seen; the allowance until the end of stage 1
            out = self.sp.check_rows(self.geo, np.asarray(stage1['q'], float), state['posture'], np.asarray(state['pelvis_pos'], float),
                                     np.asarray(state['pelvis_quat'], float), turned(W, deg, self.turn), self.pts)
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


def part_shift(m, sp, arm_q):
    """shift(path, joints, moved) -> how far the outer points of the part went since the state of the planner, by side [mm] (run_b_flow.SIDES, positive = towards it). Planner: row 0, posture, waist roll and pelvis of
    its own result; now: all measured joints, the arm included, and the pelvis moved by `moved` (base_shift against that result). The part pose in the hand is the same in both: what it does there is the matter of a and b."""
    def shift(path, joints, moved):
        geo, W, hull, b = path['geo'], path['W'], path['cad'].hull, np.asarray(moved, float)
        def corners(q, posture, R, p):
            p, R, _ = geo.fk(np.asarray(q, float), {k: float(np.ravel(posture[k])[0]) for k in geo.posture_joints}, sp.rigid(R, p)); T = sp.rigid(R[0], p[0]) @ W
            return hull @ T[:3, :3].T + T[:3, 3]
        R0, p0 = sp.quat_R(path['pelvis_quat']), np.asarray(path['pelvis_pos'], float)
        used = corners(path['q'][0], dict(path['posture'], **{RPL.LEAN: np.ravel(path['lean_rows'])[0]}), R0, p0)
        now = corners(np.asarray(joints, float)[arm_q], RP.posture_of(m, joints), Rot.from_euler('zyx', [b[5], b[4], b[3]]).as_matrix() @ R0, p0 + b[:3])
        d = 1e3 * (now - used)
        return dict(zip(RC.RBF.SIDES, (float((-d[:, 2]).max()), float((-d[:, 1]).max()), float(d[:, 1].max()))))
    return shift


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


def same_part_in_the_design(root, slot):
    """The model of the planner holds one part, that of the slot in its name (arm_fk.PART_BODY). The slot of the order must hold the same part of the design."""
    from .arm_fk import PART_BODY
    from .vision import _design
    slots = _design(os.path.realpath(str(root)))[0]; have, model = slots[slot]['part'], slots[PART_BODY[len('part_'):]]['part']
    if have != model:
        raise ValueError('run B: slot %s holds %s, the model of the planner %s' % (slot, have, model))


def assemble(cont, m, root, slot, calibration, candidate, gains, lim, env=None, check_a=True, turn_kinds=RL.TURN_KINDS):
    """The driver with its real parts. cont: the insert continuation (its hook and its driver are set here); m: policy model (robot only). check_a False and other turn_kinds only for replays of recorded runs."""
    from . import arm_fk, insert_cont as IC, wrist_fit
    from .foot_flat import FootFlat
    from .policy import cad_path
    from .run_b_rest import make_rest_hook
    env = os.environ if env is None else env
    rules = RL.start_rules(env, turn_kinds); window = RL.edge_window_used(env)
    if check_a and RL.lowest_a(rules['drift']['a_mm'], rules['rest']['height']):
        raise ValueError(RL.lowest_a(rules['drift']['a_mm'], rules['rest']['height']))
    RL.length_rule(env, rules['run_s']); RL.cpu_rule(env); RL.memory_rule(env)
    held = RL.held_part(slot); same_part_in_the_design(root, slot)
    if m.nq != 50 or m.nv != 49:                              # pelvis and 43 joints: no movable part, whose pose could be read
        raise ValueError('the policy model holds more than the robot (nq %d, nv %d)' % (m.nq, m.nv))
    stage1 = RP.load_stage1(env.get('TRIM_RUN_B_STAGE1') or '', env.get('TRIM_RUN_B_STAGE1_SHA256'))
    design = arm_fk.build_arm_model_from_design(str(root))
    only_public(candidate)
    links = grasp_links(design, candidate)
    sp = RPL._load_sp()
    entry = RPL.load_entry(sp, env.get('TRIM_RUN_B_ENTRY') or '', env.get('TRIM_RUN_B_ENTRY_SHA256'), rules['slots']['flow'])
    plan, correct = RPL.make_planner(design, links, sp=sp, slots=rules['slots']['flow'], entry=entry, drift=rules['drift'], goal=rules['goal'])
    kg, com = arm_fk.part_scene_json(str(root))
    soles = FootFlat(m)
    odometry = RP.StandOdometry(m, sp.base_shift_of)
    fit = wrist_fit.WristFit(str(root), cad_path(root, slot), calibration, np.linalg.inv(np.asarray(candidate['T_part_hand'], float)))
    pictures, shots = [], []
    dock, wrist = wrist_parts(fit, pictures, shots)
    arm_q = np.array([int(m.joint(n).qposadr[0]) - 7 for n in IC.PATH_JOINTS])
    arm_v = np.array([int(m.joint(n).dofadr[0]) - 6 for n in IC.PATH_JOINTS])
    r = rules['rest']; stand = RP.RestStand(m, r['height'] == 'legs', r['wait_s']) if r['still'] else None
    rest = make_rest_hook(cont, root, plan_follows=True, stand=stand)
    check = None
    if rules['rack_check'] != 'off':                          # not loaded otherwise
        from .run_b_rack import RackCheck
        check = RackCheck(fit, sp, arm_q, height=rules['rest']['height'], limits=RL.rack_limits(rules['rack_check']))                      # the SAME WristFit object as the hand fit: the calibration cancels
    moved = []

    def in_the_hand():                                        # own copy of the geometry, made when it is asked for the first time: after the run, or in the take-over phase with the switch on refuse
        if not moved:
            from .grip_moved import MovedInTheHand
            moved.append(MovedInTheHand(sp, sp.Geometry(design, links)))
        return moved[0]
    live = RL.RunBLive(dict(
        part_times=rules['part_times'],
        moved_rule=rules['moved'], moved=in_the_hand,
        rack_check=check, rack_setting=rules['rack_check'], goal=rules['goal'], turn=rules['turn'], late_picture=rules['late_picture'], waist_law=rules['waist_law'], rest_rules=r, check_a=check_a, part_mm=rules['part_mm'], leg_load=rules['leg_load'], left_arm_term=rules['left_arm_term'], leg_forces=rules['leg_forces'], edge_window=window, part_shift=part_shift(m, sp, arm_q), plan=plan, correct=correct, rest=rest, dock_fit=dock, picture_fit=wrist, stage1=stage1,
        plan_state=lambda s1, record, joints, imu: RP.plan_state(m, s1, odometry, joints, imu),
        posture=lambda joints: RP.posture_of(m, joints), base_shift=odometry.base_shift, base_anchor=odometry.anchor, feedforward=RP.ArmFeedforward(m, kg, com), still=RP.StandStill(m),
        legs=RP.PathLaw(m, kg, com, lambda joints, imu: IC.own_pelvis(soles, joints, imu), brake_s=RL.STOP_RAMP_S, forces=rules['leg_forces']), stage1_check=StageOneCheck(sp, sp.Geometry(design, links), rules['turn']),
        guard=None, takeover_late=lambda: cont.h_timing_mark, takeover_law=lambda: (float(cont.h_built_at), IC.H_BUILD_S, float(cont.h_build_wall)), arm_q=arm_q, arm_v=arm_v, arm_gain=gains, arm_lim=lim, held_q=[int(m.joint(RPL.LEAN).qposadr[0]) - 7]), flag=env.get('TRIM_RUN_B') == '1', slots=rules['slots']['flow'], before_stage1_s=rules['slots']['before_stage1_s'], picture_after_s=rules['picture_after_s'], stop_picture_after_s=rules['stop_picture_after_s'], drift=rules['drift'], late=rules['late'], cap_s=rules['cap_s'], log=cont.log, held=held)
    lock_pressure_point(cont)
    live.pictures, live.shots = pictures, shots
    cont.insert['run_b'] = live
    cont.tick_hook = live.observe
    cont.log('run B: held part %s (source slot %s of the order); body of the part in the model of the planner: %s' % (held, slot, arm_fk.PART_BODY))
    cont.log('run B: turn of the part in the hand that stage 1 is checked for: %s' % rules['turn'])
    cont.log('run B: slots: correction and rack check %.3f s before leg 1, %.3f s before leg 2; before stage 1 %.3f s' % (live.c_slot_s[1], live.c_slot_s[2], live.before_s['plan']))
    cont.log('run B: late picture before stage 1: %s' % (rules['late_picture'] or 'off'))
    cont.log('run B: live parts built; %s; planner sha256 %s; library entry sha256 %s; grip links %s; late results: %s; pictures %.3f s after the stop of the arm and at the earliest %.3f s after the 0.20 m stop; drift rule: %.2f mm + %.2f mm/s since the picture, body motion to shelf / divider / opposite wall %.2f / %.2f / %.2f mm in leg 1, %.2f / %.2f / %.2f mm in leg 2; waist law: %s; guard: NOT in the loop (evaluation line only)' % (
        stage1['label'], RPL.PINNED_SHA256[:16], env['TRIM_RUN_B_ENTRY_SHA256'][:16], links, rules['late'], rules['picture_after_s'], rules['stop_picture_after_s'], rules['drift']['a_mm'], rules['drift']['b_mm_s'], *rules['drift']['body_mm'][0], *rules['drift']['body_mm'][1], rules['waist_law']))
    return live


def start(cont, m, root, slot, dock_inhand, candidate, gains, lim, env=None, check_a=True, turn_kinds=RL.TURN_KINDS):
    """Called by the carry. Anything missing or wrong ends the insert run at once by name: no walk with half a flow."""
    try:
        if not dock_inhand or dock_inhand.get('calibration') is None:
            raise ValueError('no camera calibration (dock wrist estimate is off)')
        return assemble(cont, m, root, slot, dock_inhand['calibration'], candidate, gains, lim, env, check_a, turn_kinds)
    except Exception as e:
        cont.insert.pop('run_b', None); cont.tick_hook = None
        cont._finish('FAILED: run B refused at start: ' + RL.held_first('%s: %s' % (type(e).__name__, e), 'part_%s' % slot if slot in RL.SOURCES else None))
        return None
