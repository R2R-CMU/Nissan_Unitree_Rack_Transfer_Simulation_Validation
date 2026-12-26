"""Run B, check "planner against picture" (rule text draft 13, sha256 b5a28df7056a51a5...; rack_fit version 4). Policy side, no truth in this file.

The planner knows the slot only through the robot's own values: rest record, body movement, joints. The rack fit measures part and slot in ONE wrist picture. After every correction that has
found a path, in the same thread and never beside it (raw_distances writes into the shared geometry):
  Pp   part in the rack, from the picture;  Pb  part in the rack in row 0 of the path, as the planner believes it
  seen the distances of the path again, over the rows of margins_mm, with the body moved so that row 0 has the part at Pp
  excess = margins_mm - seen, for each side by its name: how much more room the planner believes in than the picture shows
SETTINGS (TRIM_RUN_B_RACK_CHECK)  off (default): nothing is calculated and rack_fit is not loaded (this module is, with every run B: run_record.policy_with_program_files). log: calculated and stored; it never refuses, never ends the run, and changes no command; a late result
is only recorded; rule() says what the first draft of "refuse" would have done: 3 no measurement, 2 disagreement, 1 less space for the drift rule, in this order.
refuse:Y1,Y2;S1,S2,S-;X,H [mm]: decide(). Before leg 1 and before leg 2 the slot itself must be measured ("rack found, slot not seen" is no measurement) and planner and picture must agree:
  excess of part_y+ and part_y- at most Y1 before leg 1 and Y2 before leg 2;  excess of part_z- (shelf) at most S1 before leg 1 and S2 before leg 2, and at least minus S- (much less room believed than seen is a wrong height, too)
  excess of the hand at most H before leg 2: a shift and a turn can cancel at the part while the hand has less room (+1 mm and -1 deg: 4.4 mm). Before leg 1 it is stored only
  front end of the part along the rack depth at most X apart, in both directions
Otherwise the run ends by name, without another picture. The limits are valid only TOGETHER with the drift rule: it is calculated with the smaller distance of both for each side (reduced_mm) and cannot be switched off; its refusal may take the
one new picture that it always had. Correction and check share the slot of the correction. The numbers come with the setting, all seven or none, no default. Stored without a limit: height and side of the front end, turn between both poses, the
same difference with the joints of the picture in place of those of row 0.
Limits of the method are in the rule text: it needs a camera calibration of about 1 mm / 0.1 deg, it knows only the moment of the picture, it finds only too MUCH believed room, and the opposite
wall is never seen, its place comes from the drawing."""
import time

import numpy as np

from . import run_b_flow as RBF

LIMITS_MM = {'fixed': {1: 3.5, 2: 2.5}, 'legs': {1: 3.0, 2: 2.0}}      # rule 2 by the source of the pelvis height in the rest record: leg 1 (waiting point), leg 2 (0.20 m stop)
INFORMATION_MM = LIMITS_MM['fixed']                   # stored next to the rule of the legs, never decides
KEYS = RBF.SIDES + ('hand',)
EVERY = 5                                             # rows of 10 ms: margins_mm of the planner is measured every 50 ms and at the last row


def _finite(d, keys):
    """True only for a dict with a finite number for each key, by name."""
    try:
        return all(np.isfinite(float(d[k])) for k in keys)
    except (TypeError, ValueError, KeyError):
        return False


def rule(leg, margins, seen, reason='', height='fixed'):
    """(number, text, reduced): what the setting "refuse" does with these values. 3 no measurement; 2 disagreement; 0 no refusal: reduced has per key the smaller of both distances for the drift rule.
    Not finite comes first: max(0, nan) is 0 and nan > 3 is False."""
    if reason or not _finite(margins, KEYS) or not _finite(seen, KEYS):
        return 3, 'no measurement of the rack: %s' % (reason or 'a distance is missing or not finite'), None
    excess = {k: float(margins[k]) - float(seen[k]) for k in RBF.SIDES}; worst = max(excess, key=excess.get)
    limit = LIMITS_MM[height][leg]
    if excess[worst] > limit:
        return 2, 'planner and picture disagree: %s, planner %.2f mm, picture %.2f mm (limit %.1f mm)' % (worst, margins[worst], seen[worst], limit), None
    return 0, '', {k: min(float(margins[k]), float(seen[k])) for k in KEYS}


FRONT_M = .020      # front end of the part: all CAD points within this distance of the foremost one (rack x, pose of the planner)
AXES = ('depth', 'side', 'height')                    # x, y, z of the rack


def front_difference(points, Pb, Pp):
    """({axis: planner minus picture [mm]} of the mean of the points of the front end, turn vector planner against picture in rack axes [deg]). points: CAD points in the part frame."""
    from scipy.spatial.transform import Rotation
    at = lambda P: points @ P[:3, :3].T + P[:3, 3]
    a = at(Pb); front = a[:, 0] >= a[:, 0].max() - FRONT_M
    return dict(zip(AXES, (1e3 * (a[front].mean(axis=0) - at(Pp)[front].mean(axis=0))).tolist())), np.degrees(Rotation.from_matrix(Pb[:3, :3] @ Pp[:3, :3].T).as_rotvec()).tolist()


def decide(leg, margins, seen, front, limits, reason=''):
    """Setting refuse: (number, text, reduced). 3 no measurement, 2 disagreement (every broken limit is named), 0 accepted: reduced has per key the smaller distance of both. Not finite is no measurement."""
    if reason or not _finite(margins, KEYS) or not _finite(seen, KEYS) or not _finite(front, AXES):
        return 3, 'no measurement of the slot: %s' % (reason or 'a value is missing or not finite'), None
    bad = []
    for k in RBF.SIDES:
        most, excess = limits['shelf_mm' if k == 'part_z-' else 'side_mm'][leg - 1], float(margins[k]) - float(seen[k])
        if not excess <= most:
            bad.append('%s planner %.2f mm, picture %.2f mm (limit %.1f mm more)' % (k, margins[k], seen[k], most))
        if k == 'part_z-' and not excess >= -limits['shelf_less_mm']:
            bad.append('%s planner %.2f mm, picture %.2f mm (limit %.1f mm less)' % (k, margins[k], seen[k], limits['shelf_less_mm']))
    if leg == 2 and not float(margins['hand']) - float(seen['hand']) <= limits['hand_mm']:
        bad.append('hand planner %.2f mm, picture %.2f mm (limit %.1f mm more)' % (margins['hand'], seen['hand'], limits['hand_mm']))
    if not abs(float(front['depth'])) <= limits['depth_mm']:
        bad.append('depth of the front end %+.2f mm (limit %.1f mm)' % (front['depth'], limits['depth_mm']))
    if bad:
        return 2, 'planner and picture disagree: ' + ', '.join(bad), None
    return 0, '', {k: min(float(margins[k]), float(seen[k])) for k in KEYS}


class RackCheck:
    """One object per run. fit: the SAME WristFit object as that of the hand fit (otherwise the calibration does not cancel); sp: the planner module of this run; arm_q: places of the 8 arm joints in the encoders."""
    def __init__(self, fit, sp, arm_q, rack=None, height='fixed', limits=None):
        self.limits = limits                                  # None: setting log; otherwise the numbers of refuse
        self.height = height                                  # source of the pelvis height of this run: chooses the limits
        if rack is None:
            from . import rack_fit
            rack = rack_fit.Rack(fit)
        self.fit, self.sp, self.arm_q, self.rack = fit, sp, np.asarray(arm_q, int), rack

    def __call__(self, leg, picture, W, result):
        """picture: dict(t, depth, joints) whose hand fit gave W; result: return value of the correction with that W. Returns the record; an exception goes to
        the caller. A path of another picture is an error, so that a result can never be taken for another one."""
        r = result['path']; geo, W, joints, sp, clock = r['geo'], np.asarray(W, float), np.asarray(picture['joints'], float), self.sp, time.perf_counter()
        if not np.array_equal(W, np.asarray(r['W'], float)):
            raise ValueError('the path was corrected with another part pose than that of this picture')
        base = sp.rigid(sp.quat_R(r['pelvis_quat']), np.asarray(r['pelvis_pos'], float)); posture = dict(r['posture'], **{sp.LEAN: float(np.ravel(r['lean_rows'])[0])})

        def hand(q):
            p, R, _ = geo.fk(np.asarray(q, float)[None], posture, base); return sp.rigid(R[0], p[0])
        x = self.rack.after_hand_fit(picture['depth'], joints, dict(ok=True, T_wrist_part=W), np.linalg.inv(hand(joints[self.arm_q]) @ self.fit.cal['X']), 'D01')      # last: start of the search only
        out = dict(leg=int(leg), t_picture=float(picture['t']), margins_mm={k: float(v) for k, v in result['margins_mm'].items()}, seen_mm={}, excess_mm={}, fit=dict({k: v for k, v in x.items() if k in STORED}, bend=bend_of(x)), fit_s=time.perf_counter() - clock, pass_s=0.)
        reason, T = '' if x.get('ok') is True else str(x.get('reason') or 'no answer'), x.get('T_part_slot')
        if not reason and not (np.shape(T) == (4, 4) and np.isfinite(np.asarray(T, float)).all()):
            reason = 'pose of the slot missing or not finite'
        if not reason:
            clock = time.perf_counter(); Pb, Pp = hand(r['q'][0]) @ W, np.linalg.inv(np.asarray(T, float)); new = moved_body(r, Pb, Pp, base); end = int(r['stop_row']) if leg == 1 else len(r['q']) - 1
            seen = sp.raw_distances(geo, new, np.unique(np.r_[np.arange(0, end, EVERY), end]))      # without low: those bounds belong to the old body pose
            out.update(seen_mm={k: float(v) for k, v in seen.items()}, pass_s=time.perf_counter() - clock)
            out['excess_mm'] = {k: v - out['seen_mm'][k] for k, v in out['margins_mm'].items() if k in out['seen_mm']}      # by name
            points = geo.part_points(); out['front_mm'], out['turn_deg'] = front_difference(points, Pb, Pp); out['front_joints_of_the_picture_mm'] = front_difference(points, hand(joints[self.arm_q]) @ W, Pp)[0]
        out['rule'], out['text'], out['reduced_mm'] = rule(leg, out['margins_mm'], out['seen_mm'], reason, self.height) if self.limits is None else decide(leg, out['margins_mm'], out['seen_mm'], out.get('front_mm'), self.limits, reason)
        out['height'], out['information'] = self.height, dict(limit_mm=INFORMATION_MM[leg], disagree=[k for k in RBF.SIDES if out['rule'] != 3 and out['excess_mm'][k] > INFORMATION_MM[leg]])
        return out


def bend_of(answer):
    """Bend of the shelf in an answer of the rack fit, for the record: dict(measured=True, mm, limit_mm), or dict(measured=False, why). An accepted fit does not need the bend; a measured one above the limit has been refused by the fit itself
    ("slot face not one plane"). Nothing decides by this, so an answer that cannot be read here is "not measured", never an error of the check."""
    try:
        from .rack_fit import BEND_MAX, BOARD_N
        shelf = (answer.get('local') or {}).get('shelf')
        if shelf is None: return dict(measured=False, why='no reading of the shelf: %s' % answer.get('reason'))
        if shelf.get('bend') is not None: return dict(measured=True, mm=float(shelf['bend']), limit_mm=BEND_MAX)
        if 'n_board' not in shelf: return dict(measured=False, why=shelf['why'])                                  # the face lies behind the camera
        return dict(measured=False, why='too few points beside the slot: %d, %d needed' % (shelf['n_board'], BOARD_N) if shelf['n_board'] < BOARD_N else 'slope of the board not certain')      # the two conditions of Rack.read_shelf
    except Exception as e: return dict(measured=False, why='answer not readable: %s' % type(e).__name__)


STORED = ('ok', 'rack_ok', 'reason', 'slot', 'T_part_slot', 'slot_shift_mm', 'residual_mm', 'unexplained', 'ratio', 'through', 'moved', 'points')


def moved_body(r, Pb, Pp, base):
    """The path r with the body pose Pp x inverse(Pb) x base: its row 0 then has the part where the picture shows it."""
    from scipy.spatial.transform import Rotation
    B = Pp @ np.linalg.inv(Pb) @ base
    return dict(r, pelvis_pos=B[:3, 3], pelvis_quat=Rotation.from_matrix(B[:3, :3]).as_quat()[[3, 0, 1, 2]])
