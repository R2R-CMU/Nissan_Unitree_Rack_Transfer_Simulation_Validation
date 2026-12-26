"""Run B live driver (DEVELOPMENT, simulation only, default off): drives run_b_connection from the insert continuation, one call per
control tick, after the take-over. The continuation calls it only when insert['run_b'] is set; without that key nothing here runs.

  rest record -> wrist estimate of the dock picture -> plan and leg law table of stage 1 (fixed slots, side by side) -> stage 1, meanwhile
  the leg law table of the legs -> picture at the waiting point -> correction (fixed slot)
  -> leg 1 -> picture at the 0.20 m stop -> correction (fixed slot) -> leg 2 -> standstill, fingers not opened. No release.

RULES
  * run_b_flow decides every step; this module only gives it times, measurements and finished results.
  * Fixed slots in simulated time. A job starts at its tick and its result is taken at the slot end. A result that is not finished then, or
    whose REAL computing time (wall clock) was longer than the slot, is late and refused by name; nothing waits. late='mark' is for a run that
    is registered beforehand as a test of the mechanism: a finished but late result is used, the run carries the mark COMPUTING TIME EXCEEDED
    and never counts as a successful insertion. An unfinished result is refused in both cases.
  * Every refusal or alarm ends in a hold: the target comes to rest in STOP_RAMP_S (or goes back to the waiting point if the flow says so), the
    active leg law stays on with its path clock at rest, and the run ends HOLD_AFTER_S later with the reason. Before the arm start the
    arm stays with the carry's own hold. Older rules come first and end the run at once, without this hold: in the
    continuation sensor values that are not finite and the tilt alarm (the robot falls), in the carry a failure of the navigation, and a sign of its
    placing path (placing_started).
  * A law whose output is not usable (error, not finite, all zero) is a refusal by name; the last usable torque or the take-over law goes on.
  * NO simulator truth. INPUTS is the complete list of what reaches this module; a sensor feed with any other field is refused by name.
"""
import json
import os
import re
import time

import numpy as np

from . import grip_moved
from . import grip_watch
from . import rest_pose
from . import run_b_connection as RC
from . import waist_law as WL
from . import run_b_flow as RBF
from .arm_fk import PART_BODY
from .run_b_parts import FORCES_IN, FORCES_SETTING, forces_setting
from .tablelaw import left_arm_setting

INPUTS = (                                    # name, source
    ('t', 'control clock'),
    ('joints', 'encoders, 43 joint angles'),
    ('rates', 'encoders, 43 joint rates'),
    ('gyro', 'pelvis IMU'),
    ('accel', 'pelvis IMU'),
    ('imu', 'policy attitude, integrated from the gyro since the start of the carry (wxyz)'),
    ('odometry_xy', 'own estimate of the walk, start value of the rest fit'),
    ('odometry_note', 'why the leg load gives no position (TRIM_LEG_LOAD=1)'), ('program_xy', 'position of the walking program, only for the log (TRIM_LEG_LOAD=1)'),
    ('depth', 'head camera'), ('depth_t', 'head camera, time stamp'), ('depth_joints', 'encoders at the head picture'),
    ('wrist_depth', 'wrist camera'), ('wrist_t', 'wrist camera, time stamp'), ('wrist_joints', 'encoders at the wrist picture'),
)
FEED = tuple(n for n, _ in INPUTS)
OWN_INPUTS = ('applied leg and arm torque of the previous tick (own commands)', 'rest record (own fit of the head camera, encoders, IMU)',
              'wrist estimates (own fit of the wrist camera)', 'stage 1 path file, robot model, rack and part design data')

BEFORE_STAGE_1 = ('nominal plan', 'leg law table of stage 1', 'wrist estimate, late picture', 'stage 1 row check')
LATE_REST_S = 0.35             # the late picture is asked for at the earliest this long after the plan: the rest rule needs 0.3 s of the standing robot
PLAN_SLOT_S = CHECK_SLOT_S = LAW_SLOT_S = 6.0      # up to f1; a run names the one before stage 1 (SLOTS, third value), LAW_SLOT_S stays that of the table of the legs. Nominal plan, row check and leg table of stage 1 start in the same tick and one processor does them one after the other: the slot is that of their sum
                               # (24 sums at normal load: largest 4.36 s, 95 % below 4.30 s, times 1.3 = 5.58 s). The table of the legs has it too: it starts with stage 1 and ends before picture 1
DOCK_SLOT_S = 3.5              # slot of the wrist estimate of the walk-end picture (the budget of the walk-end job), with the H law of the take-over and the head pictures of the rest pose at the same time: largest of 24 sums 2.66 s, 95 % below 2.52 s, times 1.3 = 3.27 s
FRAME_WAIT_S = 0.1             # a requested wrist picture arrives within this time, or it counts as missing
REST_SLOT_S = 0.10            # rest pose: usable this long after the head picture that completes it (one picture interval)
STOP_PICTURE_LATEST_S = 1.49   # picture at the 0.20 m stop: asked for at the latest then (hangs together with the drift rule and with STOP_STAND_S); later it is a refusal by name. The one new picture: until the latest picture time that leg 1 is planned for
PICTURE_TICKS = 2              # a picture is taken this many ticks after its request (dry run A: gate 30.560 s, picture 30.562 s)
START_GAP_RAD = 1e-3           # measured joints against row 0 of stage 1 (bench: 1 mrad)
START_CMD_RAD = 5e-4           # command minus state at the arm start (bench: 0.5 mrad)
JOIN_RAD = 5e-4                # row 0 of a corrected path against the held target
GAP_BLEND_S = 1.5              # the start gap leaves the target over this time (smoothstep), as the leg law blends in
TRACK_STEP_S = 2.5e-3          # from this step between two ticks on the difference of two targets is no speed any more, and the arm target is refused. Before, the target speed was zero then without a word, and the damping of arm and waist yaw worked against it. The policy ticks every 1 ms
STOP_RAMP_S = 0.05             # target speed to zero after a refusal or alarm (bench)
STOP_TIME_TOL_S = 0.02         # stop_row against t_to_stop_s of the planner (its start time is rounded up to 10 ms)
BACK_SPEED = 0.5               # way back to the waiting point: mean path speed (bench)
HOLD_AFTER_S = 3.0             # hold after a refusal (bench)
STOP_STAND_S = 5.0             # refused at the 0.20 m stop: the run ends this long after the STOP, or where the plan of leg 1 ends if that is earlier,
HOLD_MIN_S = 0.5               # but not before this time after the last refusal (coordinator, 23 Dec)
ROW0_LATE_S = 0.01             # row 0 of a corrected leg: its planned time is rounded up to 10 ms, so it may come up to one grid step after the slot
END_HOLD_S = RBF.END_STILL_S   # standstill at full depth, the one that leg 2 is planned for; then the run ends
CAP_S = 90.0                   # longest time from the take-over to the end
TIME_MARK = 'COMPUTING TIME EXCEEDED'
AFTER_STOP = ('stop_image', 'correct_stop', 'done')


WALK_S = 45.0                  # latest take-over that the run length of the engine allows for (dry run A: 31.1 s, four legs: about 35 s)


# Waiting times before a picture: how long the part goes on turning in the resting hand is not seen by the robot. No default: the values come from contact
# runs with the finger gains of the live control. (setting, name, largest allowed value, meaning)
WAITS = (('TRIM_RUN_B_PICTURE_AFTER_S', 'picture_after_s', 15.0, 'from the stop of the arm at the waiting point to its picture'),
         ('TRIM_RUN_B_STOP_PICTURE_AFTER_S', 'stop_picture_after_s', STOP_PICTURE_LATEST_S, 'from the 0.20 m stop to its picture, at the earliest'))
WAIT_MIN_S = 0.3               # window of the rest rule
# Numbers of the drift rule (run_b_flow.drift_ok). No default and not zero: measured bounds, named with their source in the registration.
DRIFT = (('TRIM_RUN_B_DRIFT_A_MM', 'a_mm', 1, 'mm, how far the part can have moved in the hand at once, with the error of its measurement'),
         ('TRIM_RUN_B_DRIFT_B_MM_S', 'b_mm_s', 1, 'mm/s, how fast it can go on'),
         ('TRIM_RUN_B_BODY_MOTION_MM', 'body_mm', 6, 'mm, "shelf,divider,opposite wall;shelf,divider,opposite wall" for leg 1 and leg 2: how far lean and sag can carry the part there from the picture to the end of the leg'),
         ('TRIM_RUN_B_ARM_LAG_MM', 'lag_mm', 3, 'mm, "shelf,divider,opposite wall": how far the arm runs behind its command there while it moves'))

# How the part can have turned in the hand between its first picture and the end of stage 1. The rows of stage 1 are checked for it (run_b_assembly.StageOneCheck): it can only refuse, it never steers. No default: a development value
# of another walk, with its source. In the frame of the wrist: "axis x,y,z;point of the axis x,y,z [m];turn that was seen, largest turn allowed for [deg];shift along the axis with the seen turn [m]"
TURN, TURN_SOURCE = 'TRIM_RUN_B_TURN', 'TRIM_RUN_B_TURN_SOURCE'
TURN_LEAST_DEG = 6.0           # the allowance may not be smaller: criterion 10 of the evaluation demands that this turn was checked (run_b_judge.RANGE). The turn that was seen may be smaller
TURN_KINDS = ('own_pictures',)                 # where the numbers come from; behind the colon the sha256 of the file that holds them. Numbers from simulator truth do not start run B. A replay of a run up to f1 names its old kind in its own call
TURN_SHIFT_M = .005            # largest shift at the largest turn allowed for (the shift grows with the turn, run_b_assembly.turned)


# Late picture: one more picture of the part while the plan of stage 1 is calculated. The row check of stage 1 then has a part pose that is as old as its own slot and the estimate, not as old as the picture at the feet gate.
# "off", or "slot of the row check alone [s];largest shift of the grip point [mm],largest turn [deg] since the first picture". No default. There is no way back to the first pose and no second late picture.
# The two limits are PLAUSIBILITY limits: a part that moved further does not lie in the hand as expected. Leg torque gives no useful limit (0.135 kg moved by about 22 mm: about 0.03 Nm), and the distance rules give none, because the
# row check is calculated with the late pose itself. Seen between first and second picture (three runs, about 16 s, own estimates): 2.90 to 3.01 deg, 0.84 to 3.38 mm.
# With the real fit a limit of 6.0 deg for the turn is never reached (a smaller one could be): the hand fit itself refuses a pose that moved by 35 mm at the front of the part or by 6 deg (MOVE_MM, MOVE_DEG). For a turn about the grip line this lies between 2.9 deg (accepted) and 5.5 deg
# (refused); tried on the first pictures of three runs. The run then ends as "wrist estimate of the late picture: ...".
LATE_PICTURE = 'TRIM_RUN_B_LATE_PICTURE'


# Slots [s], no default, they come from measured computing times (rule: run_b_connection.RUN_SLOTS): correction and rack check before leg 1; the same before leg 2; everything before stage 1 (plan, leg table, late picture, row check).
# The entry file was planned with the first two (run_b_planner.load_entry compares it). Leg 2 may not have more time than leg 1: the nominal path is planned with the longer one. The third one holds, one after the other, the estimate of
# the late picture and the row check that ends with it, and it is at most what the flow allows (run_b_flow.PLAN_TICKS). Up to f1 all of them were fixed in the program: 1.0, 1.0, 6.0.
SLOTS = 'TRIM_RUN_B_SLOTS_S'


# What the planner calculated with, against the encoders at the moment when row 0 is commanded (2.0 s after the picture). Reason: until run r2 the corrections used the joints of the plan;
# waist pitch was 4.7 to 8.5 mrad off and nobody saw it. Every joint that the path does not command itself is in one of these groups:
#   waist       pitch and roll, between pelvis and arm: 1 mrad is 0.6 mm at the front of the part.   Source: r2, at most 0.04 mrad within 2 s after each of three pictures
#   left        left arm and hand; the planner uses them for the distances to racks and own body.    Source: r2, at most 0.001 mrad
#   legs        the planner uses them for the distances to racks and own body; the pelvis itself is compared below.   Source: r2, at most 1.8 mrad
#   right_hand  fingers of the grip; the planner uses them for hand to rack and own links. They follow the part.      Source: r2, at most 1.3 mrad
#   MOVED_ARM_RAD the eight joints of the path against their command at this moment, the held target (row 0 begins at most JOIN_RAD beside it, own check). Source: r2, at most 0.12 mrad (0.07 mm at the part)
#   MOVED_PART    the part itself, from all of these together: shift of its outer points towards shelf, divider and opposite wall, calculated from both states (assembly.part_shift). The other limits are the coarse
#                 check: all of them at their limit together would be 3.3 to 4.5 mm towards the shelf. Source: r2, at most 0.47 mm. The setting can only make the limit smaller
#   MOVED_PELVIS  the pelvis pose that the planner used against the estimate of now (mm, deg).       Source: r2, at most 0.25 mm and 0.06 deg
# Limits of this check: real encoders have noise, which makes it refuse too often, not too seldom, and a zero error, which is in both values and is NOT seen here.
MOVED_RAD = dict(waist=1e-3, left=1e-3, legs=5e-3, right_hand=5e-3)
MOVED_PELVIS = (1.0, 0.2)
MOVED_ARM_RAD = 3e-4
MOVED_PART, MOVED_PART_MM = 'TRIM_RUN_B_MOVED_PART_MM', 1.0
# In both end texts of a run that came into the slot: what the program knows about the part. Up to f2 they said "part held", a fixed text without a measurement behind it (coordinator, 24 Dec, DECISION_grip_watch_v1, point 4). The evaluation reads only the
# beginning of an end text ("run B: end of leg 2 reached", "run B stopped by name in the slot"), and that has not changed; stored runs keep their old text
HOLD_SAID = 'fingers not opened by the program; whether the part is held was not measured; NOT released, NOT placed'


SOURCES = ('S13', 'S15')     # source slots whose part run B may hold. Their parts are the same, bit by bit (run_b_judge.part_difference; the judge refuses otherwise). Every other slot is refused


def held_part(slot):
    """Name of the held part in the scene, from the source slot of the order."""
    if slot not in SOURCES:
        raise ValueError('run B is built for the part of %s (got %s)' % (' or '.join(SOURCES), slot))
    return 'part_' + slot


def bend_text(fit):
    """For log and evaluation, never an exception: the driver calls it while the run is going on. fit: the entry of a record; records up to f2 do not have the bend."""
    if fit is None: return 'bend of the shelf: no rack fit in the record'      # none was made, or the check ended with an error behind it
    try:
        b = fit.get('bend')
        return 'bend of the shelf: NOT RECORDED (the log is older than this entry)' if b is None else 'bend of the shelf: measured, %+.2f mm (limit %.1f)' % (b['mm'], b['limit_mm']) if b['measured'] else 'bend of the shelf: not measured (%s)' % b['why']
    except Exception as e: return 'bend of the shelf: record not readable (%s)' % type(e).__name__


def held_first(text, held):
    """The policy plans with a model of its own that holds one part, and its body has the same name whatever the slot is (arm_fk.PART_BODY). A text that names this body gets the part that is really held in front."""
    return text if held in (None, PART_BODY) or PART_BODY not in text else 'held part: %s; planner model: %s' % (held, text)


def joint_group(name):
    if name in ('waist_pitch_joint', 'waist_roll_joint'):
        return 'waist'
    if name.startswith('right_hand_'):
        return 'right_hand'
    if re.fullmatch('(left|right)_(hip_(pitch|roll|yaw)|knee|ankle_(pitch|roll))_joint', name):
        return 'legs'
    return 'left' if name.startswith('left_') else None


def part_and_arm_moved(sides, arm_rad, limit_mm):
    """'' or what moved too far. sides: shift of the part by side [mm], keys RBF.SIDES; arm_rad: largest difference of a path joint to its command."""
    if set(sides) != set(RBF.SIDES):
        raise ValueError('the shift of the part does not name the three sides')
    text = [] if arm_rad <= MOVED_ARM_RAD else ['joint of the path %.2f mrad from its command (limit %.1f)' % (1e3 * arm_rad, 1e3 * MOVED_ARM_RAD)]
    return ', '.join(text + ['part %.2f mm towards %s (limit %.1f)' % (sides[k], w, limit_mm) for k, w in zip(RBF.SIDES, ('the shelf', 'the divider', 'the opposite wall')) if not sides[k] <= limit_mm])


def moved_since(path, now, shift):
    """'' or what moved too far since the state with which the planner calculated path (posture and waist roll from its own result). now: name -> rad; shift: pelvis now against the one it used (m, rad)."""
    used = {n: float(np.ravel(v)[0]) for n, v in path['posture'].items()}
    used['waist_roll_joint'] = float(np.ravel(path['lean_rows'])[0])      # the planner takes this one from the rows, not from the posture
    if set(used) != set(now) or 'waist_pitch_joint' not in used:
        raise ValueError('the result of the planner does not name the joints that are measured')
    text = []
    for g in dict.fromkeys(joint_group(n) for n in used):
        if g is None:
            raise ValueError('a joint without a limit: %s' % ', '.join(n for n in used if joint_group(n) is None))
        d, n = max((abs(used[n] - now[n]) if np.isfinite(used[n] - now[n]) else np.inf, n) for n in used if joint_group(n) == g)
        if d > MOVED_RAD[g]:
            text.append('%s %.2f mrad (limit %.1f)' % (n, 1e3 * d, 1e3 * MOVED_RAD[g]))
    shift = np.asarray(shift, float); mm, deg = 1e3 * float(np.linalg.norm(shift[:3])), float(np.degrees(np.linalg.norm(shift[3:])))
    if not (mm <= MOVED_PELVIS[0] and deg <= MOVED_PELVIS[1]):
        text.append('pelvis %.2f mm, %.3f deg (limits %.1f, %.1f)' % ((mm, deg) + MOVED_PELVIS))
    return ', '.join(text)


def wait_rules(env):
    out = {}
    for key, name, largest, what in WAITS:
        if not env.get(key):
            raise ValueError('TRIM_RUN_B=1 needs %s (time %s; no default)' % (key, what))
        try:
            v = float(env[key])
        except ValueError:
            v = float('nan')
        if not WAIT_MIN_S <= v <= largest:
            raise ValueError('%s must be %.2f to %.2f s (got %r)' % (key, WAIT_MIN_S, largest, env[key]))
        out[name] = v
    return out


def part_limit(env):
    v = env.get(MOVED_PART) or str(MOVED_PART_MM)
    try:
        x = float(v)
    except ValueError:
        x = float('nan')
    if not 0. < x <= MOVED_PART_MM:
        raise ValueError('%s must be above 0 and at most %.1f mm (got %r)' % (MOVED_PART, MOVED_PART_MM, v))
    return x


RACK_CHECK = 'TRIM_RUN_B_RACK_CHECK'                   # off (default): nothing is loaded; log: calculated and stored only; refuse:Y1,Y2;S1,S2,S-;X,H [mm]: ends the run (run_b_rack), its limits are part of the setting


def rack_setting(env):
    v = env.get(RACK_CHECK) or 'off'
    if v not in ('off', 'log'):
        rack_limits(v)
    return v


def rack_limits(v):
    """None (off, log) or the limits [mm] of the setting refuse:side before leg 1,side before leg 2;shelf before leg 1,shelf before leg 2,shelf less room;depth,hand before leg 2. All seven, no default."""
    if v in ('off', 'log'):
        return None
    try:
        x = [[float(k) for k in part.split(',')] for part in v[7:].split(';')] if v.startswith('refuse:') else []
    except ValueError:
        x = []
    if [len(k) for k in x] != [2, 3, 2] or not all(0. < k <= 10. for k in sum(x, [])):      # not finite is no limit either
        raise ValueError('%s must be off, log or refuse:side leg 1,side leg 2;shelf leg 1,shelf leg 2,shelf less;depth,hand with 0 < mm <= 10 (got %r)' % (RACK_CHECK, v))
    return dict(side_mm=x[0], shelf_mm=x[1][:2], shelf_less_mm=x[1][2], depth_mm=x[2][0], hand_mm=x[2][1])


GOAL_BODY, STOP_LIFT, STOP_LIFT_MAX_MM = 'TRIM_RUN_B_GOAL_BODY', 'TRIM_RUN_B_STOP_LIFT_MM', 15.0      # goal of the planner, both off without a setting (run_b_planner.set_goal_choice)


def goal_rules(env):
    if (env.get(GOAL_BODY) or '0') not in ('0', '1'):
        raise ValueError('%s must be 0 or 1 (got %r)' % (GOAL_BODY, env[GOAL_BODY]))
    try:
        lift = float(env.get(STOP_LIFT) or 0.)
    except ValueError:
        lift = float('nan')
    if not 0. <= lift <= STOP_LIFT_MAX_MM:
        raise ValueError('%s must be 0 to %.0f mm (got %r)' % (STOP_LIFT, STOP_LIFT_MAX_MM, env[STOP_LIFT]))
    return dict(body=env.get(GOAL_BODY) == '1', lift_mm=lift)


REST_HEIGHT, REST_STILL, REST_STILL_WAIT_S = 'TRIM_RUN_B_REST_HEIGHT', 'TRIM_RUN_B_REST_STILL', 5.0      # rest record (run_b_parts.RestStand), both off without a setting; with the standstill rule the record may take this long
LOWEST_A_MM = dict(legs=1.5, fixed=2.5)        # errors of stand and hand fit by the source of the pelvis height, exact joints and attitude and the one calibration file used so far, which is not exact (24 Dec, own derivation page)


def rest_rules(env):
    height, still = env.get(REST_HEIGHT) or 'fixed', env.get(REST_STILL) or '0'
    if height not in ('fixed', 'legs'):
        raise ValueError('%s must be fixed or legs (got %r)' % (REST_HEIGHT, height))
    if still not in ('0', '1'):
        raise ValueError('%s must be 0 or 1 (got %r)' % (REST_STILL, still))
    if height == 'legs' and env.get('TRIM_PLACE_MEASURED_BASE') not in (None, '', '0'):
        raise ValueError('%s=legs and TRIM_PLACE_MEASURED_BASE are two measured heights of the pelvis; only one may be on' % REST_HEIGHT)
    if height == 'legs' and still != '1':
        raise ValueError('%s=legs needs %s=1: the legs are measured only while the robot stands' % (REST_HEIGHT, REST_STILL))
    return dict(height=height, still=still == '1', wait_s=REST_STILL_WAIT_S if still == '1' else RBF.REST_WAIT_TICKS / RBF.TICK_HZ)


def lowest_a(a_mm, source):
    """'' or why a of the drift rule is too small for a stand whose height comes from source ('legs' or 'fixed'). Asked at the start of a run with the setting, and again with the rest record that the run really got; not for replays and evaluations."""
    return '' if a_mm >= LOWEST_A_MM[source] else 'a of the drift rule is %.2f mm; at least %.1f mm with the %s' % (a_mm, LOWEST_A_MM[source], dict(legs='pelvis height from the legs', fixed='fixed pelvis height')[source])


def rest_ticks(rules):
    """Longest time that the flow waits for the rest record, in ticks. With the standstill rule one slot and two ticks longer than the measurement itself: the measurement ends first and says why (movement, refused height), and a record
    that is complete at its last picture can still pass its slot. The time limit of the measurement stays wait_s. Without the rule: wait_s, as before."""
    return int(round((rules['wait_s'] + (REST_SLOT_S + .002 if rules['still'] else 0.)) * RBF.TICK_HZ))


def start_conditions(record, stand, a_mm):
    """For the log only, nothing decides by it: the four conditions under which the sentences about a and the picture check hold (rule text draft 13, registration sentence 12), each with the numbers it rests on.
    record: rest record of the run or None; stand: RestStand.log() or None (standstill rule off); a_mm: a of the drift rule."""
    record, stand = record or {}, stand or {}; source, first, heights, mean, since = record.get('z_source'), stand.get('first_s'), stand.get('heights'), (record.get('soles') or {}).get('mean_of_s'), record.get('still_since'); good = [bool(x['ok']) for x in heights or []]
    return dict(height_from_the_legs=dict(ok=source == 'legs', source=source),
                record_after_standstill=dict(ok=None not in (first, since, mean, record.get('t')) and since >= first and mean[0] >= since and record['t'] >= since, standstill_first_s=first, standstill_since_s=since, mean_of_s=mean, record_s=record.get('t')),      # since: of the standstill that lasted up to the record, after the last movement
                a_for_this_height=dict(ok=source is not None and not lowest_a(a_mm, source), a_mm=a_mm, lowest_mm=LOWEST_A_MM.get(source)),
                refused_height=dict(ok=heights is not None and len(good) <= 2 and True not in good[:-1] and bool(record) == (good[-1:] == [True]), refused=good.count(False), heights=heights))      # at most one new measurement; a record only with an accepted height


def drift_rules(env):
    out = {}
    for name, key, n, what in DRIFT:
        if not env.get(name):
            raise ValueError('TRIM_RUN_B=1 needs %s (%s; measured bound, no default)' % (name, what))
        try:
            v = [[float(x) for x in part.split(',')] for part in env[name].split(';')]
        except ValueError:
            v = []
        if [len(x) for x in v] != {1: [1], 3: [3], 6: [3, 3]}[n] or not all(0. < y <= RBF.DRIFT_MAX[key] for x in v for y in x):
            raise ValueError('%s must be %s, each above 0 and at most %.0f (got %r)' % (name, {1: 'one number', 3: 'three numbers a,b,c', 6: 'three numbers for each of two legs, a,b,c;a,b,c'}[n], RBF.DRIFT_MAX[key], env[name]))
        out[key] = v[0][0] if n == 1 else tuple(v[0]) if n == 3 else tuple(tuple(x) for x in v)
    return RBF.drift_numbers(out)


def turn_rule(env, kinds=TURN_KINDS):
    for k, what in ((TURN, 'how the part can have turned in the hand since its picture'), (TURN_SOURCE, 'where these numbers come from')):
        if not env.get(k):
            raise ValueError('TRIM_RUN_B=1 needs %s (%s; no default)' % (k, what))
    try:
        v = [[float(x) for x in part.split(',')] for part in env[TURN].split(';')]
    except ValueError:
        v = []
    if [len(x) for x in v] != [3, 3, 2, 1] or not np.all(np.isfinite(sum(v, []))) or not abs(np.linalg.norm(v[0]) - 1.) <= .01 or max(map(abs, v[1])) > .5 or not 0. < v[2][0] <= v[2][1] <= 15. or abs(v[3][0]) * v[2][1] / v[2][0] > TURN_SHIFT_M:
        raise ValueError('%s must be x,y,z;x,y,z;a,b;s: unit axis, point within 0.5 m, 0 < a <= b <= 15 deg, shift within 0.005 m at b (got %r)' % (TURN, env[TURN]))
    if v[2][1] < TURN_LEAST_DEG:
        raise ValueError('%s: the allowance is %s deg; at least %.1f deg must be checked (criterion 10)' % (TURN, v[2][1], TURN_LEAST_DEG))
    if not re.fullmatch('(%s):[0-9a-f]{64}' % '|'.join(kinds), env[TURN_SOURCE]):
        raise ValueError('%s must be %s, a colon and the sha256 of the file (got %r)' % (TURN_SOURCE, ' or '.join(kinds), env[TURN_SOURCE]))
    return dict(axis=v[0], point_m=v[1], deg=v[2], shift_m=v[3][0], source=env[TURN_SOURCE])


def slot_rule(env):
    """dict(flow, before_stage1_s). flow: settings record of the slots in ticks (run_b_flow.check_slots)."""
    v = env.get(SLOTS)
    if not v:
        raise ValueError('TRIM_RUN_B=1 needs %s (slot of correction and rack check before leg 1, the same before leg 2, slot before stage 1 [s]; no default)' % SLOTS)
    try:
        x = [1e3 * float(k) for k in v.split(',')]
    except ValueError:
        x = []
    if len(x) != 3 or not all(500. <= k <= 3000. for k in x[:2]) or not 1000. <= x[2] <= RBF.PLAN_TICKS or not all(abs(k - round(k)) < 1e-6 for k in x) or x[1] > x[0]:
        raise ValueError('%s must be leg 1,leg 2,before stage 1 with 0.5 <= s <= 3 for the legs, leg 2 not above leg 1, 1 <= s <= %.1f before stage 1, whole milliseconds (got %r)' % (SLOTS, RBF.PLAN_TICKS / RBF.TICK_HZ, v))
    return dict(flow=dict(RC.RUN_SLOTS, CORRECT_TICKS=int(round(x[0])), CORRECT_LEG2_TICKS=int(round(x[1]))), before_stage1_s=round(x[2]) / 1e3)


def before_the_late_picture(slot_s, estimate_s, check_s):
    """Ticks from the start of the slot before stage 1 to the request of the late picture: estimate and row check end with the slot."""
    return tick(slot_s) - tick(check_s) - tick(estimate_s) - PICTURE_TICKS


def slots_of_the_start(env):
    """slot_rule, and the slot before stage 1 must hold what the late picture needs."""
    r, late = slot_rule(env), late_picture_rule(env); est = r['flow']['W_ESTIMATE_TICKS'] / RBF.TICK_HZ
    if late is not None and before_the_late_picture(r['before_stage1_s'], est, late['check_s']) < tick(LATE_REST_S):
        raise ValueError('%s: %.3f s before stage 1 do not hold %.2f s before the late picture, its part pose %.1f s and the row check %.1f s' % (SLOTS, r['before_stage1_s'], LATE_REST_S, est, late['check_s']))
    return r


def late_picture_rule(env):
    """None (off) or dict(check_s, shift_mm, turn_deg)."""
    v = env.get(LATE_PICTURE)
    if not v:
        raise ValueError('TRIM_RUN_B=1 needs %s (off, or slot of the row check [s];shift [mm],turn [deg]; no default)' % LATE_PICTURE)
    if v == 'off':
        return None
    try:
        x = [[float(k) for k in part.split(',')] for part in v.split(';')]
    except ValueError:
        x = []
    if [len(k) for k in x] != [1, 2] or not np.all(np.isfinite(sum(x, []))) or not .1 <= x[0][0] <= 4. or not 0. < x[1][0] <= 35. or not 0. < x[1][1] <= 6.:
        raise ValueError('%s must be off or s;mm,deg with 0.1 <= s <= 4, 0 < mm <= 35, 0 < deg <= 6 (got %r)' % (LATE_PICTURE, v))
    return dict(check_s=x[0][0], shift_mm=x[1][0], turn_deg=x[1][1])


def part_moved(before, after, point_m):
    """(shift of the point [mm], turn [deg]) of the part in the wrist frame between two part poses: the measures of criterion 10 of the evaluation."""
    M, g = np.asarray(after, float) @ np.linalg.inv(np.asarray(before, float)), np.asarray(point_m, float)
    R = M[:3, :3]; axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])      # its length is 2 sin, the trace 1 + 2 cos of the angle
    return 1e3 * float(np.linalg.norm(R @ g + M[:3, 3] - g)), float(np.degrees(np.arctan2(np.linalg.norm(axis), np.trace(R) - 1.)))


def waist_law(env):
    return WL.mode({'TRIM_WAIST_LAW': env['TRIM_WAIST_LAW']} if env.get('TRIM_WAIST_LAW') is not None else {})


SETTINGS_BLOCK = ('SETTINGS OF THE RUN, COMPARED WITH ITS LOG', 'END OF THE SETTINGS')
_CPUS = r'[0-9]+(-[0-9]+)?(,[0-9]+(-[0-9]+)?)*'
_N = '[0-9]+(?:[.][0-9]+)?'; _N3 = ','.join([_N] * 3); _S3 = ','.join(['-?' + _N] * 3)
LEG_LOAD = 'TRIM_LEG_LOAD'      # whose y the stand at the gate starts from: 1 the leg load, 0 the walking program. Registrations up to f1 do not name it (value None)
LEFT_ARM = 'TRIM_LEFT_ARM_TERM'      # 1: the leg laws count the real left arm. A registration or a log that does not name it is one without this term
# Height window of the points that give the sideways place of the rest fit: floor (also when not named) or pelvis (rest_pose.EDGE_WINDOWS). With pelvis the declared error bound of the own place is larger (rest_feet.ERR_BOUND_PELVIS:
# 13.9 mm forward and 12.4 mm sideways instead of 10.3 and 10.8). Nothing in run B is made wider because of it: no margin of run B reads the bound, it only stands in the log (rest_bound), and the rack check stays the guard of the legs
EDGE_WINDOW = 'TRIM_REST_EDGE_WINDOW'
REGISTERED = {EDGE_WINDOW: 'floor|pelvis', LEG_LOAD: '0|1', LEFT_ARM: '0|1', FORCES_SETTING: 'off|stage1|all', grip_watch.SWITCH: '0|1', grip_moved.SWITCH: 'print|refuse', 'TRIM_RUN_B_DRIFT_A_MM': _N, 'TRIM_RUN_B_DRIFT_B_MM_S': _N, 'TRIM_RUN_B_BODY_MOTION_MM': _N3 + ';' + _N3, 'TRIM_RUN_B_ARM_LAG_MM': _N3, MOVED_PART: _N, RACK_CHECK: 'off|log|refuse:' + _N + ',' + _N + ';' + _N3 + ';' + _N + ',' + _N, GOAL_BODY: '0|1', STOP_LIFT: _N, 'TRIM_WAIST_LAW': 'off|diff', REST_HEIGHT: 'fixed|legs', REST_STILL: '0|1',
              'TRIM_RUN_B_PICTURE_AFTER_S': _N, 'TRIM_RUN_B_STOP_PICTURE_AFTER_S': _N, 'TRIM_RUN_B_CPUS': _CPUS, 'TRIM_RUN_B_CAP_S': _N, 'TRIM_RUN_B_LATE': 'refuse|mark',
              TURN: _S3 + ';' + _S3 + ';' + _N + ',' + _N + ';-?' + _N, TURN_SOURCE: '(?:%s):[0-9a-f]{64}' % '|'.join(TURN_KINDS), LATE_PICTURE: 'off|' + _N + ';' + _N + ',' + _N, SLOTS: _N3}


def registered(text):
    """The settings that the text of a registration names. Only whole lines NAME=value count, between the two lines SETTINGS_BLOCK, which stand in the text exactly once; every setting of REGISTERED stands there exactly once, and
    nothing else, no comment and no empty line. What the rest of the text says about these settings is not read. Returns the numbers as the run gets them."""
    lines = text.splitlines(); at = [[i for i, x in enumerate(lines) if x == mark] for mark in SETTINGS_BLOCK]
    if [len(x) for x in at] != [1, 1] or at[0][0] > at[1][0]:
        raise ValueError('the registration needs exactly one settings block, from the line "%s" to the line "%s"' % SETTINGS_BLOCK)
    env = {}
    for x in lines[at[0][0] + 1:at[1][0]]:
        name, _, value = x.partition('=')
        if name not in REGISTERED or not re.fullmatch(REGISTERED[name], value):
            raise ValueError('settings block of the registration: %r is not NAME=value of a setting of run B' % x)
        if name in env:
            raise ValueError('settings block of the registration: %s stands there twice' % name)
        env[name] = value
    missing = set(REGISTERED) - set(env) - {EDGE_WINDOW, LEG_LOAD, LEFT_ARM, FORCES_SETTING, grip_watch.SWITCH, grip_moved.SWITCH, LATE_PICTURE, SLOTS}      # registrations up to f1 name none of them; their slots were fixed in the program
    if missing and missing != {TURN, TURN_SOURCE}:            # registrations up to f1 do not name the turn: then it is None here, and a run with this setting is not the registered one
        raise ValueError('settings block of the registration: without %s' % ', '.join(sorted(missing)))
    return settings_of(env)


def settings_of(env):
    """The settings of a start, as numbers: from the block of a registration, or before a start from the environment itself. A start and its registration must give the same (differences)."""
    return dict(drift=drift_rules(env), part_limit_mm=part_limit(env), rack_check=rack_setting(env), goal_choice=goal_rules(env), waist_law=waist_law(env), rest_rules=rest_rules(env), waits=wait_rules(env), processors=sorted(processors(env.get('TRIM_RUN_B_CPUS'))),
                cap_s=cap_rule(env), late=env.get('TRIM_RUN_B_LATE') or 'refuse', leg_load=env.get(LEG_LOAD), left_arm_term=left_arm_setting(env), leg_forces=forces_setting(env), edge_window=rest_pose.edge_window(env), grip_watch=grip_watch.watch_rule(env), grip_moved=grip_moved.moved_rule(env), turn=turn_rule(env) if env.get(TURN) or env.get(TURN_SOURCE) else None, late_picture=(late_picture_rule(env) or 'off') if env.get(LATE_PICTURE) else None, slots=named_slots(**slot_rule(env)) if env.get(SLOTS) else dict(RC.RUN_SLOTS))


def differences(named, ran, who='log'):
    """'' or every setting in which a run is not as registered. named: registered(text); ran: logged(live) or settings_of(environment)."""
    return '; '.join('%s: %s %s, registration %s' % (k, who, ran[k], named[k]) for k in named if named[k] != ran[k])


def named_slots(flow, before_stage1_s=None):
    """The slots of a run as log and registration are compared. Logs and registrations up to f1 do not name the slot before stage 1."""
    return dict(flow) if before_stage1_s is None else dict(flow, before_stage1_s=before_stage1_s)


def left_arm_logged(live, balance=None):
    """The setting of the left arm term as the log names it. Not named: off (the term did not exist). Named without a yes or no, or other than what the law that ran says of itself (leg_law, None when it never started), or than what the laws of the take-over say (balance: record of the balance in the log of the run; not in it: a log without the term, or no such law; the H law of the take-over has to say yes or no): a text, which agrees with no registration."""
    on, law = live.get('left_arm_term', False), (live.get('leg_law') or {}).get('left_arm_term')
    over = [x for x in (balance.get(k) for k in ('left_arm_term', 'hold_law_left_arm_term')) if x is not None] if isinstance(balance, dict) else []; silent = isinstance(balance, dict) and balance.get('h_law') is True and balance.get('left_arm_term', '') is None; other = silent or any(x is not on for x in over)
    return on if isinstance(on, bool) and (law is None or law is on) and not other else 'setting %s, law %s' % (on, law) + (', laws of the take-over %s' % ([None] if silent else over) if other else '')


def leg_forces_logged(live):
    """The word of TRIM_LEG_FORCES as the log names it. Not named: off (there was no such setting; the law of such a log says False or nothing). Another word, or not the one that the law that ran says of itself (leg_law, None when there was none): a text, which agrees with no registration."""
    ran = live.get('leg_law') or {}; said, law = live.get('leg_forces', 'off'), ran.get('forces')
    if 'leg_forces' not in live and law is False: law = 'off'
    return said if isinstance(said, str) and said in FORCES_IN and (law is None or law == said) else 'setting %s, law %s%s' % (said, law, ' (%s)' % ran['reason'] if ran.get('reason') else '')      # the law that plays the path holds the part: one without a part in its place (off, no part) is not what was ordered. A second law, for the open hand, needs a place of its own in the log


def edge_window_used(env):
    """The word of TRIM_REST_EDGE_WINDOW in the settings of this start, when this program really has it: rest_pose reads it once, at its import. Another one: ValueError by name, the run does not start. Only for the program that runs; a check before the start reads the settings of another process."""
    word = rest_pose.edge_window(env)
    if word != rest_pose.EDGE_WINDOW:
        raise ValueError('%s: %s in the settings of the start, but this program has read %s when it was loaded' % (EDGE_WINDOW, word, rest_pose.EDGE_WINDOW))
    return word


def edge_window_logged(live):
    """The window of the rest fit as the log names it: the setting and the one that the program had, which have to be the same. Not named: floor (there was no such setting). Anything else: a text, which agrees with no registration."""
    if 'edge_window' not in live: return rest_pose.EDGE_WINDOWS[0]
    said, used = [(live['edge_window'] if isinstance(live['edge_window'], dict) else {}).get(k) for k in ('setting', 'used')]
    return used if isinstance(used, str) and used in rest_pose.EDGE_WINDOWS and said == used else 'setting %s, window of the program %s' % (said, used)


def logged(live, balance=None):
    """The same settings as the log of a run names them (summary). balance: record of the balance in the same log."""
    missing = [k for k in ('drift_rule', 'part_limit_mm', 'rack_check', 'goal_choice', 'waist_law', 'rest_rules', 'waits', 'processors', 'cap_s', 'late', 'slots') if k not in live]
    if missing:
        raise ValueError('the log of the run does not name %s' % ', '.join(missing))
    return dict(drift=RBF.drift_numbers(live['drift_rule']), part_limit_mm=live['part_limit_mm'], rack_check=live['rack_check']['setting'], goal_choice=live['goal_choice'], waist_law=live['waist_law'], rest_rules=live['rest_rules'], waits=live['waits'], processors=live['processors'], cap_s=live['cap_s'], late=live['late'], leg_load=live.get('leg_load'), left_arm_term=left_arm_logged(live, balance), leg_forces=leg_forces_logged(live), edge_window=edge_window_logged(live), grip_watch=grip_watch.watch_logged(live), grip_moved=live['grip_moved'].get('setting') if isinstance(live.get('grip_moved'), dict) else live.get('grip_moved', ''), turn=live.get('turn'), late_picture=(live.get('late_picture') or {}).get('setting'), slots=named_slots(live['slots'], live.get('before_stage1_s')))


def cap_rule(env):
    try:
        cap = float(env.get('TRIM_RUN_B_CAP_S', CAP_S))
    except ValueError:
        cap = float('nan')
    if not 40.0 <= cap <= 180.0:
        raise ValueError('TRIM_RUN_B_CAP_S must be 40 to 180 s (got %r)' % env.get('TRIM_RUN_B_CAP_S'))
    return cap


def start_rules(env, turn_kinds=TURN_KINDS):
    """Settings that TRIM_RUN_B=1 needs, from the environment only; raises ValueError by name. Used by the carry at the start and by the dry
    launch check. Returns dict(cap_s, late, run_s): run_s is the longest time from the take-over to the end of the run."""
    def need(key, want, why):
        if env.get(key, '') not in want:
            raise ValueError('TRIM_RUN_B=1 needs %s=%s (%s; got %r)' % (key, ' or '.join(w or 'unset' for w in want), why, env.get(key)))
    need('TRIM_INSERT_CONT', ('insert',), 'the flow runs in the insert continuation')
    need('TRIM_INSERT_STATE', ('own',), 'control inputs come from own sensors only')
    need('TRIM_INSERT_ARM_PATH', ('constant',), 'no stored insert path; the arm waits for the flow')
    need('TRIM_INSERT_NO_RETARGET', ('1',), 'constant path')
    need('TRIM_INSERT_TAKEOVER_H', ('1',), 'the H law drives the legs from the take-over to stage 1')
    need('TRIM_INSERT_KI_ATT', ('', '0', '0.0'), 'no attitude integral in the H law of run B')
    need('TRIM_DEST_FIT_IMU_YAW', ('1',), 'the rest fit takes the yaw from the policy attitude')
    need('TRIM_RUN_B_DEPTH', ('', 'full'), 'rest fit on the full picture')
    need(LEG_LOAD, ('0', '1'), 'whose y the stand at the gate starts from has to be named: 1 leg load, 0 walking program')
    need('TRIM_WRIST_FIT', ('1',), 'the part pose comes from the wrist camera')
    for k in ('TRIM_WAIST_AFTER_WALK', 'TRIM_HOLD_GAINS'):
        need(k, ('',), 'the arm law of run B uses the gains of the table; this switch is not wired')
    need('TRIM_CARRY_GRIP_EFFORT', ('', '0'), 'the fingers stay on the hold of the carry; this switch changes their targets')
    for name in ('LQR_ROUTE', 'PUSH_N', 'PUSH_T', 'TRIM_INSERT_RETARGET_FN'):
        need(name, ('', '0') if name == 'PUSH_N' else ('',), 'a development switch of other programs; it is not in the record of the run')
    need('TRIM_SENSOR_NOISE', ('',), 'exact sensors only: the gyro bias of the rest rule is zero and its measurement at an earlier standstill is not wired')
    need('TRIM_RUN_B_LATE', ('', 'refuse', 'mark'), "late results: refused; 'mark' only for a run registered as a test of the mechanism")
    cap = cap_rule(env)
    grip_watch.watch_rule(env)
    return dict(wait_rules(env), part_times=part_times_rule(env), moved=grip_moved.moved_rule(env), drift=drift_rules(env), part_mm=part_limit(env), rack_check=rack_setting(env), goal=goal_rules(env), waist_law=waist_law(env), rest=rest_rules(env), turn=turn_rule(env, turn_kinds), late_picture=late_picture_rule(env), slots=slots_of_the_start(env), cap_s=cap, late=env.get('TRIM_RUN_B_LATE') or 'refuse', leg_load=env[LEG_LOAD], left_arm_term=left_arm_setting(env), leg_forces=forces_setting(env), edge_window=rest_pose.edge_window(env), run_s=cap + max(HOLD_AFTER_S, STOP_STAND_S) + 1.0)


PART_TIMES = 'TRIM_RUN_B_PART_TIMES'


def part_times_rule(env):
    """True with TRIM_RUN_B_PART_TIMES=1: hand fit, correction and rack check are timed each for itself, only for the log. Raises ValueError by name for another value."""
    v = env.get(PART_TIMES, '')
    if v not in ('', '0', '1'):
        raise ValueError('%s must be 1 (on), 0 or unset (got %r)' % (PART_TIMES, v))
    return v == '1'


def or_none(fn):
    """A value that is only written down: None when the system does not give it, never an error of the calculation beside it."""
    try:
        return fn()
    except Exception:
        return None


def memory_rule(env):
    """The slots were measured with numpy's huge memory pages switched off (NUMPY_MADVISE_HUGEPAGE=0): with them a calculation can wait for seconds while the system makes room for
    a page. numpy reads the setting once at its start, therefore numpy itself is asked, too. Raises ValueError by name."""
    if env.get('NUMPY_MADVISE_HUGEPAGE') != '0':
        raise ValueError('TRIM_RUN_B=1 needs NUMPY_MADVISE_HUGEPAGE=0, as in the timing measurement (got %r)' % env.get('NUMPY_MADVISE_HUGEPAGE'))
    if np._core.multiarray._get_madvise_hugepage():
        raise ValueError('numpy uses huge memory pages in this process, although NUMPY_MADVISE_HUGEPAGE=0 is set (set after the start of numpy?)')


def processors(text):
    """The set of processors that a text like 0-15 or 0-3,8 names."""
    if not re.fullmatch(_CPUS, text or ''):
        raise ValueError('TRIM_RUN_B_CPUS must name the processors of the timing measurement, as 0-15 (got %r)' % (text or ''))
    return {k for part in text.split(',') for k in range(int(part.split('-')[0]), int(part.split('-')[-1]) + 1)}


def cpu_rule(env):
    """The slots were measured on certain processors. TRIM_RUN_B_CPUS names them ('0-15'), and this process must be pinned to exactly these: asked from the system, not
    taken from the setting. Raises ValueError by name. Returns the text."""
    text = env.get('TRIM_RUN_B_CPUS') or ''; want = processors(text)
    have = os.sched_getaffinity(0)
    if want != have:
        raise ValueError('process not pinned to the processors of the timing measurement: TRIM_RUN_B_CPUS=%s, this process may use %s' % (text, sorted(have)))
    return text


def length_rule(env, run_s):
    """The engine must simulate until the end of run B; raises ValueError by name."""
    ticks, need = int(env.get('TRIM_TRANSFER_TICKS', '90000')), int(round(1000 * (WALK_S + run_s)))      # engine default: 90 s
    if ticks < need:
        raise ValueError('TRIM_TRANSFER_TICKS (%d) ends the simulation inside run B; at least %d needed' % (ticks, need))


def wrist_feed(obs):
    """Fields of the sensor feed for a wrist picture: picture, its time stamp, and the encoders of the same tick. Empty without a picture."""
    if getattr(obs, 'wrist_depth', None) is None:
        return {}
    return dict(wrist_depth=np.array(obs.wrist_depth, copy=True), wrist_t=float(obs.wrist_frame_s), wrist_joints=np.array(obs.joints, float, copy=True))


def placing_started(carry):
    """Name of the first sign that the older placing path of the carry has started ('' for none). It closes the fingers further and moves the arm by its own
    plan, so it must not run beside run B."""
    for k in ('place', 'place_status', 'level_gate', '_left', '_base_gate'):
        if getattr(carry, k, None) is not None:
            return 'self.%s is set' % k
    if getattr(carry, '_hook_stand', False):
        return 'its stand has started'
    return "navigation is in the stage 'docked'" if carry.nav.stage == 'docked' else ''


def finger_hold(carry):
    """(joint names, targets in rad, feed-forward in Nm) with which the carry holds the right-hand fingers at this tick."""
    h = carry.hand_idx
    return [carry.m.joint(int(carry.m.actuator_trnid[i, 0])).name for i in h], np.array(carry.target[h], float), np.array(carry.ff[h], float)


def further_picture(carry, t):
    """Pictures after the first one (the usual one at the gate, asked for by the carry itself) go to the engine with their number, from 2 on."""
    if not getattr(carry, '_wrist_asked', False) or not getattr(carry._cont, 'wrist_request', False):
        return
    carry._wrist_n = getattr(carry, '_wrist_n', 1) + 1
    carry.wrist_out, carry._cont.wrist_request = carry._wrist_n, False
    carry.events.append([round(t - carry.t_hold, 3), 'run B: wrist picture %d requested' % carry._wrist_n])


def smoothstep(u):
    u = min(max(float(u), 0.0), 1.0)
    return u * u * (3.0 - 2.0 * u)


EVENT_STATES = ('rest', 'plan', 'stage1', 'correct', 'entry', 'stop_image', 'correct_stop', 'back_out', 'done', 'refused')   # 'rest' is the take-over


def tick(t):
    """Control tick (1 ms) of a time; all comparisons of times are made on ticks."""
    return int(round(float(t) * RBF.TICK_HZ))


def pose_4x4(T, name):
    """T as a finite 4x4 pose; anything else is an error by name (np.array(None, float) would be a silent nan)."""
    A = None if T is None else np.array(T, float)
    if A is None or A.shape != (4, 4) or not np.all(np.isfinite(A)) or np.abs(A[3] - [0, 0, 0, 1]).max() > 1e-9:
        raise ValueError('%s: no finite 4x4 pose' % name)
    return A


def path_rows(t_rows, q_rows, n):
    """(t, q) of a path with n joints, or None: at least two rows, finite, time increasing."""
    t, q = np.asarray(t_rows, float), np.asarray(q_rows, float)
    ok = t.ndim == 1 and len(t) >= 2 and q.shape == (len(t), n) and np.all(np.isfinite(t)) and np.all(np.isfinite(q)) and np.all(np.diff(t) > 0)
    return (t, q) if ok else None


def torque_12(tau, name):
    tau = np.asarray(tau, float)
    if tau.shape != (12,) or not np.all(np.isfinite(tau)) or not np.any(tau):
        raise ValueError('%s: not 12 finite values, or all zero' % name)
    return tau


class Late(RBF.RuleRefusal):
    """A result that was not there in its slot."""


def free_gb():
    """Memory that the system can still give (MemAvailable)."""
    with open('/proc/meminfo') as f:
        return next(int(x.split()[1]) for x in f if x.startswith('MemAvailable:')) / 1048576.


REST_JOB = 'rest pose (all head pictures so far)'


def on_one_processor(work):
    """End of every calculation when one processor does all of them. work: (start, end of its slot, seconds) in simulated time. The nearest end of a slot goes
    first (the first of the list when equal), also when a longer calculation has to be interrupted for it. A start or a time that is no finite number is an error by name: with it the loop below would not end. The end of a slot may be infinite."""
    for w in work:
        if not all(isinstance(v, (int, float, np.integer, np.floating)) and v == v for v in w) or np.isinf([w[0], w[2]]).any():
            raise ValueError('calculation without a number for its start, the end of its slot or its time: %s' % (tuple(w),))
    left, end = [float(w[2]) for w in work], [None] * len(work)
    now = min((w[0] for w in work), default=0.)
    while None in end:
        ready = [i for i, w in enumerate(work) if end[i] is None and w[0] <= now + 1e-9]
        later = min((w[0] for i, w in enumerate(work) if end[i] is None and w[0] > now + 1e-9), default=float('inf'))
        if not ready:
            now = later
            continue
        i = min(ready, key=lambda k: (work[k][1], k))
        run = min(left[i], later - now); left[i] -= run; now += run
        if left[i] <= 1e-9:
            end[i] = now
    return end


def timetable(recs, fits, law):
    """Seconds from the start to the end of each calculation when one processor does all of them. recs: records of the slot jobs; fits: (time, seconds) of the
    head pictures, all of them have to be done in the slot of the rest pose; law: (start, slot, seconds) of the take-over law or None. Returns (list as recs, None
    where the time is not known yet; that of the law or None). Not in it: what the control tick calculates itself."""
    rest = next((r for r in recs if r['name'] == REST_JOB), None)
    due = float('inf') if rest is None else rest['t_start'] + rest['slot_s']
    known = [k for k, r in enumerate(recs) if r is not rest and r['wall_s'] is not None]
    work = [(recs[k]['t_start'], recs[k]['t_start'] + recs[k]['slot_s'], recs[k]['wall_s']) for k in known] + [(t, due, s) for t, s in fits]
    end = on_one_processor(work + ([] if law is None else [(law[0], law[0] + law[1], law[2])]))
    out = [None] * len(recs)
    for k, e in zip(known, end):
        out[k] = e - recs[k]['t_start']
    if rest is not None:
        out[next(k for k, r in enumerate(recs) if r is rest)] = max([0.] + [e - rest['t_start'] for e in end[len(known):len(known) + len(fits)]])
    return out, None if law is None else end[-1] - law[0]


def cpu_waited():
    """Seconds that each thread of this process has waited for a processor so far (kernel: second number of schedstat); empty if it cannot be read."""
    out = {}
    try:
        for n in os.listdir('/proc/self/task'):
            with open('/proc/self/task/%s/schedstat' % n) as f:
                out[n] = 1e-9 * int(f.read().split()[1])
    except (OSError, ValueError, IndexError):
        return {}
    return out


def work_times(c0, w0):
    """For the log only: computing time of all threads since c0 = time.process_time() and waiting time for a processor since w0 = cpu_waited(). It tells a slow calculation from a busy computer."""
    w = cpu_waited()
    return dict(cpu_all_s=time.process_time() - c0, cpu_wait_s=sum(v - w0.get(k, 0.) for k, v in w.items()) if w and w0 else None)


class SlotJob:
    """One calculation with a fixed slot in simulated time: started at t, its result is taken at t + slot_s. pool None: calculated at the
    start (the simulated clock stands still); otherwise in the given executor. The real computing time counts from the start call."""

    def __init__(self, name, t, slot_s, fn, args=(), kw=None, pool=None):
        self.name, self.t, self.slot_s, self.args, self.kw = name, float(t), float(slot_s), tuple(args), dict(kw or {})
        self.due = tick(t) + tick(slot_s)
        self.value = self.error = None
        self.finished = False
        self.rec = dict(name=name, t_start=self.t, slot_s=self.slot_s, wall_s=None, done_s=None, cpu_s=None, cpu_all_s=None, cpu_wait_s=None, late=False, outcome='running',
                        load=os.getloadavg()[0], free_gb=free_gb())         # state of the computer at the start: the slots hold only in the measured range
        self._all0 = time.process_time(), cpu_waited()                      # outside the judged time: up to 30 ms on a busy computer
        self._w0 = time.perf_counter()
        if pool is None:
            self._run(fn)
        else:
            pool.submit(self._run, fn)

    def _run(self, fn):
        c0 = time.thread_time()
        try:
            self.value = fn(*self.args, **self.kw)
        except Exception as e:                       # given to the caller at the slot end, with its type
            self.error = e
        self.rec['cpu_s'] = time.thread_time() - c0
        self.rec['wall_s'] = time.perf_counter() - self._w0; self.rec.update(work_times(*self._all0))
        self.finished = True                         # last: everything above is complete when this is seen

    def ready(self, t):
        return tick(t) >= self.due

    def take(self, late='refuse', done_s=None):
        """The result at the slot end. Raises Late, or the exception of the calculation. done_s: seconds from the start to the end when one processor
        also does what runs at the same simulated time (timetable); None: nothing else runs."""
        if not self.finished:
            self.rec['late'] = True
            self.rec['outcome'] = 'late: not finished at the slot end'
            raise Late('%s late: not finished %.3f s after its start' % (self.name, self.slot_s))
        done = self.rec['done_s'] = self.rec['wall_s'] if done_s is None else max(done_s, self.rec['wall_s'])
        if done > self.slot_s:
            text = 'late: computing time %.3f s%s, slot %.3f s' % (self.rec['wall_s'], '' if done < self.rec['wall_s'] + 5e-4 else ', done %.3f s after its start because of others at the same time' % done, self.slot_s)
            self.rec['late'] = True                  # stays, also when the result is a refusal
            self.rec['outcome'] = text
            if late != 'mark':
                raise Late('%s %s' % (self.name, text))
            self.rec['outcome'] += '; ' + TIME_MARK
        elif self.error is None:
            self.rec['outcome'] = 'ok'
        if self.error is not None:
            self.rec['outcome'] = (self.rec['outcome'] + '; ' if self.rec['late'] else '') + 'refused: %s: %s' % (type(self.error).__name__, self.error)
            raise self.error
        return self.value


class Track:
    """Target of the 8 path joints: rows on a time grid (linear between them, as on the bench), standstill, stop ramp, way back.
    seg and clock: which path and the time on it (the leg law reads them); both rest while the target rests."""

    def __init__(self, q0):
        self.q = np.array(q0, float)
        self.mode, self.seg, self.clock = 'hold', None, 0.0
        self.t_rows = self.q_rows = None
        self.v = np.zeros(len(self.q))
        self._last = None

    @property
    def length(self):
        """Duration of the path that is played (s)."""
        return float(self.t_rows[-1])

    def _row(self, c):
        return np.array([np.interp(c, self.t_rows, self.q_rows[:, j]) for j in range(self.q_rows.shape[1])])

    def play(self, t, t_rows, q_rows, seg):
        """Rows from t on. A difference between the held target and row 0 (the caller limits it) leaves over GAP_BLEND_S."""
        self.t_rows, self.q_rows = np.asarray(t_rows, float) - float(t_rows[0]), np.asarray(q_rows, float)
        self.d_p = self.q - self.q_rows[0]
        self.mode, self.seg, self.t0, self.clock = 'play', seg, float(t), 0.0

    def stop(self, t):
        """Stop ramp from the last target and speed (its time: also before the update of this tick); does nothing at rest or when the ramp runs."""
        if self.mode in ('play', 'back'):
            self.mode, self.t0, self.q_a, self.v_a = 'ramp', float(t) if self._last is None else self._last, self.q.copy(), self.v.copy()

    def back(self, t):
        """Stop ramp, then back along the played path to its row 0 (mean speed BACK_SPEED, smoothstep)."""
        self.c_a = self.clock
        self.back_s = max(self.c_a / BACK_SPEED, STOP_RAMP_S)
        self.stop(t)
        if self.mode == 'ramp':
            self.want_back, self.t_back = True, self.t0 + STOP_RAMP_S
        else:                                                              # at rest already: no ramp
            self.mode, self.t_back, self.d_a = 'back', float(t), self.q - self._row(self.c_a)

    want_back = False

    @property
    def at_rest(self):
        return self.mode == 'hold'

    def update(self, t):
        """Target and target speed (difference to the previous tick, as on the bench) at t."""
        t = float(t); q = self.q; dt = 0.0 if self._last is None else t - self._last
        if dt > TRACK_STEP_S - 1e-9:
            self._last = t; raise ValueError('step of %.2f ms between two ticks, it has to be below %.1f ms' % (1e3 * dt, 1e3 * TRACK_STEP_S))
        if self.mode == 'play':
            self.clock = min(t - self.t0, float(self.t_rows[-1]))
            q = self._row(self.clock) + (1.0 - smoothstep((t - self.t0) / GAP_BLEND_S)) * self.d_p
            if t - self.t0 >= self.t_rows[-1] - 1e-9:
                self.mode = 'hold'
        elif self.mode == 'ramp':
            s = min(t - self.t0, STOP_RAMP_S)
            q = self.q_a + self.v_a * (s - s * s / (2.0 * STOP_RAMP_S))
            if t - self.t0 >= STOP_RAMP_S - 1e-9:
                self.mode = 'hold'
                if self.want_back:
                    self.want_back = False
                    self.mode, self.d_a = 'back', q - self._row(self.c_a)
        elif self.mode == 'back':
            u = smoothstep((t - self.t_back) / self.back_s)
            self.clock = self.c_a * (1.0 - u)
            q = self._row(self.clock) + (1.0 - u) * self.d_a
            if t - self.t_back >= self.back_s - 1e-9:
                self.mode = 'hold'
        self.v = (q - self.q) / dt if dt > 1e-9 else np.zeros(len(q))
        self.q, self._last = q, t
        return self.q, self.v


class ArmLaw:
    """Arm torque as on the bench: feedforward + kp (target + offset - q) + kd (target speed - rate). The offset is the command minus the state
    at the start, so the first torque equals the applied one; the gap between the measured joints and row 0 leaves over GAP_BLEND_S."""

    def __init__(self, kp, kd, lim, feedforward):
        self.kp, self.kd, self.lim, self.ff = np.asarray(kp, float), np.asarray(kd, float), np.asarray(lim, float), feedforward
        self.off = self.gap = self.ff_last = None
        self.error = ''                               # set when the feedforward failed: its last good value goes on

    def _ff(self, s):
        try:
            ff = np.asarray(self.ff(*s), float)
            if ff.shape != self.kp.shape or not np.all(np.isfinite(ff)):
                raise ValueError('not %d finite values' % len(self.kp))
            self.ff_last = ff.copy()                  # a copy: the part may reuse its array
        except Exception as e:
            self.error = self.error or 'arm feedforward: %s: %s' % (type(e).__name__, e)
            if self.ff_last is None:
                return np.full(self.kp.shape, np.nan)
        return self.ff_last

    def start(self, t, row0, q, qd, s, applied):
        gap = np.asarray(q, float) - np.asarray(row0, float)
        off = (np.asarray(applied, float) - self._ff(s) + self.kd * np.asarray(qd, float)) / self.kp
        if not (np.all(np.isfinite(gap)) and np.all(np.isfinite(off))):
            return 'arm start: joints, applied arm torque or feedforward not finite' + (' (%s)' % self.error if self.error else '')
        if np.abs(gap).max() > START_GAP_RAD:
            return 'arm start: measured joints %.2f mrad from row 0 of stage 1 (limit %.1f mrad)' % (1e3 * np.abs(gap).max(), 1e3 * START_GAP_RAD)
        if np.abs(off).max() > START_CMD_RAD:
            return 'arm start: command minus state %.2f mrad (limit %.1f mrad)' % (1e3 * np.abs(off).max(), 1e3 * START_CMD_RAD)
        self.t0, self.gap, self.off = float(t), gap, off
        return ''

    def torque(self, t, q_cmd, v_cmd, q, qd, s):
        g = self.gap * (1.0 - smoothstep((float(t) - self.t0) / GAP_BLEND_S))
        tau = self._ff(s) + self.kp * (q_cmd + self.off + g - q) + self.kd * (v_cmd - qd)
        return np.clip(tau, -self.lim, self.lim)


class RunBLive:
    """parts (all injected, none has a default):
      plan(state, W0), correct(paths, base_shift, W, t_image, leg=1, q_now=None, t_start=None, posture=None)   planner (run_b_planner.make_planner)
      rest        rest hook: call (t, joints, leg_done, state, feed); state(), record(), gate_t()
      dock_fit(depth, joints, t_picture), picture_fit(depth, joints, last, t_picture)   -> 4x4 W, or raise (run_b_wrist.WristRefusal)
      stage1      dict(t, q, label): rows of the 8 path joints, the last row is the waiting point
      plan_state(stage1, record, joints, imu) -> state of the planner
      stage1_check(stage1, state, W) -> distances per rule; raises PathRefusal when stage 1 breaks a rule at the measured stand
      posture(joints) -> name -> rad of every joint that the path does not move; called at the picture tick for the planner, and again when row 0 is commanded
      base_shift(paths, joints, imu) -> 6 values, called at the picture tick; base_anchor(record, joints, imu) once at the rest record
      feedforward(joints, rates, gyro, imu, W) -> 8 torques
      still       add(t, joints, gyro) at every tick, measure() -> dict(ok, wrist_mm_s, gyro_deg_s) or None, clear()   (run_b_parts.StandStill)
      legs        None (the take-over law stays on) or the path law (run_b_parts.PathLaw): jobs build(stage1, joints, imu, W) and
                  build_legs(built, path); start(t, s, u_prev, built) once with stage 1, extend(table of the legs), torque(t, s, seg, clock, length)
      guard       None or callable(t, s, tau_arm, q_cmd) -> bool
      arm_q, arm_v   indices of the 8 path joints in joints and rates;  arm_gain (kp, kd), arm_lim
      held_q      indices (in joints) of joints that the hold law of the carry holds and the planner wants measured: for leg 2 they follow the
                  8 commanded joints in q_now, read at the tick of the second picture (planner v18: waist roll)
    """
    PARTS = ('plan', 'correct', 'rest', 'dock_fit', 'picture_fit', 'stage1', 'stage1_check', 'plan_state', 'posture', 'base_shift', 'part_shift', 'base_anchor', 'feedforward', 'still', 'legs', 'guard', 'takeover_late', 'takeover_law',
             'arm_q', 'arm_v', 'arm_gain', 'arm_lim', 'held_q')

    def __init__(self, parts, flag=None, slots=None, late='refuse', cap_s=CAP_S, pool=None, log=print, label='', picture_after_s=None, stop_picture_after_s=None, drift=None, held=None, before_stage1_s=None):
        missing = [k for k in self.PARTS if k not in parts] + [k for k in self.PARTS if k not in ('legs', 'guard') and k in parts and parts[k] is None]
        if missing:
            raise ValueError('run B live driver: parts missing: %s' % ', '.join(missing))
        if late not in ('refuse', 'mark'):
            raise ValueError('run B live driver: late must be refuse or mark (got %r)' % (late,))
        self.waits = dict(picture_after_s=picture_after_s, stop_picture_after_s=stop_picture_after_s)
        for k, v in self.waits.items():
            if v is None or not 0. < float(v) < 60.:
                raise ValueError('run B live driver: %s missing or not a time (got %r)' % (k, v))
        self.p = dict(parts)
        self.held = held                                 # name of the held part in the scene, for the record and the words of the end only
        self.waist_added = None                          # set by the carry when the waist law starts (TRIM_WAIST_LAW=diff): calls and largest added torque
        self.moved_parts = []                         # shift of the part between picture and row 0 of each leg, for the log
        self.rack_checks = []                         # records of the optional part rack_check(leg, picture, W, result); setting log: stored only, nothing in the run reads them
        self.rack_refuses = rack_limits(self.p.get('rack_setting') or 'log') is not None
        self.late, self.cap_s, self.pool, self.log, self.label = late, float(cap_s), pool, log, label
        self.conn = RC.make_connection(self._plan_result, self._correct_result, flag, slots, drift, None if self.p.get('rest_rules') is None else rest_ticks(self.p['rest_rules']))      # refuses missing values and zero
        self.w_slot_s = self.conn.flow.w_ticks / RBF.TICK_HZ
        self.c_slot_s = {leg: v / RBF.TICK_HZ for leg, v in self.conn.flow.c_ticks.items()}      # leg -> correction slot
        self.events, self.jobs = [], []
        self.told = 0
        self.wrist_request = False                    # read and cleared by the caller: one wrist picture, please
        self.frame = None                             # the newest wrist picture not yet used: (t, depth, joints)
        self.t0 = self.t_end = self.track = self.arm = self.path = None
        self.W = None                                 # last accepted wrist estimate of this carry
        self.W_error = ''                             # why the last wrist estimate was refused
        self.rest_seen = None                         # (joints, attitude) of the tick at which the rest record was accepted
        self.errors = []                              # failed wrist fits and missing pictures, also when the second picture was good: [time, text]
        self.end_kind = None                          # of a refusal: 'rule' (a named limit, also of the driver), 'error' (of the program) or 'alarm' (contact guard); for the evaluation
        self.fault = False                            # the refusal comes from the driver itself (error, alarm, or one of its own limits), not from planner or estimate: only for the words of the end
        self.W_ff = None                              # estimate used for the part weight: fixed at the arm start, no torque step at a new picture
        self.check_job = self.check = None            # row check of stage 1 at the measured stand
        self.law_job = self.legs_job = None           # tables of the leg law
        self.job = self.dock_job = self.pic = None    # pic: dict(t_req) while a picture is awaited, then dict(t, shift)
        self.late_job = None                          # late picture before stage 1: its estimate
        self.late_seen = {}                           # the same for the record: times, both part poses, movement between them
        rule = self.p.get('late_picture'); b = before_stage1_s      # slots of the calculations that start together before stage 1: one number for all of them in a run
        self.before_s = dict(plan=PLAN_SLOT_S, check=CHECK_SLOT_S, law=LAW_SLOT_S) if b is None else dict(plan=float(b), check=float(b), law=float(b))
        most = max(self.before_s['plan'], self.before_s['law'] if self.p.get('legs') is not None else 0.)      # the late picture counts back from here, see _late_picture
        if rule is not None and before_the_late_picture(most, self.w_slot_s, rule['check_s']) < tick(LATE_REST_S):
            raise ValueError('run B live driver: no time for the late picture: slot of plan and leg table %.1f s, estimate %.1f s, row check %.1f s' % (most, self.w_slot_s, rule['check_s']))
        self.stage1_start = None                      # what was measured at the start of stage 1
        self.rest_at_stop = None                      # what the rest rule measured when the second picture was asked for
        self.t_rest_arm = None                        # tick time at which the target came to rest
        self.arm_run = False
        self.state_seen = None
        self.hold_from = None
        self.record = None
        self.played, self.estimates, self.part_times = [], [], []          # for the record: rows given to the arm, accepted part poses
        self.stop_max = None                          # longest time from the stop to the second picture that the plan of leg 1 covers
        self.shots = []                              # wrist pictures as the fits got them (filled by the assembly, saved at the end)
        self.rest_job, self.rest_fits = None, []      # rest pose with its slot; (time, computing time) of the head pictures
        self.takeover_law = None                      # (start, slot, computing time) of the H law of the take-over
        self.W_before = None                          # estimate before the last one
        self.fingers = None                           # hold of the right-hand fingers by the carry (record only)
        self.takeover_late = ''                       # the H law of the take-over was not ready in its slot
        self.first_refusal = {}                       # leg: why its first correction was refused, if a new picture was taken after it
        self.takeover_good = self.q_good = None       # last usable torque of the take-over law, last usable target
        self.fallback = None                          # (t, difference) after an error of the leg law: the take-over law drives the legs
        self.leg_times = []                           # one entry per correction, see _leg_time
        self.refused_in = None                        # flow state in which the refusal came

    def _take(self, job):
        """Result of a calculation at the end of its slot: in time only if one processor would also have done everything else of the same simulated time."""
        done = timetable([j.rec for j in self.jobs], self.rest_fits, self.takeover_law)[0]
        try:
            return job.take(self.late, next(d for j, d in zip(self.jobs, done) if j is job))
        except Late as e:
            times = self._times() if job.name in BEFORE_STAGE_1 else ''
            if not times:
                raise
            raise Late('%s; %s' % (e, times)) from None

    # ---- the connection fetches finished results ----------------------------------------------------------------------------------
    def _plan_result(self, state, W0):
        return self._take(self.job)

    def _correct_result(self, paths, base_shift, W, t_image, leg=1, q_now=None, t_start=None, posture=None):
        j = self.job; a, k = j.args, j.kw
        same = (a[0] is paths and np.array_equal(a[1], base_shift) and np.array_equal(a[2], W) and a[3] == t_image and k['leg'] == leg
                and k['t_start'] == t_start and posture is not None and k['posture'] == posture and (k['q_now'] is None) == (q_now is None) and (q_now is None or np.array_equal(k['q_now'], q_now)))
        if not same:
            raise RuntimeError('the finished correction was calculated for other inputs')
        try: value = self._take(j)
        finally: self._leg_time(t_image, t_start, j)
        return self._checked(value) if self.rack_refuses else value

    def _leg_time(self, t_asked, t_start, job):
        """What run_b_planner.correct says about the time of a leg: into the record for every correction, before any rule of the flow, also when it was refused or came too late; a line in the log when the planner was asked for a longer time. t_asked: end of the estimate, start of the correction; t_start: tick of the first row, the end of its slot."""
        got = (job.value if job.error is None else job.error) if job.finished else None; got = got[0] if isinstance(got, tuple) else got; x = got.get('leg_time') if isinstance(got, dict) else getattr(got, 'leg_time', None)      # tuple: with the rack check
        if x is None: return
        t = round(float(t_start), 3); self.leg_times.append(dict(x, t_asked=float(t_asked), t_start=float(t_start)))
        if x['calls'] > 1 and x['returned_s'] is not None:
            text = 'leg %d lengthened from %.2f to %.2f s: acceleration limit (planned %.2f s; %.3f rad/s2 for the reaction of the arm, now %.3f, limit %.2f; %d calls of the planner)' % tuple(x[k] for k in ('leg', 'first_s', 'returned_s', 'planned_s', 'acceleration_first', 'acceleration', 'limit', 'calls'))
            self.events.append((t, text)); self.log('run B at %.3f s: %s' % (t, text))

    def new_events(self):
        """Names of the states entered since the last call (for the engine's evaluation rows; nothing comes back)."""
        n, self.told = self.told, len(self.events)
        return [str(e[1]) for e in self.events[n:] if e[1] in EVENT_STATES]

    def _timed(self, part, leg, fn):
        """For the log only (switch TRIM_RUN_B_PART_TIMES): start and end of one part of a slot on the clock of the computer, with the nice value of the process and the load at its start. No limit and no decision reads it. Off: fn itself."""
        if not self.p.get('part_times'):
            return fn

        def run(*a, **k):
            rec = dict(part=part, leg=leg, nice=or_none(lambda: os.nice(0)), load=or_none(lambda: os.getloadavg()[0]), start=time.time(), end=None); self.part_times.append(rec)
            try:
                return fn(*a, **k)
            finally:
                rec['end'] = time.time()
        return run

    def _submit(self, name, t, slot_s, fn, *args, **kw):
        j = SlotJob(name, t, slot_s, fn, args, kw, self.pool)
        self.jobs.append(j)
        return j

    # ---- observation (every tick, also before the take-over) ------------------------------------------------------------------------
    def observe(self, t, joints, leg_done, state, feed):
        """tick_hook of the continuation: the rest step and the wrist pictures. An unknown field in the feed is an error (refused at the next
        step): no other value, in particular no simulator value, reaches the run."""
        if feed is not None:
            extra = sorted(set(feed) - set(FEED))
            if extra:
                raise ValueError('sensor feed has fields that are not in the input list: %s' % ', '.join(extra))
        r = self.p['rest']
        was, w0 = r.state(), time.perf_counter()
        r(t, joints, leg_done, state, feed)
        spent = time.perf_counter() - w0
        if 'feeding' in (was, r.state()) and feed is not None and feed.get('depth') is not None and spent > 5e-4:      # a picture that was fitted: from the feet gate to the acceptance. Later the hook does nothing; a pause that the system makes there is no fit
            self.rest_fits.append((float(t), spent))
        if feed is None:
            return
        if self.rest_job is None and r.state() == 'accepted':
            self.rest_seen = (np.array(joints, float), np.array(feed['imu'], float))
            self.rest_job = SlotJob(REST_JOB, t, REST_SLOT_S, r.record)
            self.rest_job.rec['wall_s'] += self.rest_fits[-1][1] if self.rest_fits else 0.; self.jobs.append(self.rest_job)      # with the fit of the last picture
        if feed.get('wrist_depth') is not None:
            self.frame = (float(feed['wrist_t']), feed['wrist_depth'], np.array(feed['wrist_joints'], float))
            if self.dock_job is None:                 # the picture at the feet gate: only one taken from the gate on and in time
                (tp, depth, j), self.frame = self.frame, None
                gate = r.gate_t()
                if gate is None or not 0 <= tick(tp) - tick(gate) <= tick(FRAME_WAIT_S):
                    self.events.append((round(float(t), 3), 'wrist picture of %.3f s not used: not in the time of the feet gate' % tp))
                    return
                self.dock_job = self._submit('dock wrist estimate', tp, DOCK_SLOT_S, self._timed('hand fit', 'first picture', self.p['dock_fit']), depth, j, tp)

    # ---- one control tick after the take-over -----------------------------------------------------------------------------------------
    def step(self, t, joints, rates, gyro, imu, tau_takeover, legs_before, arm_before, hook_error=None):
        """tau_takeover: torque of the take-over law at this tick; legs_before, arm_before: applied at the previous tick.
        Returns (12 leg torques, 8 arm torques or None, reason of the end or '')."""
        t = float(t); s = (joints, rates, gyro, imu)
        q, qd = np.asarray(joints, float)[self.p['arm_q']], np.asarray(rates, float)[self.p['arm_v']]
        if self.t0 is None:
            self.t0 = t
            self.conn.takeover(t)
        if hook_error:
            self._fault('observation error: %s' % hook_error)
        elif t - self.t0 > self.cap_s:
            self._fault('time limit: %.0f s after the take-over' % self.cap_s, rule=True)
        try:
            if tick(t) == tick(self.t0):              # the H law is built by the continuation, with a slot of its own
                self.takeover_late, self.takeover_law = str(self.p['takeover_late']() or ''), self.p['takeover_law']()
                done = timetable([j.rec for j in self.jobs], self.rest_fits, self.takeover_law)[1]
                if not self.takeover_late and done is not None and done > self.takeover_law[1]:
                    self.takeover_late = 'computing time %.3f s, done %.3f s after its start because of others at the same time, slot %.3f s' % (self.takeover_law[2], done, self.takeover_law[1])
                if self.takeover_late and self.late != 'mark':
                    self._fault('leg law of the take-over late: %s' % self.takeover_late, rule=True)
            self._advance(t, s, q, qd, legs_before, arm_before)
        except Exception as e:                        # never into the control tick
            self._fault('driver error in state %s: %s: %s' % (self.conn.state, type(e).__name__, e))
        self._note_state(t)
        arm = q_cmd = None
        if self.conn.state == 'plan' or self.arm_run and self.conn.state in ('entry', 'stop_image', 'correct_stop'):      # before stage 1 and before the second picture; without a gap: a refused correction at the stop asks at once for a new picture
            try:
                self.p['still'].add(t, joints, gyro)
            except Exception as e:
                self._fault('rest rule %s: %s: %s' % ('before stage 1' if self.conn.state == 'plan' else 'at the 0.20 m stop', type(e).__name__, e))
        if self.arm_run:
            try:
                q_cmd, v_cmd = self.track.update(t)
                if not (np.all(np.isfinite(q_cmd)) and np.all(np.isfinite(v_cmd))):
                    raise ValueError('not finite')
                self.q_good = q_cmd.copy()
            except Exception as e:                    # the target stays where it was
                self._fault('arm target: %s: %s' % (type(e).__name__, e))
                self.track.q, self.track.v, self.track.mode, self.track.want_back = self.q_good.copy(), np.zeros(len(self.q_good)), 'hold', False
                q_cmd, v_cmd = self.track.q, self.track.v
            if self.track.at_rest:
                self.t_rest_arm = t if self.t_rest_arm is None else self.t_rest_arm
            else:
                self.t_rest_arm = None
        legs = self._legs(t, s, tau_takeover, legs_before)
        if self.arm_run:
            arm = self.arm.torque(t, q_cmd, v_cmd, q, qd, s + (self.W_ff,))
            if self.arm.error:
                self._fault(self.arm.error)
            if self.p['guard'] is not None:
                self._guard(t, s, arm, q_cmd)
        self._note_state(t)                           # again: the leg law and the guard can refuse after the first look
        return legs, arm, self._end(t)

    def grip_finding(self, t, reason, loss):
        """From the grip watch of the carry (grip_watch.py), before the step of the same tick. The run is refused by name: this very tick stops the arm, nothing is played, corrected or taken after it, and there is no way back out (that is
        why it does not go through the guard). Before the take-over the refusal waits: the driver then only holds and ends. loss: a named limit; otherwise an error. In the hold after another refusal the first reason stays, the finding is added to the end text."""
        if self.conn.state == 'refused':
            self.found_in_hold = reason
            return
        self.end_kind = 'rule' if loss else 'error'
        self.conn.refuse(reason, loss)

    def _hold_said(self):
        """What the program knows about the part, for the end texts of a run that came into the slot."""
        w = self.grip_watch
        if w is None:
            return HOLD_SAID
        return 'fingers not opened by the program; %sNOT released, NOT placed' % (w.words() + '; ' if w.words() else '')

    def _fault(self, reason, rule=False):
        """Refusal because of an error or a limit of the driver (rule: a named limit, no error of the program)."""
        if self.conn.state != 'refused':
            self.fault = True
            self.conn.refuse(reason, rule)

    def refuse_from_outside(self, reason):
        """For the carry: something that belongs to this run but not to the driver cannot work. The driver ends the run with its hold, as after every refusal."""
        self._fault(reason)

    def _refuse_for(self, text, e):
        """Refusal because of the exception e: a rule keeps its own words, anything else is an error and says its type."""
        rule = RBF.is_rule(e)
        self.conn.refuse('%s%s%s' % (text, '' if rule else type(e).__name__ + ': ', e), rule)

    def _note_state(self, t):
        """Logs a new state; a refusal starts the hold here, wherever it came from."""
        st = self.conn.state
        if st == 'refused' and self.hold_from is None:
            self.hold_from = t
            self.end_kind = self.end_kind or ('rule' if self.conn.flow.refused_by_rule and not self.errors else 'error')
            if self.track is not None:
                self.track.want_back = False
                self.track.stop(t)
        if st != self.state_seen:
            if st == 'refused':
                self.refused_in = self.state_seen
            self.events.append((round(t, 3), st) if st != 'refused' else (round(t, 3), st, self.conn.reason))
            self.log('run B at %.3f s: %s%s' % (t, st, '' if st != 'refused' else ': ' + str(self.conn.reason)))
            self.state_seen = st

    def _guard(self, t, s, tau_arm, q_cmd):
        try:
            alarm = bool(self.p['guard'](t, s, tau_arm, q_cmd))
        except Exception as e:
            self._fault('guard error: %s: %s' % (type(e).__name__, e))
            return
        before = self.conn.state
        if alarm and before not in ('refused', 'back_out'):
            self.conn.guard(t, True)
            self.fault = self.conn.state == 'refused'
            self.end_kind = 'alarm' if self.fault else None
            if self.conn.state == 'back_out':
                self.track.back(t)
                self.job = self.pic = None

    def _legs(self, t, s, tau_takeover, legs_before):
        """The leg law that is on: the take-over law until stage 1, then the path law. An error of the path law gives the legs back to the
        take-over law without a step in the torque; the run is refused by name."""
        law = self.p['legs']
        try:
            self.takeover_good = torque_12(tau_takeover, 'take-over law')
        except Exception as e:                        # its last good torque goes on; the run is refused
            self._fault(str(e))
            if self.takeover_good is None:
                self.takeover_good = np.array(legs_before, float)
        tau_takeover = self.takeover_good
        if law is None or not self.arm_run:
            return tau_takeover.copy()
        if self.fallback is None:
            try:
                return torque_12(law.torque(t, s, self.track.seg, self.track.clock, self.track.length), 'torque')
            except Exception as e:
                self.fallback = (t, np.asarray(legs_before, float) - tau_takeover)
                self._fault('path law: %s: %s' % (type(e).__name__, e))
        t_f, d = self.fallback
        return tau_takeover + (1.0 - smoothstep((t - t_f) / GAP_BLEND_S)) * d

    grip_watch, found_in_hold = None, ''          # the watch of the carry (switch TRIM_RUN_B_GRIP_WATCH), None: off; a finding during the hold after another refusal

    def note_fingers(self, carry):
        """Record only: finger targets and feed-forward at the take-over and their largest change until the end (0 expected)."""
        if self.t0 is None or 'error' in (self.fingers or {}):
            return
        try:
            self._note_fingers(*finger_hold(carry))
        except Exception as e:                        # only a record: never in the way of the control tick
            self.fingers = dict(error='%s: %s' % (type(e).__name__, e))

    def _note_fingers(self, names, target, ff):
        if self.fingers is None:
            self.fingers = dict(names=list(names), target_rad=target.tolist(), feed_forward_nm=ff.tolist(), largest_target_change_rad=0., largest_feed_forward_change_nm=0., ticks=0)
        f = self.fingers; f['ticks'] += 1
        for k, now, first in (('largest_target_change_rad', target, f['target_rad']), ('largest_feed_forward_change_nm', ff, f['feed_forward_nm'])):
            f[k] = max(f[k], float(np.abs(now - np.array(first)).max()))

    def _stop_latest(self):
        """Ticks after the stop at which the wait for rest ends. After a refused estimate or correction the first limit has passed already: then until the
        latest picture time that leg 1 is planned for."""
        if not self.conn.flow.retries['image_stop']:
            return tick(STOP_PICTURE_LATEST_S)
        if self.stop_max is not None:
            return tick(self.stop_max) - PICTURE_TICKS
        return tick(self.conn.flow.stop_image_due) - tick(self.w_slot_s) - tick(self.t_rest_arm)

    def _hold_end(self):
        """Tick at which the hold after a refusal ends. At the 0.20 m stop the part stands in the slot and goes on drifting in the hand; the plan of leg 1
        covers stop_max plus the two slots, counted from the stop. A way back out of the slot is not checked and not made."""
        if self.refused_in in ('stop_image', 'correct_stop') and self.t_rest_arm is not None:
            stood = STOP_STAND_S if self.stop_max is None else min(STOP_STAND_S, self.stop_max + self.w_slot_s + self.c_slot_s[2])
            return max(tick(self.t_rest_arm) + tick(stood), tick(self.hold_from) + tick(HOLD_MIN_S))
        return tick(self.hold_from) + tick(HOLD_AFTER_S)

    def _named(self, tail):
        """Reason and tail of a refusal, with the held part in front when one of them names the part of the planner's model."""
        return held_first('%s%s' % (self.conn.reason, tail), self.held)

    def _end(self, t):
        """Reason of the end, or ''. The marks of late results and the label of the inputs are always part of it."""
        tail = ''
        if self.conn.state == 'refused' and not self.fault and self.W_error and self.refused_in in ('stage1', 'stop_image'):
            tail += '; last wrist estimate: ' + self.W_error
        leg = {'stage1': 1, 'correct': 1, 'stop_image': 2, 'correct_stop': 2}.get(self.refused_in)
        if self.conn.state == 'refused' and leg in self.first_refusal:
            tail += '; first refusal of leg %d: %s' % (leg, self.first_refusal[leg])
        if self.late == 'mark' and (self.takeover_late or any(j.rec['late'] and j.finished for j in self.jobs)):      # a late result was used or read
            tail += '; %s: does not count as a successful insertion' % TIME_MARK
        if self.found_in_hold:
            tail += '; during the hold: ' + self.found_in_hold
        if self.label:
            tail += '; ' + self.label
        if self.conn.state == 'refused':
            if tick(t) < self._hold_end():
                return ''
            if self.refused_in in AFTER_STOP and not self.fault:
                return 'run B stopped by name in the slot; %s (%s): %s' % (
                    self._hold_said(), 'on the way to full depth' if self.refused_in == 'done' else 'at the 0.20 m stop', self._named(tail))
            return 'FAILED: run B refused by name: ' + self._named(tail)
        if self.conn.state == 'done' and self.t_rest_arm is not None and tick(t) - tick(self.t_rest_arm) >= tick(END_HOLD_S):
            return 'run B: end of leg 2 reached, %.1f s standstill complete; %s%s' % (END_HOLD_S, self._hold_said(), tail)
        return ''

    # ---- the steps --------------------------------------------------------------------------------------------------------------------
    def _advance(self, t, s, q, qd, legs_before, arm_before):
        st = self.conn.state
        if self.legs_job is not None and st != 'refused' and self.legs_job.ready(t):
            job, self.legs_job = self.legs_job, None
            try:
                self.p['legs'].extend(self._take(job))
            except Exception as e:
                self._fault('leg law table of the legs: %s%s' % ('' if RBF.is_rule(e) else type(e).__name__ + ': ', e), rule=RBF.is_rule(e))
                return
        if st == 'rest':
            self._rest(t, s)
        elif st == 'plan':
            self._plan(t, s, q, qd, legs_before, arm_before)
        elif st in ('stage1', 'stop_image'):
            self._picture(t, s, 1 if st == 'stage1' else 2)
        elif st in ('correct', 'correct_stop'):
            self._corrected(t, s, 1 if st == 'correct' else 2)
        elif st == 'entry':
            if self.track.at_rest and self.track.clock >= self.t_stop - 1e-9:
                self.conn.entry_done(t, self.track.q.copy())
        elif st == 'back_out':
            if self.track.at_rest:
                self.conn.arrived_waiting_point(t)

    def _rest(self, t, s):
        r = self.p['rest']; st = r.state(); gate = r.gate_t()
        if st in ('not_measured', 'no_leg_load', 'start_failed', 'feeder_error'):
            why = r.why() if hasattr(r, 'why') else ''
            if st == 'no_leg_load':
                self.conn.refuse('leg load: no position at the gate: %s' % why, True)
                return
            self.conn.refuse('rest pose: %s%s' % (st, '; ' + why if why else ''), st == 'not_measured')
            return
        rec = None
        if self.rest_job is not None and self.rest_job.ready(t):
            try:
                rec = self._take(self.rest_job)
            except Late as e:
                self.conn.refuse('rest pose: %s' % e, True)
                return
        if self.conn.rest(self.t0 if gate is None else gate, t, rec) and rec is not None:
            self.record = dict(rec)
            if self.rest_seen is None:
                self._fault('rest pose: encoders and attitude of its tick missing')
                return
            source = self.record.setdefault('z_source', 'fixed')
            if source != (self.p.get('rest_rules') or rest_rules({}))['height']:
                self._fault('rest record: pelvis height %s, setting %s' % (source, self.p['rest_rules']['height'] if self.p.get('rest_rules') else 'fixed'))
                return
            why = lowest_a(self.conn.flow.drift['a_mm'], source) if self.p.get('check_a') else ''
            if why:
                self.conn.refuse(why, True)
                return
            self.p['base_anchor'](self.record, *self.rest_seen)      # the tick of the record, not of the take-over

    def _plan(self, t, s, q, qd, legs_before, arm_before):
        if self.W is None:
            if self.dock_job is None:
                gate = self.p['rest'].gate_t()
                if tick(t) - tick(self.t0 if gate is None else gate) > tick(FRAME_WAIT_S):
                    self.conn.refuse('no wrist picture at the feet gate')
                return
            if not self.dock_job.ready(t):
                return
            try:
                self.W = pose_4x4(self._take(self.dock_job), 'result')
            except Exception as e:
                self._refuse_for('wrist estimate of the dock picture: ', e)
                return
        if self.job is None:
            state = self.p['plan_state'](self.p['stage1'], self.record, np.array(s[0], float), np.array(s[3], float))
            if self.p.get('late_picture') is None:
                self.check_job = self._submit('stage 1 row check', t, self.before_s['check'], self.p['stage1_check'], self.p['stage1'], state, self.W.copy())
            self.job = self._submit('nominal plan', t, self.before_s['plan'], self.p['plan'], state, self.W.copy())
            if self.p['legs'] is not None:
                self.law_job = self._submit('leg law table of stage 1', t, self.before_s['law'], self.p['legs'].build, self.p['stage1'], np.array(s[0], float),
                                            np.array(s[3], float), self.W.copy())
            return
        if self.check_job is None:
            self._late_picture(t, s)
            return
        if not all(j is None or j.ready(t) for j in (self.job, self.law_job, self.check_job)):
            return
        times = self._times()
        if times:
            self.log('run B at %.3f s: %s' % (t, times))
        rest = self.p['still'].measure()               # the 0.3 s up to now; plan and leg table are as old as their slots, stand and row check too, or with the late picture as old as that picture
        if rest is None or not rest['ok']:
            self.conn.refuse('start of stage 1: ' + ('no rest measurement of the last 0.3 s' if rest is None else 'the robot is not at rest: wrist against the feet %.2f / %.2f mm/s, mean gyro %.3f deg/s'
                                                     % (*rest['wrist_mm_s'], rest['gyro_deg_s'])), rest is not None)
            return
        try:
            self.check = self._take(self.check_job)
        except Exception as e:
            self._refuse_for('row check of stage 1: ', e)
            return
        if not self.conn.plan(t, *self.job.args):
            return
        self.job = None
        self.p['still'].clear()                        # measured anew before the second picture
        self.stage1_start = dict(t=float(t), rest=dict(rest), wrist_estimate_age_s=float(t) - (self.late_seen.get('t_picture') or self.dock_job.rec['t_start']),
                                 base_shift=np.asarray(self.p['base_shift'](self.conn.flow.paths, s[0], s[3]), float).tolist())      # movement of the stand since the plan (m, rad); its limits are those of the leg law start
        s1 = self.p['stage1']; self.W_ff = self.W.copy()
        if path_rows(s1['t'], s1['q'], len(q)) is None:
            self._fault('stage 1: rows invalid')
            return
        self.arm = ArmLaw(*self.p['arm_gain'], self.p['arm_lim'], self.p['feedforward'])
        why = self.arm.start(t, s1['q'][0], q, qd, s + (self.W_ff,), arm_before) if arm_before is not None else 'arm start: no applied arm torque'
        if why:
            self.conn.refuse(why, '(limit ' in why)
            return
        track = Track(s1['q'][0])
        if self.p['legs'] is not None:                # both hand-overs at this tick, each from the last applied torque
            try:
                built = self._take(self.law_job)
                self.p['legs'].start(t, s, np.array(legs_before, float), built)
            except Exception as e:
                self._fault('leg law of stage 1: %s%s' % ('' if RBF.is_rule(e) else type(e).__name__ + ': ', e), rule=RBF.is_rule(e))
                return
            moved = getattr(self.p['legs'], 'grip_moved', None)
            if moved is not None:
                self.events.append((round(t, 3), 'fingers of the grip moved %.1f mrad since the leg table was made' % (1e3 * moved)))
            self.legs_job = self._submit('leg law table of the legs', t, LAW_SLOT_S, self.p['legs'].build_legs, built, self.conn.flow.paths['path'])
        track.play(t, s1['t'], s1['q'], 'stage1')
        self._note_rows(t, 'stage1', s1['t'], s1['q'])
        self.track, self.arm_run, self.q_good = track, True, track.q.copy()

    def _late_picture(self, t, s):
        """One more picture so late that its estimate and the row check end with the slots of plan and leg table (the later one: stage 1 waits for both). Whatever goes wrong ends the run by name: not at rest, no picture, estimate or check refused or late, part moved too far.
        Taken in the carry posture in front of the rack; it gives the part in the hand only, the rack fit is never used on it."""
        rule, what = self.p['late_picture'], 'late picture before stage 1: '
        if self.pic is None:
            if tick(t) < max(j.due for j in (self.job, self.law_job) if j is not None) - tick(rule['check_s']) - tick(self.w_slot_s) - PICTURE_TICKS:
                return
            rest = self.p['still'].measure()
            if rest is None or not rest['ok']:
                self.conn.refuse(what + ('no rest measurement of the last 0.3 s' if rest is None else 'the robot is not at rest: wrist against the feet %.2f / %.2f mm/s, mean gyro %.3f deg/s' % (*rest['wrist_mm_s'], rest['gyro_deg_s'])), rest is not None)
                return
            self.frame = None                         # an older picture is never used
            self.wrist_request, self.pic = True, dict(t_req=t, rest=dict(rest))
            return
        if self.late_job is None:
            if self.frame is not None and tick(self.frame[0]) >= tick(self.pic['t_req']):
                (tp, depth, j), self.frame = self.frame, None
                if tick(tp) != tick(t):               # joints, stand and picture must be of one moment
                    self._fault('late wrist picture of %.3f s arrived at %.3f s: its joints and the stand would be of different moments' % (tp, t))
                    return
                if self.p.get('moved_rule'):
                    try:
                        self.pic['hand'] = dict(self.p['posture'](s[0]))      # finger joints of this moment, for the movement in the hand
                    except Exception as e:            # only this number is lost: with print the run goes on, with refuse it ends before leg 1
                        self.pic['hand'], self.no_hand = None, 'finger joints of the late picture: %s: %s' % (type(e).__name__, e)
                self.pic.update(t=tp, state=self.p['plan_state'](self.p['stage1'], self.record, np.array(s[0], float), np.array(s[3], float)))
                self.late_job = self._submit('wrist estimate, late picture', tp, self.w_slot_s, self._timed('hand fit', 'late picture', self.p['picture_fit']), depth, j, self.W.copy(), tp)
            elif tick(t) - tick(self.pic['t_req']) > tick(FRAME_WAIT_S):
                self.conn.refuse(what + 'no wrist picture within %.1f s' % FRAME_WAIT_S)
            return
        if not self.late_job.ready(t):
            return
        self.late_seen = dict(t_request=float(self.pic['t_req']), t_picture=float(self.pic['t']), t=float(t), W_first=self.W.tolist(), rest=self.pic['rest'])
        try:
            W = pose_4x4(self._take(self.late_job), 'result')
        except Exception as e:
            self._refuse_for('wrist estimate of the late picture: ', e)
            return
        shift, turn = part_moved(self.W, W, self.p['turn']['point_m'])
        self.late_seen.update(W=W.tolist(), shift_mm=shift, turn_deg=turn)
        text = 'part since the first picture: grip point %.2f mm (limit %.1f), turn %.2f deg (limit %.1f)' % (shift, rule['shift_mm'], turn, rule['turn_deg'])
        self.log('run B at %.3f s: late picture of %.3f s, %s' % (t, self.pic['t'], text))
        if not (shift <= rule['shift_mm'] and turn <= rule['turn_deg']):
            self.conn.refuse(what + text, True)
            return
        if self.p.get('moved_rule'):
            self.moved_first = dict(t=self.late_seen['t_picture'], W=W.copy(), posture=self.pic['hand'])
            if self.p['moved_rule'] == 'refuse' and self.pic['hand'] is not None:
                self.room_job = self._submit('part to hand in the late picture', t, rule['check_s'], self.p['moved']().to_hand, W.copy(), self.pic['hand'])
        state, self.pic, self.W = self.pic['state'], None, W      # from here on the driver uses this pose. Plan and leg table were made with the first one: the first correction calculates the rows of the legs anew from its own picture; the leg table keeps the first pose to the end of leg 2 (about 0.03 Nm)
        self.check_job = self._submit('stage 1 row check', t, rule['check_s'], self.p['stage1_check'], self.p['stage1'], state, W.copy())

    def _times(self):
        """With the late picture: computing time of each calculation before stage 1 and when it was done if one processor does all of them (timetable: the nearest end of a slot goes first, so a slow plan delays the row check, not the
        late estimate). For the record, the log and the words of a late calculation. '' without the late picture."""
        if self.p.get('late_picture') is None:
            return ''
        done = timetable([j.rec for j in self.jobs], self.rest_fits, self.takeover_law)[0]; r3 = lambda x: None if x is None else round(float(x), 3)
        rows = self.late_seen['times'] = [dict(name=j.name, t_start=j.t, slot_s=j.slot_s, wall_s=r3(j.rec['wall_s']), done_s=r3(d)) for j, d in zip(self.jobs, done) if j.name in BEFORE_STAGE_1]
        return 'computing times: ' + ', '.join('%s %s' % (x['name'], 'not finished' if x['done_s'] is None else '%.3f s, done %.3f s after its start, slot %.1f s' % (x['wall_s'], x['done_s'], x['slot_s'])) for x in rows)

    def _picture(self, t, s, leg):
        """Picture, wrist estimate and base shift, then the correction job. leg 1: at the waiting point; leg 2: at the 0.20 m stop."""
        call = self.conn.picture if leg == 1 else self.conn.picture_stop
        if self.pic is None:
            if not self.track.at_rest or self.t_rest_arm is None:
                return
            waited = tick(t) - tick(self.t_rest_arm)
            if leg == 2:
                rest = self.p['still'].measure()
                if waited < tick(self.waits['stop_picture_after_s']) or not (rest is not None and rest['ok']):
                    if waited >= self._stop_latest():
                        self.conn.refuse('not at rest for the second picture %.2f s after the stop: %s' % (waited / RBF.TICK_HZ, 'no measurement' if rest is None else
                                         'wrist against the feet %.2f / %.2f mm/s, mean gyro %.3f deg/s' % (*rest['wrist_mm_s'], rest['gyro_deg_s'])), rest is not None)
                    return
                if self.stop_max is not None and (waited + PICTURE_TICKS) / RBF.TICK_HZ > self.stop_max + 1e-9:
                    self.conn.refuse('second picture %.3f s after the stop, leg 1 is planned for %.3f s at the most' % (waited / RBF.TICK_HZ, self.stop_max), True)
                    return
                self.rest_at_stop = dict(rest, waited_s=waited / RBF.TICK_HZ)
            elif waited < tick(self.waits['picture_after_s']):
                return
            self.frame = None                         # an older picture is never used
            self.wrist_request, self.pic = True, dict(t_req=t)
            return
        if 't' not in self.pic:
            if self.frame is not None and tick(self.frame[0]) >= tick(self.pic['t_req']):
                tp, depth, j = self.frame
                self.frame = None
                if tick(tp) != tick(t):               # joints, body pose and picture must be of one moment
                    self._fault('wrist picture of %.3f s arrived at %.3f s: its joints and the body pose would be of different moments' % (tp, t))
                    return
                self.pic.update(t=tp, held=[float(s[0][k]) for k in self.p['held_q']], shift=np.array(self.p['base_shift'](self.conn.flow.paths, s[0], s[3]), float),
                                posture=dict(t=float(t), joints=dict(self.p['posture'](s[0]))))      # s: encoders and attitude as every control tick gets them, on the normal sensor way
                if self.p.get('rack_check') is not None:
                    self.pic['seen'] = dict(t=tp, depth=depth.copy(), joints=j.copy())
                self.job = self._submit('wrist estimate, picture %d' % leg, tp, self.w_slot_s, self._timed('hand fit', leg, self.p['picture_fit']), depth, j, self.W.copy(), tp)
            elif tick(t) - tick(self.pic['t_req']) > tick(FRAME_WAIT_S):
                self.events.append((round(t, 3), 'no wrist picture within %.1f s' % FRAME_WAIT_S)); self.errors.append(self.events[-1])
                t_req, self.pic = self.pic['t_req'], None
                call(t, None, None, t_req)            # the flow allows one more picture, then it refuses
            return
        if not self.job.ready(t):
            return
        try:
            W = pose_4x4(self._take(self.job), 'result')
        except Late as e:                             # late is a refusal of the run, not a reason for one more picture
            self.conn.refuse(str(e), True)
            return
        except Exception as e:
            W, self.W_error = None, str(e) if RBF.is_rule(e) else '%s: %s' % (type(e).__name__, e)
            if not RBF.is_rule(e):
                self.errors.append((round(t, 3), self.W_error))
            self.events.append((round(t, 3), 'wrist estimate refused: %s' % self.W_error))
            self.log('run B at %.3f s: wrist estimate refused: %s' % (t, self.W_error))
            if leg == 2 and tick(t) + 1 + PICTURE_TICKS + tick(self.w_slot_s) > tick(self.conn.flow.stop_image_due):      # request at the next tick
                self.conn.refuse('wrist estimate at the 0.20 m stop refused; no time for one more picture (the standstill is planned until %.3f s)' % self.conn.flow.stop_image_due, True)
                return
        if leg == 1 and self.p.get('moved_rule') == 'refuse' and W is not None and self._moved_too_far(t, W):
            return
        pic, self.pic, self.job = self.pic, None, None
        if not call(t, W, pic['shift'], pic['t'], pic['posture']):
            return
        self.W_before, self.W, self.W_error = self.W, W, ''
        self.estimates.append(dict(leg=leg, t_picture=float(pic['t']), t=float(t), W=W.tolist(), base_shift=[float(v) for v in pic['shift']], posture=dict(t=pic['posture']['t'], joints=dict(pic['posture']['joints']))))
        self.t_image = t
        if leg == 2:                                  # the 8 commanded joints of the stop, then the measured ones of the planner
            self.conn.flow.set_stop_joints(list(self.conn.flow.q_stop)[:len(self.track.q)] + pic['held'])
        correct = self._timed('correction', leg, self.p['correct']) if not self.rack_refuses else self._correct_and_check(t, leg, pic['seen'])
        self.job = self._submit('correction, leg %d' % leg, t, self.c_slot_s[leg], correct, self.conn.flow.paths, list(self.conn.flow.base_shift), W, t,
                                leg=leg, q_now=None if leg == 1 else [float(v) for v in self.conn.flow.q_stop],
                                t_start=RBF.row0_time(t, self.conn.flow.c_ticks[leg]), posture=pic['posture'])
        if self.p.get('rack_check') is not None and not self.rack_refuses:
            self._rack_check(t, leg, pic['seen'], W, self.job)

    moved_first = room_job = None; no_hand = ''  # late picture: time, part pose, posture; the job that measures its distance to the hand (refuse only)

    def _moved_too_far(self, t, W):
        """Rule A with the switch on refuse (nobody has set it yet): the run ends by name before leg 1, no new picture. A missing first pose or distance is a refusal by name and never a pass; one that comes too late is a rule, any other exception an error of the program."""
        why = 'movement of the part in the turn not measured: '
        try:
            if self.no_hand:
                self.conn.refuse(why + self.no_hand, False); return True
            if self.room_job is None or not self.room_job.ready(t):
                self.conn.refuse(why + ('no late picture' if self.room_job is None else 'its distance to the hand is not calculated yet'), True); return True
            room, link = self._take(self.room_job)
            m = self.p['moved'](); far, limit = m.way_mm(m.corners, self.moved_first['W'], W), room - m.less_mm
            if far <= limit:
                return False
            self.conn.refuse('movement of the part in the turn: farthest corner %.2f mm, limit %.2f mm (part to hand %.2f mm at %s, less %.1f); leg 1 not started' % (far, limit, room, link, m.less_mm), True)
        except Exception as e:
            self._refuse_for(why, e)
        return True

    def _moved_in_the_hand(self):
        """Rule A for the log, after the last command of the run: dict of the values or of the reason why there are none."""
        try:
            second = [e for e in self.estimates if e['leg'] == 1]
            if self.moved_first is None or not second:
                return dict(not_measured='no late picture before stage 1' if self.moved_first is None else 'no accepted picture before leg 1')
            if self.moved_first['posture'] is None:
                return dict(not_measured=self.no_hand)
            r = self.p['moved']()(self.moved_first['W'], self.moved_first['posture'], np.asarray(second[-1]['W'], float))
            return dict(r, t_first=self.moved_first['t'], t_second=second[-1]['t_picture'], only_printed=self.p['moved_rule'] == 'print')
        except Exception as e:
            return dict(not_measured='%s: %s' % (type(e).__name__, e))

    def _correct_and_check(self, t, leg, picture):
        """Setting refuse: correction and rack check are ONE calculation with the slot of the correction. A refused correction is not checked, its own rule applies. An error of the check is an error of the program.
        The check gets the part pose from the arguments of the correction (paths, base shift, W, ...): the timing mode of the replay gives every call another one."""
        def both(*a, **k):
            rec = dict(leg=leg, t_picture=float(picture['t']), t=float(t)); w0 = time.perf_counter()
            try:
                r = self._timed('correction', leg, self.p['correct'])(*a, **k)
            except Exception:
                rec.update(rule=None, text='no check: the correction has refused'); self.rack_checks.append(rec)
                raise
            w1 = time.perf_counter()
            try:
                rec.update(self._timed('rack check', leg, self.p['rack_check'])(leg, picture, np.array(a[2], float), r))
                if rec.get('rule') not in (0, 2, 3) or rec['rule'] == 0 and not all(np.isfinite(float(rec['reduced_mm'][m])) for m in RBF.MARGIN_KEYS):
                    raise ValueError('answer of the rack check not usable: rule %r' % (rec.get('rule'),))
            except Exception as e:
                rec.update(rule='error', text='%s: %s' % (type(e).__name__, e))
                error = RuntimeError('rack check: %s' % rec['text']); error.leg_time = r.get('leg_time') if isinstance(r, dict) else None      # the correction itself had finished: its time stays in the record
                raise error from e
            finally:
                rec['wall_s'] = time.perf_counter() - w1; rec['sum_s'] = time.perf_counter() - w0; self.rack_checks.append(rec)      # processor times: record of the slot calculation, for both together
            return r, rec
        return both

    def _checked(self, value):
        """Result of _correct_and_check at the end of its slot: the result of the correction with the smaller distances, or the refusal by name (final, no new picture)."""
        r, rec = value; self.log('run B at %.3f s: rack check of leg %d: rule %s %s; %s; correction and check %.3f s, of it the check %.3f s' % (rec['t'], rec['leg'], rec['rule'], rec['text'], bend_text(rec.get('fit')), rec['sum_s'], rec['wall_s']))
        if rec['rule'] != 0:
            raise RBF.PathRefusal('rack check', 'leg %d: %s' % (rec['leg'], rec['text']))
        less, more = rec['reduced_mm'], dict(margins_planner_mm=dict(r['margins_mm']))
        if r.get('picture_max_s') is not None:        # longest wait at the stop: the planner calculated it with its own distances
            more['picture_max_s'] = RBF.wait_left(r['picture_max_s'], r['margins_mm'], less, self.conn.flow.drift['b_mm_s'])
        return dict(r, margins_mm=dict(less), **more)

    def _rack_check(self, t, leg, picture, W, job):
        """Setting log: planner against picture, directly after the correction in the same tick and thread. It is no job of the run: its time stands beside that of the correction, so neither a late result nor
        an error of it reaches the run. slot_s is what "refuse" would have needed: correction and check together."""
        rec = dict(leg=leg, t_picture=float(picture['t']), t=float(t))
        try:
            if not job.finished or job.error is not None:      # no path: the rule for the refused correction applies, there is nothing to compare
                rec.update(rule=None, text='no check: ' + ('the correction is not finished' if not job.finished else 'the correction has refused'))
            else:
                all0 = time.process_time(), cpu_waited(); w0 = time.perf_counter()
                try:
                    rec.update(self._timed('rack check', leg, self.p['rack_check'])(leg, picture, W.copy(), job.value))
                except Exception as e:                # an error of the check is "no measurement", rule 3
                    rec.update(rule=3, text='no measurement of the rack: %s: %s' % (type(e).__name__, e))
                rec['wall_s'] = time.perf_counter() - w0; rec.update(work_times(*all0)); rec['sum_s'] = job.rec['wall_s'] + rec['wall_s']; rec['late'] = rec['sum_s'] > job.slot_s
            self.log('run B at %.3f s: rack check of leg %d (log only): rule %s %s; %s%s' % (t, leg, rec['rule'], rec['text'], bend_text(rec.get('fit')), '; late, %.3f s' % rec['sum_s'] if rec.get('late') else ''))
        except Exception as e:
            rec.setdefault('rule', 3); rec['text'] = 'check not stored: %s: %s' % (type(e).__name__, e)
        self.rack_checks.append(rec)

    def _corrected(self, t, s, leg):
        """At the slot end: the finished correction goes to the flow with the time of its call, and row 0 is commanded at this tick."""
        if not self.job.ready(t):
            return
        if not (self.conn.correct if leg == 1 else self.conn.correct_stop)(self.t_image):
            if self.conn.state in ('stage1', 'stop_image'):      # a rule that depends on the part pose: one new picture and one new correction
                self.job, self.first_refusal[leg] = None, str(self.conn.flow.log[-1][2])
                self.W = self.W_before                # the refused pose is not the start of the next estimate
                text = 'leg %d refused, one new picture: %s' % (leg, self.first_refusal[leg])
                self.events.append((round(t, 3), text))
                self.log('run B at %.3f s: %s' % (t, text))
            return
        after = tick(t) - tick(self.t_image) - tick(self.c_slot_s[leg])
        if after > tick(ROW0_LATE_S):
            self.conn.refuse('row 0 of leg %d comes %.3f s after the end of its slot' % (leg, after / RBF.TICK_HZ), True)
            return
        self.job = None
        path = self.conn.flow.correct_result['path']
        rows = path_rows(path['t'], path['q'], len(self.track.q))
        if rows is None:
            self._fault('corrected path of leg %d: rows invalid' % leg)
            return
        t_rows, q_rows = rows
        moved = moved_since(path, self.p['posture'](s[0]), self.p['base_shift'](dict(path=path), s[0], s[3]))      # against the planner's own result: what it really calculated with
        limit = self.p.get('part_mm') or MOVED_PART_MM; sides = self.p['part_shift'](path, s[0], self.p['base_shift'](dict(path=path), s[0], s[3])); arm = float(np.abs(np.asarray(s[0])[self.p['arm_q']] - self.track.q).max())
        self.moved_parts.append(dict(leg=leg, t=float(t), part_mm={k: float(sides[k]) for k in sides}, arm_mrad=1e3 * arm, limit_mm=limit)); coarse = part_and_arm_moved(sides, arm, limit); room, short = self.conn.flow.moved_before_row_0(leg, sides); self.moved_parts[-1].update(room)
        by_side = lambda d: ' / '.join('%.2f' % d[k] for k in RBF.SIDES)
        self.log('run B at %.3f s: leg %d, part since its picture towards shelf / divider / opposite wall %s mm; body motion allowed for %s; reserve of the drift rule %s, left %s' % (t, leg, by_side(sides), *(by_side(room[k]) for k in ('body_mm', 'reserve_mm', 'left_mm'))))
        moved = ', '.join(x for x in (moved, coarse, short) if x)
        if moved:
            self.conn.refuse('leg %d not started: the robot does not stand as the planner took it: %s' % (leg, moved), True)
            return
        jump = float(np.abs(q_rows[0] - self.track.q).max())
        if jump > JOIN_RAD:
            self.conn.refuse('corrected path of leg %d starts %.2f mrad from the held target (limit %.1f mrad)' % (leg, 1e3 * jump, 1e3 * JOIN_RAD))
            return
        if self.legs_job is not None:
            self._fault('leg law table of the legs: its slot has not ended at the start of leg %d' % leg)
            return
        if leg == 1:                                  # the rows end at the stop: leg 2 is played only from its own correction
            n, given = int(path['stop_row']) + 1, self.conn.flow.correct_result.get('t_to_stop_s')
            if not 2 <= n <= len(t_rows):
                self._fault('corrected path of leg 1: stop_row %d of %d rows' % (n - 1, len(t_rows)))
                return
            real = (tick(t) - tick(self.t_image)) / RBF.TICK_HZ + float(t_rows[n - 1] - t_rows[0])
            if given is None or not abs(real - float(given)) <= STOP_TIME_TOL_S:
                self._fault('corrected path of leg 1: stop_row is reached %.3f s after the estimate, the planner says %s' % (real, given))
                return
            t_rows, q_rows = t_rows[:n], q_rows[:n]
            longest = self.conn.flow.correct_result.get('picture_max_s')
            self.stop_max = None if longest is None else float(longest)
            self.t_stop = float(t_rows[-1] - t_rows[0])
        ask = getattr(self.p['legs'], 'leg_high', None)      # only the path law has it; '' with its setting FORCES off
        high = ask('leg%d' % leg, float(t_rows[-1] - t_rows[0])) if ask else ''
        if high:
            self.conn.refuse('leg %d not started: %s' % (leg, high), True)
            return
        self.path = path
        self.track.play(t, t_rows, q_rows, 'leg%d' % leg)
        self._note_rows(t, 'leg%d' % leg, t_rows, q_rows, self.conn.flow.correct_result)
        self.t_rest_arm = None

    def _note_rows(self, t, seg, t_rows, q_rows, result=None):
        """Rows as they are played from t on, and the planner's own values of a corrected leg."""
        r = dict(seg=seg, t0=float(t), t=[round(float(v) - float(t_rows[0]), 6) for v in t_rows], q=np.round(np.asarray(q_rows, float), 7).tolist())
        if result is not None:
            r.update({k: None if result.get(k) is None else float(result[k]) for k in ('t_to_x0_s', 't_to_stop_s', 't_to_stop_end_s', 'picture_max_s')})
            r['margins_mm'] = {str(k): None if v is None else float(v) for k, v in result['margins_mm'].items()}
        self.played.append(r)

    def say_moved(self, folder=None):
        """Rule A: calculated, printed and written into a file of its own (run_b_grip_moved.json) after the log of the run is on the disk, so that nothing of it can cost the log. The log itself names only the setting. Without a folder (replay) nothing is written."""
        if not self.p.get('moved_rule'):
            return
        r = self._moved_in_the_hand()
        self.log('run B: ' + ('movement of the part in the turn: not measured: ' + r['not_measured'] if 'not_measured' in r else grip_moved.words(r)) + (' (only printed: no word of this program about a weak grip)' if self.p['moved_rule'] == 'print' else ' (setting refuse)'))
        if folder is not None:
            with open(os.path.join(folder, 'run_b_grip_moved.json'), 'w') as f:
                json.dump(r, f, default=float)
        return r

    def save_pictures(self, folder):
        try:
            return self._save_pictures(folder)
        finally:
            self.say_moved(folder)

    def _save_pictures(self, folder):
        """run_b_pictures.npz: depth and joint angles of every wrist picture as the fit got them. The checksums taken at the fit are in the summary."""
        kept = [x for x in self.shots if 'depth' in x]
        np.savez(os.path.join(folder, 'run_b_pictures.npz'), **{'%s_%d' % (k, i): x[k] for i, x in enumerate(self.shots) if 'depth' in x for k in ('depth', 'joints')})
        return len(kept)

    def _part_times(self):
        """Lines for the log at the end of the run, one per part; also a part that was still calculating then."""
        for r in self.part_times:
            self.log('run B: time of %s, leg %s: %s to %s on the clock of the computer%s, nice %s, load %s' % (r['part'], r['leg'], *(('%.3f' % x if x else 'still running') for x in (r['start'], r['end'])), '' if r['end'] is None else ', %.3f s' % (r['end'] - r['start']), r['nice'], None if r['load'] is None else round(r['load'], 1)))
        return dict(part_times=[dict(r) for r in self.part_times]) if self.p.get('part_times') else {}

    def summary(self):
        return dict(**self._part_times(), **(dict(grip_moved=dict(setting=self.p['moved_rule'])) if self.p.get('moved_rule') else {}), **({} if self.grip_watch is None else dict(grip_watch=self.grip_watch.record())), held_part=self.held, end_kind=self.end_kind, errors=self.errors, rest_fits=self.rest_fits, takeover_law=self.takeover_law, processors=sorted(os.sched_getaffinity(0)), numpy_huge_pages=bool(np._core.multiarray._get_madvise_hugepage()), nice=os.nice(0), wrist_pictures=[{k: v for k, v in x.items() if k not in ('depth', 'joints')} for x in self.shots], state=self.conn.state, reason=self.conn.reason, waits=dict(self.waits), cap_s=self.cap_s, waist_added=None if self.waist_added is None else dict(self.waist_added), drift_rule=dict(self.conn.flow.drift), fingers=self.fingers, takeover_late=self.takeover_late, refused_in=self.refused_in, rest_at_stop=self.rest_at_stop, events=list(self.events), jobs=[dict(j.rec) for j in self.jobs], moved_before_row_0=list(self.moved_parts), part_limit_mm=self.p.get('part_mm') or MOVED_PART_MM, goal_choice=self.p.get('goal') or dict(body=False, lift_mm=0.), turn=self.p.get('turn'), late_picture=dict(self.late_seen, setting=self.p.get('late_picture') or 'off'), waist_law=self.p.get('waist_law') or 'off', rest_rules=self.p.get('rest_rules') or rest_rules({}), start_conditions=start_conditions(self.record, getattr(self.p['rest'], 'stand', lambda: None)(), self.conn.flow.drift['a_mm']), rest_stand=None if self.record is None else {k: self.record.get(k) for k in ('z_source', 'z_fixed', 'soles', 'heights_refused', 'still_first', 'still_since', 'still')}, rack_check=dict(setting='off' if self.p.get('rack_check') is None else self.p.get('rack_setting') or 'log', records=list(self.rack_checks)),
                    played=list(self.played), leg_times=list(self.leg_times), estimates=list(self.estimates), first_estimate=None if self.W_ff is None else np.asarray(self.W_ff, float).tolist(),
                    row_check=self.check, stage1_start=self.stage1_start, rest_record=None if self.record is None else {k: np.asarray(v, float).tolist() for k, v in self.record.items() if k in ('x', 'y', 'z', 'yaw', 'attitude', 't')},
                    slots=dict(self.conn.flow.slots), before_stage1_s=self.before_s['plan'], late=self.late, leg_load=self.p.get('leg_load'), left_arm_term=self.p.get('left_arm_term'), leg_forces=self.p.get('leg_forces', 'off'), edge_window=dict(setting=self.p.get('edge_window', rest_pose.EDGE_WINDOWS[0]), used=rest_pose.EDGE_WINDOW), rest_bound=None if self.record is None else self.record.get('err_bound'), leg_law=self.p['legs'].record() if hasattr(self.p.get('legs'), 'record') else None, label=self.label, inputs=[list(x) for x in INPUTS], own_inputs=list(OWN_INPUTS),
                    flow_log=[[str(v) if not isinstance(v, (int, float, str, type(None))) else v for v in e] for e in self.conn.flow.log])
