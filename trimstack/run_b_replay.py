"""OFFLINE replay of the whole run B chain on the recorded sensors of a finished run (TRIM_RUN_B=rest, bus and insert_inputs recorded). No simulation step.

What it shows, and what not: "This shows wiring, time line and planner decisions only. From stage 1 on the replay feeds the commanded arm joints back as
encoders, freezes all other sensors, and uses the recorded part pose of walk 25 instead of both later pictures. It says nothing about rest, drift or picture
quality at the stop." That was written for --later-W, the only source at that time; with --render both later pictures are rendered and go through the real fit. In more detail: the sensors stop changing at the end of the record. When stage 1 begins later than that, the checks at the start
of the arm (joints against row 0, fingers moved) see that last state, too. The recorded part pose (--later-W) is allowed here only, never in a live run.

THREE SOURCES after the start of stage 1:
  --later-W, --render   record of a walk with stand. BODY, WAIST, LEGS AND FINGERS STAND STILL from the start of stage 1 on. These two modes CANNOT find an error in how the program follows a
                        movement of the body or of the waist. Run r2 failed on exactly such an error (joints of the plan used for the corrections), and the replay before it had shown 2.4 mm of reserve.
  --recorded            record of a run B that has moved its arm (insert_inputs.npz at every tick, run_b_wrist_*.npz). All joints, attitude, applied torques and pictures come from the record until its
                        end, so body and waist move as they did. The torques of the replay do not act: the robot follows the path of the RECORDED run, not one that this program would plan otherwise.
                        --leg1-as-run plans leg 1 with the joints of the plan, as the program did up to r2; then the path is the one that the robot really followed, and leg 2 is comparable.
                        The result of that leg is relabelled with the joints of the picture, so with this option the comparison before row 0 cannot refuse leg 1.
                        --old-joints LEG is a planted fault: that leg is planned with the joints of the plan (leg 2: except waist roll, as up to r2) and says so in its result.

--timing N measures every calculation of the chain N times, each time in a new process; --timing-rest M: only M times for those that are not in CLOSE. For the calculations in a slot these processes branch off directly before
the first call of this replay, so they start from the same state of the program as in a run. The
part pose of the corrections is moved by up to 1 mm and 0.3 deg per axis. The balance law of the take-over, the first head picture and a second table row of the
first part pose start a new interpreter each time. One process after the other, as in the run. The load and the free memory (MemAvailable) before and after each
one are in the table, because the slots are judged by real time. They hold only up to load_limit and down to memory_limit_gb: the range in which EVERY calculation was measured
(smallest of the largest loads, largest of the smallest free memories). User time and system time stand apart: with numpy's huge memory pages the system time took up to 4 s of a
call, and it changed from call to call; therefore run B needs NUMPY_MADVISE_HUGEPAGE=0, here as in the run. Exit code 0 only when the chain ends in the state 'done'.

python -B -m trimstack.run_b_replay RUN OUT.json [--template T.npz] --stage1 S.npz --entry E.npz --later-W PATH.npz | --render SEED | --recorded --odometry X Y --picture-after S --stop-picture-after S --drift-a MM --drift-b MM_S --body-motion 'S,D,W;S,D,W' --arm-lag 'S,D,W' --turn='AXIS;POINT;DEG,DEG;M' --turn-source=KIND:SHA256 --late-picture=off --slots-s=1.0,1.0,6.0 [--late mark] [--timing N [--timing-rest M] [--seed K]]"""
import argparse
import hashlib
import json
import os
import re
import resource
import select
import signal
import sys
import time
from pathlib import Path

import numpy as np

from .run_b_old_runs import OLD_KINDS, UP_TO_F1

CHAIN = ('dock wrist estimate', 'wrist estimate, picture 1', 'wrist estimate, picture 2', 'nominal plan', 'stage 1 row check', 'leg law table of stage 1', 'leg law table of the legs', 'correction, leg 1', 'correction, leg 2')      # calculations with a slot that the run itself has to reach
CLOSE = ('dock wrist estimate', 'wrist estimate, late picture', 'wrist estimate, picture 1', 'wrist estimate, picture 2', 'first part pose, new interpreter', 'balance law of the take-over, new interpreter', 'correction, leg 1', 'correction, leg 2')      # little room in the slot: more calls
sha = lambda f: hashlib.sha256(Path(f).read_bytes()).hexdigest()


def fed(joints, rates, live, t):
    """Joints and rates that the replay feeds as measured. Before stage 1 the recorded ones. From the hand-over on the arm stands on the commanded row plus the
    rest of the start gap that the arm law still adds, so the applied torque goes on without a jump (row 0 alone put a step of gain x gap on every joint). The arm has
    the speed of the target and of the shrinking gap, every other joint stands: with a speed of zero the arm law gives damping x speed (elbow 0.34 Nm at 42.20 s) and the contact guard takes
    it for a force. Target and speed are those of the previous tick, because the target moves on only after the feed: gain x speed x 1 ms stays in the torque (up to about 0.18 Nm on the waist)."""
    j, r = np.array(joints, float), np.array(rates, float)
    if live.track is not None:
        import trimstack.run_b_live as RL
        gap = getattr(live.arm, 'gap', None); gap = np.zeros(len(live.track.q)) if gap is None else np.asarray(gap, float); u = min(max((float(t) - (live.arm.t0 if gap.any() else float(t))) / RL.GAP_BLEND_S, 0.), 1.)
        r[:] = 0.; j[live.p['arm_q']] = live.track.q + gap * (1. - RL.smoothstep(u)); r[live.p['arm_v']] = live.track.v - gap * 6. * u * (1. - u) / RL.GAP_BLEND_S
    return j, r



def library_pose(W, source):
    """Part pose in the hand (4x4) that the recorded run took from its grip library: the last row with that source. A rest run whose dock estimate was accepted logs the estimate as W from the feet gate on."""
    if len(source) != len(W):
        raise ValueError('the record has %d part poses and %d names of their source' % (len(W), len(source)))
    rows = np.flatnonzero(np.char.startswith(np.asarray(source, dtype=str), 'library prior'))
    if not len(rows):
        raise ValueError('no row of the recorded run has its part pose from the grip library')
    return np.asarray(W, float)[rows[-1]].reshape(4, 4)


# Settings that every replay plays with; as_started refuses a run that had another one
PART_KG = '0.135'      # [kg], no run names it
FIXED = dict(TRIM_INSERT_CONT='insert', TRIM_INSERT_STATE='own', TRIM_INSERT_TAKEOVER_H='1', TRIM_INSERT_KI_ATT='0', TRIM_INSERT_BLEND_S='0.05', TRIM_INSERT_ARM_PATH='constant', TRIM_INSERT_NO_RETARGET='1', TRIM_RUN_B='1', TRIM_DEST_FIT_IMU_YAW='1', TRIM_WRIST_FIT='1', TRIM_TRANSFER_TICKS='141000')


def path_of(template):
    """(hash for the log, path provider) as the carry sets them: of an old run from its file, of a run without one the function that refuses."""
    from . import insert_arm as IA
    return (IA.NO_TEMPLATE, IA.no_path) if template is None else (sha(template), IA.constant_provider(template))


def settings(a):
    """Environment of the run, as far as the continuation reads it. With --template that of a run B from before it took no insert template; a live run refuses the variable today."""
    return dict(FIXED, NUMPY_MADVISE_HUGEPAGE=os.environ.get('NUMPY_MADVISE_HUGEPAGE', ''), TRIM_RUN_B_CPUS=','.join(str(k) for k in sorted(os.sched_getaffinity(0))),
                **({} if a.template is None else dict(TRIM_INSERT_CONSTANT_TEMPLATE=a.template)), PART_KG=PART_KG, TRIM_LEG_LOAD='0',      # the position at the gate is an argument of the replay
                TRIM_RUN_B_LATE=a.late, TRIM_RUN_B_TURN=a.turn, TRIM_RUN_B_TURN_SOURCE=a.turn_source, TRIM_RUN_B_LATE_PICTURE=a.late_picture, TRIM_RUN_B_SLOTS_S=a.slots_s, TRIM_RUN_B_PICTURE_AFTER_S=a.picture_after, TRIM_RUN_B_STOP_PICTURE_AFTER_S=a.stop_picture_after, TRIM_RUN_B_DRIFT_A_MM=a.drift_a, TRIM_RUN_B_DRIFT_B_MM_S=a.drift_b, TRIM_RUN_B_BODY_MOTION_MM=a.body_motion, TRIM_RUN_B_ARM_LAG_MM=a.arm_lag, TRIM_RUN_B_RACK_CHECK=a.rack_check, TRIM_RUN_B_GOAL_BODY=a.goal_body, TRIM_RUN_B_STOP_LIFT_MM=a.stop_lift, TRIM_RUN_B_REST_HEIGHT=a.rest_height, TRIM_RUN_B_REST_STILL=a.rest_still, TRIM_RUN_B_ENTRY=a.entry, TRIM_RUN_B_ENTRY_SHA256=sha(a.entry), TRIM_RUN_B_STAGE1=a.stage1, TRIM_RUN_B_STAGE1_SHA256=sha(a.stage1))


# What a replay does with each TRIM_ name in the settings file of a run (as_started). A name that stands in none of these groups is refused. A test holds the groups against the modules that the replay plays.
# In none of them on purpose: the three switches of motion.py that only a development bench may set (test_preshape_guard keeps their names out of every other file). A run that has one of them is refused
# TAKEN: in the environment of the replay, as the run had them. TRIM_RUN_B_GRIP_WATCH is read, but the watch itself is made by the carry: a replay has none
TAKEN = ('TRIM_CARRY_GRIP_EFFORT', 'TRIM_CARRY_INDEX_SQUEEZE', 'TRIM_CARRY_SQUEEZE', 'TRIM_HOLD_GAINS', 'TRIM_INDEX_CLEAR_DEV', 'TRIM_INSERT_ARM_T', 'TRIM_INSERT_HOLD_S', 'TRIM_INSERT_REC', 'TRIM_INSERT_RETARGET_FN', 'TRIM_LEFT_ARM_TERM', 'TRIM_LEFT_REF_HOLD', 'TRIM_LEFT_REST_ROLL', 'TRIM_LEG_FORCES', 'TRIM_REST_EDGE_WINDOW',
         'TRIM_PLACE_IK_LOG', 'TRIM_PLACE_MEASURED_BASE', 'TRIM_PLACE_REACH_PAIR_ORDER', 'TRIM_PLACE_SUPPORTED_RELEASE', 'TRIM_REST_TAU', 'TRIM_RUN_B_CAP_S', 'TRIM_RUN_B_GRIP_WATCH', 'TRIM_RUN_B_GRIP_MOVED', 'TRIM_RUN_B_MOVED_PART_MM', 'TRIM_RUN_B_PART_TIMES', 'TRIM_SENSOR_NOISE', 'TRIM_TEST_PEL_SHIFT', 'TRIM_TURN_LADDER',
         'TRIM_WAIST_AFTER_WALK', 'TRIM_WAIST_LAW')
# ARGUMENTS: as an argument of the replay, as the run had them; an argument of the caller comes later and counts more
ARGUMENTS = {'TRIM_RUN_B_GOAL_BODY': '--goal-body', 'TRIM_RUN_B_STOP_LIFT_MM': '--stop-lift', 'TRIM_RUN_B_REST_HEIGHT': '--rest-height', 'TRIM_RUN_B_REST_STILL': '--rest-still', 'TRIM_RUN_B_RACK_CHECK': '--rack-check'}
# ITS_OWN: set by settings() and as_started, in part from the file. May be other than in the run, and nothing is refused for it: late results are only marked, head pictures have half the size, the position at the gate is an argument, whatever it came from in the run (no leg load), and the replay names the processors that it really has.
# Every other value that the replay sets itself has to be that of the run (FIXED, and the checksums of entry and stage 1), otherwise the run is refused
ITS_OWN = ('TRIM_DEST_FIT_IMU_YAW', 'TRIM_INSERT_ARM_PATH', 'TRIM_INSERT_BLEND_S', 'TRIM_INSERT_CONSTANT_TEMPLATE', 'TRIM_INSERT_CONT', 'TRIM_INSERT_KI_ATT', 'TRIM_INSERT_NO_RETARGET', 'TRIM_INSERT_STATE', 'TRIM_INSERT_TAKEOVER_H', 'TRIM_LEG_LOAD', 'TRIM_MODELS', 'TRIM_ROOT',
           'TRIM_RUN_B', 'TRIM_RUN_B_ARM_LAG_MM', 'TRIM_RUN_B_BODY_MOTION_MM', 'TRIM_RUN_B_CPUS', 'TRIM_RUN_B_DEPTH', 'TRIM_RUN_B_DRIFT_A_MM', 'TRIM_RUN_B_DRIFT_B_MM_S', 'TRIM_RUN_B_ENTRY', 'TRIM_RUN_B_ENTRY_SHA256', 'TRIM_RUN_B_LATE', 'TRIM_RUN_B_LATE_PICTURE',
           'TRIM_RUN_B_PICTURE_AFTER_S', 'TRIM_RUN_B_SLOTS_S', 'TRIM_RUN_B_STAGE1', 'TRIM_RUN_B_STAGE1_SHA256', 'TRIM_RUN_B_STOP_PICTURE_AFTER_S', 'TRIM_RUN_B_TURN', 'TRIM_RUN_B_TURN_SOURCE', 'TRIM_TRANSFER_TICKS', 'TRIM_WRIST_FIT')
# OUTPUTS: files and folders of the run, never given: a replay must not write there
OUTPUTS = ('TRIM_DEST_LOG', 'TRIM_INSERT_LOG', 'TRIM_ONE_LOG', 'TRIM_PLACE_BEGIN_LOG', 'TRIM_RUNS', 'TRIM_RUN_B_STAND_LOG', 'TRIM_TRANSIT_LOG')
# NOT_PLAYED: read only by the pick, the walk and the engine, or by no module of today
NOT_PLAYED = ('TRIM_ARM_VEL_REF', 'TRIM_CARRY_LOG', 'TRIM_CARRY_QPLAN', 'TRIM_CARRY_REF', 'TRIM_DEST_RAMP_IN_HOLD', 'TRIM_DEST_WINDOW_BAND', 'TRIM_INHAND_DOCK_SELECTION', 'TRIM_INSERT_STAND_S', 'TRIM_INSERT_X', 'TRIM_INSERT_Y', 'TRIM_LEFT_FOLD',
              'TRIM_LEFT_FOLD_THUMB1', 'TRIM_LEFT_HOME', 'TRIM_MOVE_TIMEOUT', 'TRIM_ONE_CONTROLLER', 'TRIM_ONE_NEW', 'TRIM_PART_MONITOR', 'TRIM_PLACE_LEFT_HOLD', 'TRIM_PLACE_MEASURED_FINGERS', 'TRIM_PLACE_REESTIMATE', 'TRIM_RELOOK', 'TRIM_STAND_HEADING_HOLD',
              'TRIM_STOP_REPLAN', 'TRIM_TICK_LOG', 'TRIM_TRANSFER_PLACE', 'TRIM_TRANSIT_CONTINUE', 'TRIM_TRANSIT_NOBACK', 'TRIM_TRANSIT_NOBACK_FLOOR', 'TRIM_TRANSIT_NOBACK_LEAD', 'TRIM_TRANSIT_NOBACK_S', 'TRIM_TRANSIT_RACK_FRAME',
              'TRIM_TRANSIT_RANGE_HOLD', 'TRIM_TRANSIT_REST_AIM', 'TRIM_TRANSIT_RH_INWARD', 'TRIM_TRANSIT_RH_R0', 'TRIM_TRANSIT_SPEEDS', 'TRIM_TRANSIT_STAND_HEAD0', 'TRIM_TRANSIT_STAND_HEAD_DEG', 'TRIM_TRANSIT_STOP_FLOOR', 'TRIM_TRANSIT_STOP_SHIFT',
              'TRIM_TRANSIT_STOP_YAW', 'TRIM_TRANSIT_TEST', 'TRIM_TRANSIT_TRIM', 'TRIM_TRANSIT_TRIM_HI', 'TRIM_TRANSIT_TRIM_LO', 'TRIM_TRANSIT_TRIM_TARGET', 'TRIM_TRUTH_PHASES')
KNOWN = frozenset(TAKEN + tuple(ARGUMENTS) + ITS_OWN + OUTPUTS + NOT_PLAYED)


# Places of the log of a run B that the log of a run up to r2 does not have, each with the names of its setting. A log without the place says nothing about the setting
LATER = dict(drift_rule=('TRIM_RUN_B_DRIFT_A_MM', 'TRIM_RUN_B_DRIFT_B_MM_S', 'TRIM_RUN_B_BODY_MOTION_MM', 'TRIM_RUN_B_ARM_LAG_MM'), part_limit_mm=('TRIM_RUN_B_MOVED_PART_MM',), rack_check=('TRIM_RUN_B_RACK_CHECK',), goal_choice=('TRIM_RUN_B_GOAL_BODY', 'TRIM_RUN_B_STOP_LIFT_MM'),
             waist_law=('TRIM_WAIST_LAW',), rest_rules=('TRIM_RUN_B_REST_HEIGHT', 'TRIM_RUN_B_REST_STILL'), cap_s=('TRIM_RUN_B_CAP_S',))


def other_than_logged(run, had, keep, args):
    """'' when the settings that the replay gets are those that the log of the run names; otherwise the differences by name. had: the settings file; keep, args: environment and arguments that the replay gets from it, without those of the caller. The same comparison as between a
    start and its registration (run_b_live.settings_of, logged). Not compared: late results, leg load and processors, which the replay has of its own. A setting that the file does not name counts as not named (off, or the old value that the log of such a run does not name either).
    A log up to r2 lacks the places LATER: such a setting cannot be compared, but then the file must not name it."""
    from . import run_b_live as RL
    f = Path(run) / 'insert_log.json'
    try: live = json.loads(f.read_text())['run_b']; silent = [k for k in LATER if k not in live]
    except (OSError, ValueError, KeyError, TypeError) as e: return 'no log of run B in %s/%s (%s): nothing to compare the settings with' % (Path(run).name, f.name, type(e).__name__)
    strange = [n for k in silent for n in LATER[k] if n in had]
    if strange: return '%s in the settings file, not in the log of the run' % ', '.join(strange)
    env = dict(keep, **settings(arguments().parse_args([*args, '--recorded'])))
    try:
        ran = RL.settings_of({k: env[k] for k in RL.REGISTERED if k in env and (k in had or any(k in LATER[x] for x in silent))})
        named = RL.logged(dict({k: v for k, v in dict(drift_rule=ran['drift'], part_limit_mm=ran['part_limit_mm'], rack_check=dict(setting=ran['rack_check']), goal_choice=ran['goal_choice'], waist_law=ran['waist_law'], rest_rules=ran['rest_rules'], cap_s=ran['cap_s']).items() if k in silent}, **live))
    except (ValueError, KeyError, TypeError) as e: return '%s: %s' % (type(e).__name__, e)
    return '; '.join('%s: settings file %s, log of the run %s' % (k, ran[k], named[k]) for k in named if k not in ('late', 'leg_load', 'processors') and named[k] != ran[k])


def old_note(a):
    """What the result of every replay says about settings that the run did not name; as_started gives the names."""
    return dict(dict(old_values='not named by the run, the old values were put in: ' + a.old_values.replace(',', ', ')) if a.old_values else {}, **(dict(settings_of='another start: this run has no run B of its own') if a.other_start else {}))


def recorded_note(a):
    """What the result of a replay of a recorded run says about itself. The grip watch is made by the carry, so a replay goes on where the watch ended the run."""
    from .grip_watch import SWITCH
    return dict(leg1_as_run=a.leg1_as_run, old_joints=list(a.old_joints), **(dict(grip_watch='on in the run, none in this replay: a loss of the part that ended the run is not seen here') if os.environ.get(SWITCH) == '1' else {}))


def start_position(run):
    """x and y [m], as text: the walk's own estimate at the gate, start value of the rest fit. From the record of the run, the one line of its printed output (RUN.stdout) that names it. There is no default: with the value of another walk the rest fit of the replay refuses (runs f1 and f2 with the value of seed 25), or could give another place."""
    f = str(run).rstrip('/') + '.stdout'; lines = [x for x in open(f) if x.startswith('run B rest: gate open at ')] if os.path.exists(f) else []      # no other line of the output is looked at
    have = [m.groups() for m in (re.search(r'; odometry_xy \[(-?\d+\.\d+), (-?\d+\.\d+)\]', x) for x in lines) if m]
    if len(have) != 1 or len(lines) != 1: raise ValueError('the record names no own position of the walk at the gate, or more than one (%d in %s): no replay without it' % (len(have), os.path.basename(f)))
    return have[0]


def as_started(run, settings, folder, design, *more, stand_only=False, drift=('2', '2', ';'.join([','.join(['1e-9'] * 3)] * 2), ','.join(['1e-9'] * 3))):
    """For tests: one replay in a process of its own, results r0.json, r1.json, ... in folder, with files and settings of a start of run B (settings: its environment, NUL separated). drift: a, b, body motion and lag of the arm where that start did not
    name them (before r3). design: geometry folder of this run, made before and only read. Every TRIM_ name of the settings is used as the groups above say; one that is in none of them is an error by name, before anything starts, and so is a run with another value where the replay has a fixed one (FIXED), or whose file of entry or stage 1 is another one today, or whose log names other settings than this file (other_than_logged). Old values that are put in for a name that the run did not have are named in the result (old_values). The start position of the rest fit comes from the record of the run (start_position). Only the settings of the run count, not the environment of the caller. more: arguments of the caller, not compared with the log. stand_only: the caller says that this run has no run B of its own (a dry run up to the stand) and that the settings file is that of another start; refused with --recorded and when the log holds a run B, named in the result. Returns (exit code, result file as dict or None, path of the result file, text of the process)."""
    import subprocess
    n = len(list(Path(folder).glob('r*.json')))
    env = dict(x.split('=', 1) for x in Path(settings).read_text().split('\0') if '=' in x); strange = sorted(k for k in env if k.startswith('TRIM_') and k not in KNOWN)
    if strange: raise ValueError('settings of the run: the replay does not know what to do with %s (groups TAKEN to NOT_PLAYED in run_b_replay.py)' % ', '.join(strange))
    other = ['%s: run %s, replay %s' % (k, env.get(k), v) for k, v in FIXED.items() if env.get(k) != v] + ['%s: run %s, file today %s' % (k, env[k + '_SHA256'], sha(env[k])) for k in ('TRIM_RUN_B_ENTRY', 'TRIM_RUN_B_STAGE1') if k + '_SHA256' in env and env[k + '_SHA256'] != sha(env[k])]
    if env.get('PART_KG', PART_KG) != PART_KG: other.append('PART_KG: run %s, replay %s' % (env['PART_KG'], PART_KG))
    if other: raise ValueError('settings of the run that a replay does not follow: ' + '; '.join(other))
    out = str(Path(folder) / ('r%d.json' % n)); given = [env.get(k) or v for k, v in zip(LATER['drift_rule'], drift)]; old = [k for k in (*LATER['drift_rule'], *UP_TO_F1) if not env.get(k)]
    keep = {k: env[k] for k in ('PATH', 'HOME', 'TRIM_ROOT', 'TRIM_MODELS', 'MUJOCO_GL', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'NUMPY_MADVISE_HUGEPAGE', 'LD_LIBRARY_PATH') + TAKEN if k in env}
    args = [str(run), out, '--design', str(design), *(['--template', env['TRIM_INSERT_CONSTANT_TEMPLATE']] if env.get('TRIM_INSERT_CONSTANT_TEMPLATE') else []), '--stage1', env['TRIM_RUN_B_STAGE1'],
                        '--entry', env['TRIM_RUN_B_ENTRY'], '--odometry', *start_position(run), '--picture-after', env['TRIM_RUN_B_PICTURE_AFTER_S'], '--stop-picture-after', env['TRIM_RUN_B_STOP_PICTURE_AFTER_S'], '--late', 'mark', *['--%s=%s' % (k[11:].lower().replace('_', '-'), env.get(k) or v) for k, v in UP_TO_F1.items()], *(['--old-values=' + ','.join(old)] if old else []),
                        '--drift-a', given[0], '--drift-b', given[1], '--body-motion', given[2], '--arm-lag', given[3], *['%s=%s' % (a, env[k]) for k, a in ARGUMENTS.items() if k in env]]
    if stand_only:
        if '--recorded' in more or 'run_b' in json.loads((Path(run) / 'insert_log.json').read_text()): raise ValueError('stand_only is for a run without a run B of its own, and not with --recorded')
        args.append('--other-start')
    other = '' if stand_only else other_than_logged(run, env, keep, args)
    if other: raise ValueError('settings file and log of the run do not belong together: ' + other)
    r = subprocess.run(['taskset', '-c', env['TRIM_RUN_B_CPUS'], sys.executable, '-B', '-W', 'ignore', '-m', 'trimstack.run_b_replay', *args, *more], capture_output=True, text=True, cwd=str(Path(__file__).resolve().parents[1]), env=dict(keep, TMPDIR=str(folder)))
    return r.returncode, json.load(open(out)) if os.path.exists(out) else None, out, r.stdout + r.stderr


def recorded_picture(run, t, joints, asked):
    """The wrist picture that the recorded run received at this tick, or None. In a run the engine delivers it two ticks after the request (r2: asked 46.912 s, picture 46.914 s), so the recorded mode
    waits for that tick; the other modes deliver one tick after the request. The joints of a later picture must be those of the tick."""
    for f in [Path(run) / 'dock_wrist.npz'] + sorted(Path(run).glob('run_b_wrist_*.npz')):
        with np.load(f) as z:
            if abs(float(z['frame_s']) - t) < 5e-4:
                if f.name != 'dock_wrist.npz' and not np.array_equal(z['joints'], joints):      # the file of the walk picture names no joints
                    raise ValueError('%s: joints of the picture and of the tick differ' % f.name)
                return z['depth'].copy()
    if t - asked > 0.0045:
        raise ValueError('the recorded run has no wrist picture for the request of %.3f s: this replay asks at another time than the run did' % asked)
    return None


def joints_of_the_plan(live, leg1_as_run, old_joints):
    """--leg1-as-run and --old-joints: the corrections of these legs get the joints of the plan. Only as run: the result names the joints of the picture again, because in the record the robot followed this path."""
    plan_, correct_, kept = live.p['plan'], live.p['correct'], {}

    def plan(state, W):
        kept.update(state['posture']); return plan_(state, W)

    def correct(paths, base_shift, W, t_image, leg=1, q_now=None, t_start=None, posture=None):
        if leg not in old_joints and not (leg == 1 and leg1_as_run):
            return correct_(paths, base_shift, W, t_image, leg=leg, q_now=q_now, t_start=t_start, posture=posture)
        now = posture['joints']; old = dict(kept) if leg == 1 else dict(kept, waist_roll_joint=now['waist_roll_joint'])
        r = correct_(paths, base_shift, W, t_image, leg=leg, q_now=q_now, t_start=t_start, posture=dict(posture, joints=old))
        if leg not in old_joints:
            r['path'] = dict(r['path'], posture=dict(now), lean_rows=np.full(len(r['path']['q']), now['waist_roll_joint']))
        return r
    live.p.update(plan=plan, correct=correct)


def first_part_pose(root, slot, calibration, grip, depth, joints, t_picture):
    """The first part pose as in a run: parts built, then one call. Returns (computing time in s, '' or the reason of a refusal)."""
    from . import run_b_assembly as RA, wrist_fit
    from .policy import cad_path
    dock, _ = RA.wrist_parts(wrist_fit.WristFit(root, cad_path(root, slot), calibration, grip), [])
    c0 = used(); t0 = time.perf_counter()
    try:
        dock(depth, joints, t_picture); why = ''
    except Exception as e:
        why = '%s: %s' % (type(e).__name__, e)
    s, c1 = time.perf_counter() - t0, used(); return s, why, c1[0] - c0[0], c1[1] - c0[1]


def hold_law(root, arm=None):
    """The balance law of the take-over, as the carry builds it: function of joints, attitude, pelvis position and part pose."""
    from . import arm_fk, armhold_law as AH, motion
    from .insert_cont import PATH_JOINTS
    m = (arm or motion._Arm(root)).m; kg, com = arm_fk.part_scene_json(str(root)); wid = m.body('right_wrist_yaw_link').id; at = [m.joint(n).qposadr[0] - 7 for n in PATH_JOINTS]
    return lambda j, i, p, W: AH.build_hold_law(m, np.tile(np.asarray(j, float)[at], (2, 1)), PATH_JOINTS, j, i, p, wid, kg, W, com, split_prep=True, ki_att=0.0)


def first_hold_law(root, *args):
    build = hold_law(Path(root)); c0 = used(); t0 = time.perf_counter(); build(*args)
    s, c1 = time.perf_counter() - t0, used(); return s, '', c1[0] - c0[0], c1[1] - c0[1]


def first_rest_fit(root, *args):
    from .rest_feet import transit_rest_fit
    c0 = used(); t0 = time.perf_counter(); r = transit_rest_fit(*args, Path(root), flag_yaw=True)
    s, c1 = time.perf_counter() - t0, used(); return s, ('' if r is not None else 'no fit'), c1[0] - c0[0], c1[1] - c0[1]


def in_new_process(fn, *args):
    from concurrent.futures import ProcessPoolExecutor
    from multiprocessing import get_context
    with ProcessPoolExecutor(1, mp_context=get_context('spawn')) as pool:
        return pool.submit(fn, *args).result()


def used():
    """User and system time of this process so far (s)."""
    r = resource.getrusage(resource.RUSAGE_SELF); return r.ru_utime, r.ru_stime


def forked(fn, args, kw, limit_s=120.):
    """One call in a new process that starts from exactly the present state of this one (fork). Returns (real time in s, '' or the reason of a refusal, user time in s, system time in s)."""
    r, w = os.pipe(); sys.stdout.flush(); sys.stderr.flush(); pid = os.fork()
    if pid == 0:
        try:
            t0, c0 = time.perf_counter(), used(); why = ''
            try:
                fn(*args, **kw)
            except Exception as e:
                why = '%s: %s' % (type(e).__name__, e)
            t1, c1 = time.perf_counter(), used(); os.write(w, json.dumps([t1 - t0, why[:300], c1[0] - c0[0], c1[1] - c0[1]]).encode())
        finally:
            os._exit(0)
    os.close(w); text, why = b'', 'the process ended without an answer'
    try:
        while True:
            if not select.select([r], [], [], limit_s)[0]:
                os.kill(pid, signal.SIGKILL); text, why = b'', 'no answer after %.0f s' % limit_s; break
            part = os.read(r, 65536)
            if not part:
                break
            text += part
    finally:
        os.close(r); os.waitpid(pid, 0)
    return tuple(json.loads(text)) if text else (float('nan'), why, float('nan'), float('nan'))


def measure(name, slot, fn, args, kw, n, rng):
    """n calls, each in a new process, with the load (1 min average) and the free memory before and after each one. kw None: fn starts its own new process and returns (time, reason) itself.
    user_s, system_s: the program itself and the system in its name (memory above all); real time beyond both is waiting for a processor. slot None: no slot of its own. Refused calls do not enter the times, and a case with a refused call does not fit."""
    from scipy.spatial.transform import Rotation as Rot
    from .run_b_live import free_gb
    wall, no, load, mem, own = [], [], [], [], []
    for _ in range(n):
        x = list(args)
        if name.startswith('correction'):                              # another part pose each time
            W = np.array(args[2], float); W[:3, 3] += rng.uniform(-1e-3, 1e-3, 3)
            W[:3, :3] = Rot.from_rotvec(np.radians(rng.uniform(-.3, .3, 3))).as_matrix() @ W[:3, :3]; x[2] = W
        before = os.getloadavg()[0], free_gb(); s, why, *c = fn(*x) if kw is None else forked(fn, x, kw); load.append([before[0], os.getloadavg()[0]]); mem.append([before[1], free_gb()])
        (no if why else wall).append(why[:120] if why else s); own += [] if why or not c else [c]
    p95 = float(np.percentile(wall, 95)) if wall else float('nan'); need = max(1.3 * p95, 1.05 * max(wall)) if wall else p95      # the rule for every slot (registration)
    r = dict(slot_s=slot, calls=n, refused=len(no), reasons=sorted(set(no))[:5], median_s=float(np.median(wall)) if wall else p95, p95_s=p95, max_s=max(wall) if wall else p95, p95_x_1_3_s=1.3 * p95, slot_needed_s=need,
             fits=None if slot is None and not no else bool(not no and need <= slot) if slot is not None else False, wall_s=wall, user_s=[c[0] for c in own], system_s=[c[1] for c in own],
             load_before_after=load, load_max=max(max(v) for v in load), free_gb_before_after=mem, free_gb_min=min(min(v) for v in mem))
    print('%-58s slot %s  median %.3f  p95 %.3f  largest %.3f  slot needed %.3f  %s  refused %d of %d  load %.1f to %.1f  free memory %.1f GB or more%s' % (
        name, 'none' if slot is None else '%.1f' % slot, r['median_s'], p95, r['max_s'], need, {True: 'fits', False: 'DOES NOT FIT', None: 'no slot'}[r['fits']], len(no), n, min(min(v) for v in load), r['load_max'], r['free_gb_min'], '  user %.2f, system %.2f (largest %.2f)' % (np.median(r['user_s']), np.median(r['system_s']), max(r['system_s'])) if own else ''), flush=True)
    return r


def measured_jobs(job, n, table, rng, instead):
    """The slot calculation of the live module, with n(name) measured calls directly before the first call of each name: same state of the program as at the first call of a run.
    instead: name -> (fn, args, kw) for calculations that this replay answers from a record."""
    class Measured(job):
        def __init__(self, name, t, slot_s, fn, args=(), kw=None, pool=None):
            if name not in table and not name.startswith('rest pose'):       # its time is that of the head pictures, measured below
                f, x, k = instead(name) or (fn, args, kw or {}); table[name] = measure(name, slot_s, f, x, k, n(name), rng)
            super().__init__(name, t, slot_s, fn, args, kw, pool)
    return Measured


def same_window(a):
    """The window of the rest fit (TRIM_REST_EDGE_WINDOW) is that of the run, as its log names it, never that of the shell that starts the replay, with the recorded pictures as well as without: ValueError by name when this program has read another one.
    Not asked for the stand of a run without a run B (nothing names a window there; the result does) and not with --other-start (the settings are those of another start)."""
    from . import run_b_live as RL
    with open(os.path.join(a.run, 'insert_log.json')) as f: live = json.load(f).get('run_b')
    if a.other_start or (live is None and not a.recorded): return
    if not isinstance(live, dict) or 'error' in live: raise ValueError('%s: insert_log.json of the run has no usable record of run B: %s' % (RL.EDGE_WINDOW, live['error'] if isinstance(live, dict) else live))
    was = RL.edge_window_logged(live)
    if was != RL.rest_pose.EDGE_WINDOW: raise ValueError('%s: %s in the log of the run, this program has %s' % (RL.EDGE_WINDOW, was, RL.rest_pose.EDGE_WINDOW))


def replay(a):
    same_window(a)                            # first, before anything is loaded
    from . import arm_fk, armhold_law as AH, insert_arm as IA, insert_cont as IC, motion, run_b_assembly as RA, run_b_live as RL, standhold as SH
    from .foot_flat import FootFlat
    from .inhand_calibration import load_calibration
    from .rest_feet import carry_to_full, transit_rest_fit
    from .insert_cont import PATH_JOINTS
    from .sensor_contract import design_tree, public_job
    from .unloaded import sonic
    load = lambda f, keys: (lambda z: {k: z[k] for k in keys})(np.load(f, allow_pickle=False))      # arrays once, not at every tick
    D = load(a.run + '/insert_inputs.npz', ('t', 'joints', 'rates', 'gyro', 'attitude', 'leg_done', 'W', 'W_src_label', 'prev_legs', 'prev_arm'))
    sensors, N, T = load(a.run + '/bus.npz', ('sensors',))['sensors'], len(D['t']), D['t'][:, 0]
    design = Path(a.design or a.out.replace('.json', '_design'))
    if not a.design:
        design_tree(a.run + '/wrist_root', design, all_racks=True)      # the folder that the policy gets in the engine: camera, no placements
    elif (design / 'approach.xml').read_bytes() != Path(a.run, 'wrist_root', 'approach.xml').read_bytes():
        raise ValueError('--design is not the folder of this run')
    arm = motion._Arm(design); m = arm.m; leg_ids = np.array([int(m.actuator(n).id) for n in sonic.NAMES[:12]]); kp, kd, lim = IC.arm_gains(m, arm)
    fk = arm_fk.build_arm_model_from_design(str(design)); kg, com = arm_fk.part_scene_json(str(design)); wid = m.body('right_wrist_yaw_link').id
    module = IA.ArmInsertion(None, fk, kg, com, retarget_fn=None, planned=True, part_geom_model=fk)
    order, lib = public_job(json.load(open(a.run + '/order.json'))['order'], json.load(open(a.run + '/library.json')))      # the grips as the policy process gets them
    W_log = library_pose(D['W'], D['W_src_label']); grip = lambda c: np.linalg.inv(np.array(c['T_part_hand'], float))
    cand = min(lib['candidates'], key=lambda c: np.abs(grip(c) - W_log).max())
    if np.abs(grip(cand) - W_log).max() > 1e-6:
        raise ValueError('the grip of the recorded run is not in its library')
    soles = FootFlat(m)
    own = lambda t, joints, imu: (grip(cand),) + tuple(IC.own_pelvis(soles, joints, imu))

    def no_truth(*x):
        raise AssertionError('truth read')
    h_args, build_h = [], hold_law(design, arm)

    def h_build(*x):
        h_args.append(x); return build_h(*x)
    path_sha, path_provider = path_of(a.template)
    insert = dict(module=module, arm_delay_s=2.0, cap_s=60.0, seated_hold_s=3.0, path_sha=path_sha, path_provider=path_provider, require_retarget=False,
                  correction='run B', state_mode='own', truth=no_truth, state=own, state_src=lambda: 'own: replay',
                  law_build=lambda j, i, p, W: AH.build_hold_law(m, module.q, PATH_JOINTS, j, i, p, wid, kg, W, com),
                  h_build=h_build)
    rules = RL.start_rules(os.environ, OLD_KINDS)
    cont = IC.Continuation(None, m, leg_ids, lambda t, j, i: SH.BalanceHold(m, 'right_wrist_yaw_link', kg, leg_ids, None, request_t=float(t), controller='lqr'), (kp, kd), lim, IC.leg_limits(m, leg_ids),
                           IC.feet_fn(m), hold_s=rules['run_s'], log_file=None, move=None, insert=insert)
    calibration = {k: v for k, v in load_calibration(a.run + '/inhand_calibration.json').items() if k in ('X', 'cov')}      # engine.py gives the policy these two only
    env = dict(os.environ); os.environ['TRIM_RUN_B_DEPTH'] = 'half'      # the record holds half-size head pictures only; the start rules see the live setting
    live = RA.start(cont, m, design, order['source'], dict(calibration=calibration), cand, (kp, kd), lim, env=env, check_a=False, turn_kinds=OLD_KINDS)
    if live is None:
        raise SystemExit('REFUSED AT START: %s' % cont.reason)
    real_fit, pics = live.p['picture_fit'], None
    if a.recorded:
        if a.choices:
            of_run = json.load(open(a.choices)).get('run_b', {}).get('leg_times'); ask_again = live.p['correct']
            if of_run is None: raise SystemExit('--choices: %s has no record of the times of the legs (leg_times): the run is older than this record' % a.choices)
            ask_again.as_run(of_run)
        joints_of_the_plan(live, a.leg1_as_run, a.old_joints)
    elif a.render is None:
        W_later = np.array(np.load(a.later_W, allow_pickle=True)['W_stage2'], float); live.p['picture_fit'] = lambda depth, joints, last, t: W_later.copy()
    else:                                                                 # the later pictures are rendered and go through the real fit
        from .run_b_pictures import Pictures
        pics = Pictures(a.run, a.render, a.slip, a.without_part); live.p['dock_fit'] = pics.watched(live.p['dock_fit'], 'first'); live.p['picture_fit'] = pics.watched(real_fit, 'later')
    table, rng = {}, np.random.default_rng(a.seed); calls = lambda name: a.timing if name in CLOSE else a.timing_rest or a.timing
    frames, dock = {int(f.stem): f for f in (Path(a.run) / 'carry').glob('*.npz')}, dict(np.load(a.run + '/dock_wrist.npz'))
    at = int(np.argmin(np.abs(T - float(dock['frame_s'])))); later = (dock['depth'], D['joints'][at].copy(), None, float(dock['frame_s']))
    if a.timing:                                                          # later pictures: with --later-W the real fit on the recorded picture of the walk's end, otherwise the calculation itself (--recorded: pictures at the waiting point and at the stop)
        RL.SlotJob = measured_jobs(RL.SlotJob, calls, table, rng, lambda name: (real_fit, later[:2] + (live.jobs[0].value,) + later[3:], {}) if a.later_W and name.startswith('wrist estimate, ') else None)
    legs_before, arm_before, ask, rows, base, steps, ticks = None, None, False, [], None, [], []
    start = T[np.where(D['leg_done'][:, 0] <= .5)[0][-1]] - 0.4;      # just before the end of the LAST leg
    k = int(round((start - T[0]) * 1000)); wall = time.perf_counter()
    while True:
        if a.recorded and k >= N:
            reason = 'end of the record'; break
        i = min(k, N - 1); t = round(float(T[0]) + k * 1e-3, 6); tick = int(round(t * 1000)); standin = not a.recorded and (live.track is not None or k >= N)
        if standin and base is None:
            base = i                                                  # the body stands still from here on
        i = i if base is None else base
        j, r = (D['joints'][i].copy(), D['rates'][i].copy()) if a.recorded else fed(D['joints'][i], D['rates'][i], live, t)
        if legs_before is None or base is None:
            legs_before, arm_before = D['prev_legs'][i].copy(), D['prev_arm'][i].copy()
        depth = np.load(frames[tick])['depth'] if base is None and tick in frames else None
        feed = dict(t=t, gyro=D['gyro'][i].copy(), accel=sensors[min(tick, len(sensors) - 1)][89:92].copy(), rates=r.copy(), joints=j.copy(), imu=D['attitude'][i].copy(), odometry_xy=list(a.odometry),
                    depth=depth, depth_t=None if depth is None else t, depth_joints=None if depth is None else j.copy())
        if ask:
            shot = recorded_picture(a.run, t, j, asked) if a.recorded else dock['depth'].copy() if pics is None else pics.picture(dock['depth'], float(T[i]), j)
            if shot is not None:
                feed.update(wrist_depth=shot, wrist_t=t, wrist_joints=j.copy()); ask = False
        cont.sensor_feed = feed
        clock = time.perf_counter(); n_jobs, n_fits = len(live.jobs), len(live.rest_fits)
        legs, tau, reason = cont.update(t, j, r, D['gyro'][i].copy(), D['attitude'][i].copy(), bool(D['leg_done'][i, 0] > .5), legs_before.copy(), arm_before.copy())
        clock = time.perf_counter() - clock; inside = sum(q.rec['wall_s'] or 0. for q in live.jobs[n_jobs:] if q is not live.rest_job) + sum(x[1] for x in live.rest_fits[n_fits:]) + (cont.h_build_wall if abs(cont.h_built_at - t) < 5e-4 else 0.)
        ticks.append((t, clock - inside, live.conn.state))                # what the control tick calculates itself, without a slot of its own
        if getattr(cont, 'wrist_request', False):
            cont.wrist_request = False; ask, asked = True, t
        if legs is not None and live.track is not None:
            legs_before = legs.copy()
        if tau is not None:
            steps.append((round(t, 3), float(np.abs(tau - arm_before).max()))); arm_before = tau.copy()
        if legs is not None:
            rows.append(np.r_[t, legs, np.full(8, np.nan) if tau is None else tau, np.full(8, np.nan) if live.track is None else live.track.q])
        k += 1
        if reason or t > 160.:
            break
    s = live.summary(); s.update({} if not live.p.get('moved_rule') else dict(moved_in_the_hand=live.say_moved())); print('END %.3f s: %s (real time %.0f s)' % (t, reason, time.perf_counter() - wall)); [print('  ', e) for e in s['events']]
    for q in s['jobs']:
        print('   %-28s start %.3f  slot %.1f  computing time %.3f  %s' % (q['name'], q['t_start'], q['slot_s'], q['wall_s'], q['outcome']))
    s.update(old_note(a))
    if a.recorded: s['recorded'] = dict(recorded_note(a), **({} if not a.choices else dict(choices=a.choices, choices_sha256=sha(a.choices), choices_not_taken=ask_again.not_taken()))); print('recorded run to its end: %s' % s['recorded'])
    if pics is not None: s['rendered'] = dict(check=pics.check, errors=pics.errors, slip=list(a.slip), without_part=a.without_part, seed=a.render); print('rendered pictures: %s' % s['rendered'])
    own = np.array([x[1] for x in ticks]); worst = [ticks[int(k)] for k in np.argsort(own)[::-1][:12]]
    print('control tick, average per state of the flow: %s; all %d ticks %.2f ms' % (', '.join('%s %.2f ms (%d)' % (w, 1e3 * np.mean([x[1] for x in ticks if x[2] == w]), sum(x[2] == w for x in ticks)) for w in dict.fromkeys(x[2] for x in ticks)), len(ticks), 1e3 * own.mean()))
    print('control tick, own calculations (no slot): median %.2f ms, 99 %% below %.2f ms; longest: %s' % (1e3 * np.median(own), 1e3 * np.percentile(own, 99), ', '.join('%.0f ms at %.3f s (%s)' % (1e3 * x[1], x[0], x[2]) for x in worst)))
    for q, d in zip(s['jobs'], RL.timetable(s['jobs'], s['rest_fits'], s['takeover_law'])[0]):
        print('   one processor: %-45s start %.3f  slot until %.3f  done %.3f' % (q['name'], q['t_start'], q['t_start'] + q['slot_s'], q['t_start'] + d))
    print('   head pictures: %d fits from %.3f to %.3f s, together %.3f s; take-over law %s' % (len(s['rest_fits']), s['rest_fits'][0][0], s['rest_fits'][-1][0], sum(x[1] for x in s['rest_fits']), s['takeover_law']))
    np.savez(a.out.replace('.json', '.npz'), rows=np.array(rows)); first = steps[:int(1000 * RL.GAP_BLEND_S)]
    if first: print('largest step of the arm torque from tick to tick: %.4f Nm at the hand-over, %.4f Nm in the %.1f s after it' % (first[0][1], max(x[1] for x in first[1:]), RL.GAP_BLEND_S))
    peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1048576.      # the whole chain in one process, as in the policy process of a run
    print('largest memory of this process so far %.2f GB' % peak); json.dump(dict(reason=reason, summary=s, peak_gb=peak), open(a.out, 'w'), indent=1, default=float)
    if a.timing:
        last = max(t for t in frames if t <= int(round(1000 * T[-1]))); i = int(np.argmin(np.abs(T - last / 1000.))); head = carry_to_full(np.load(frames[last])['depth'])      # the fit takes every second pixel of the full picture
        for case in (('first part pose, new interpreter', RL.DOCK_SLOT_S, in_new_process, (first_part_pose, str(design), order['source'], calibration, grip(cand)) + later[:2] + later[3:], None),
                     ('balance law of the take-over, new interpreter', IC.H_BUILD_S, in_new_process, (first_hold_law, str(design)) + tuple(h_args[-1]), None),
                     ('rest fit, first head picture, new interpreter', None, in_new_process, (first_rest_fit, str(design), head, D['joints'][i].copy(), D['attitude'][i].copy(), -a.odometry[0]), None),
                     ('rest fit of a further head picture', RL.REST_SLOT_S, transit_rest_fit, (head, D['joints'][i].copy(), D['attitude'][i].copy(), -a.odometry[0], design), dict(flag_yaw=True))):
            table[case[0]] = measure(*case, calls(case[0]), rng)
        missing = [n for n in CHAIN + (('wrist estimate, late picture',) if live.p.get('late_picture') else ()) if n not in table]
        if missing:
            print('TABLE NOT COMPLETE, the chain stopped before: ' + ', '.join(missing))
        top, low, cpus = min(r['load_max'] for r in table.values()), max(r['free_gb_min'] for r in table.values()), sorted(os.sched_getaffinity(0))
        print('every calculation was measured up to load %.2f and down to %.2f GB of free memory; threads %s, nice %d, processors %s, NUMPY_MADVISE_HUGEPAGE=%s' % (top, low, os.environ.get('OMP_NUM_THREADS'), os.nice(0), cpus, os.environ.get('NUMPY_MADVISE_HUGEPAGE')))
        json.dump(dict(jobs=table, load_limit=top, memory_limit_gb=low, numpy_huge_pages=os.environ.get('NUMPY_MADVISE_HUGEPAGE'), nice=os.nice(0), processors=cpus, threads=os.environ.get('OMP_NUM_THREADS'), missing=missing), open(a.out.replace('.json', '_timing.json'), 'w'), indent=1)
    if a.choices and ask_again.not_taken():
        print('ERROR: %d recorded corrections were not asked for in this replay' % ask_again.not_taken()); return 'choices not taken'
    return s['state']


def arguments():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0]); p.add_argument('run'); p.add_argument('out')
    for n in ('--stage1', '--entry'):
        p.add_argument(n, required=True, type=os.path.abspath)
    p.add_argument('--template', type=os.path.abspath, help='path file of a run B from before it took none (old runs only)')
    how = p.add_mutually_exclusive_group(required=True); how.add_argument('--later-W', type=os.path.abspath); how.add_argument('--render', type=int, metavar='SEED', help='later pictures rendered from the recorded scene, with the real fit; seed of their noise')
    p.add_argument('--design', help='design folder that an earlier replay of the same run has written (not made again: 53 MB)')
    how.add_argument('--recorded', action='store_true', help='record of a run B with arm movement: joints, attitude, torques and pictures from the record until its end')
    p.add_argument('--goal-body', default='0', choices=('0', '1'), help='body motion and lag of the arm count in the choice of the goal too'); p.add_argument('--stop-lift', default='0', help='mm, goal of the 0.20 m stop higher')
    p.add_argument('--rest-height', default='fixed', choices=('fixed', 'legs'), help='height of the pelvis in the rest record'); p.add_argument('--rest-still', default='0', choices=('0', '1'), help='rest record only from pictures of a standing robot')
    p.add_argument('--rack-check', default='off', help='setting TRIM_RUN_B_RACK_CHECK: off, log or refuse with its limits')
    p.add_argument('--leg1-as-run', action='store_true', help='with --recorded: leg 1 planned with the joints of the plan, as the program did up to r2')
    p.add_argument('--old-joints', type=int, nargs='+', choices=(1, 2), default=[], metavar='LEG', help='with --recorded: planted fault, this leg is planned with the joints of the plan')
    p.add_argument('--choices', metavar='LOG', type=os.path.abspath, help='with --recorded: insert_log.json of the run; for a longer leg the planner is asked as often as this log says, not by the clock of this computer. A correction that never ended, or was refused after the choice, has no entry in the log: the replay then ends with "no further correction" and not with the reason of the run')
    p.add_argument('--slip', type=float, nargs=6, default=[0.] * 6, metavar=('X', 'Y', 'Z', 'RX', 'RY', 'RZ'), help='with --render: planted slip of the part in the hand after the first picture (mm, deg, wrist axes)')
    p.add_argument('--without-part', action='store_true', help='with --render: planted fault, the part is gone after the first picture')
    for n, what in (('--picture-after', 'waiting time before the first picture (s)'), ('--stop-picture-after', 'shortest waiting time before the picture at the 0.20 m stop (s)')):
        p.add_argument(n, required=True, help=what)
    for n, what in (('--drift-a', 'a of the drift rule (mm)'), ('--drift-b', 'b of the drift rule (mm/s)'), ('--body-motion', 'body motion (mm): "shelf,divider,opposite wall" of leg 1, then ";" and the same of leg 2'), ('--arm-lag', 'lag of the moving arm (mm): "shelf,divider,opposite wall"')):
        p.add_argument(n, required=True, help=what)
    for n, what in (('--turn', 'setting TRIM_RUN_B_TURN; write --turn=VALUE, because the value may begin with a minus sign'), ('--turn-source', 'setting TRIM_RUN_B_TURN_SOURCE'), ('--late-picture', 'setting TRIM_RUN_B_LATE_PICTURE'), ('--slots-s', 'setting TRIM_RUN_B_SLOTS_S')):
        p.add_argument(n, required=True, help=what)
    p.add_argument('--late', default='refuse', choices=('refuse', 'mark')); p.add_argument('--timing', type=int, default=0); p.add_argument('--timing-rest', type=int, default=0); p.add_argument('--seed', type=int, default=20261223, help='of the small changes of the part pose; another one for each block of a measurement')
    p.add_argument('--odometry', type=float, nargs=2, required=True, help='own estimate of the walk at its end (start value of the rest fit)')
    p.add_argument('--other-start', action='store_true', help='only for the result: the run has no run B of its own, the settings are those of another start')
    p.add_argument('--old-values', default='', metavar='NAME[,NAME]', help='only for the result: settings that the run did not name, for which the caller gives the old values')
    return p


def main(argv=None):
    p = arguments(); a = p.parse_args(argv); a.run, a.out = os.path.abspath(a.run), os.path.abspath(a.out)
    if a.render is None and (any(a.slip) or a.without_part):
        p.error('--slip and --without-part need --render')
    if not a.recorded and (a.leg1_as_run or a.old_joints or a.choices):
        p.error('--leg1-as-run, --old-joints and --choices need --recorded')
    if a.choices and a.timing:
        p.error('--choices is not for --timing: the measured corrections are not those of the run')
    if os.path.exists(a.out):
        p.error('%s exists' % a.out)
    if not os.environ.get('TRIM_ROOT'):
        p.error('TRIM_ROOT unset')
    os.environ.pop('TRIM_INSERT_CONSTANT_TEMPLATE', None); os.environ.update(settings(a)); os.environ.pop('TRIM_RUN_B_DEPTH', None)
    return 0 if replay(a) == 'done' else 1


if __name__ == '__main__':
    sys.exit(main())
