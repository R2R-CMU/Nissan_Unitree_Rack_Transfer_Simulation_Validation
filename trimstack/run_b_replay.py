"""OFFLINE replay of the whole run B chain on the recorded sensors of a finished run (TRIM_RUN_B=rest, bus and insert_inputs recorded). No simulation step.

What it shows, and what not: "This shows wiring, time line and planner decisions only. From stage 1 on the replay feeds the commanded arm joints back as
encoders, freezes all other sensors, and uses the recorded part pose of walk 25 instead of both later pictures. It says nothing about rest, drift or picture
quality at the stop." In more detail: the sensors stop changing at the end of the record. When stage 1 begins later than that, the checks at the start
of the arm (joints against row 0, fingers moved) see that last state, too. The recorded part pose (--later-W) is allowed here only, never in a live run.

--timing N measures every calculation of the chain N times, each time in a new process; --timing-rest M: only M times for those that are not in CLOSE. For the calculations in a slot these processes branch off directly before
the first call of this replay, so they start from the same state of the program as in a run. The
part pose of the corrections is moved by up to 1 mm and 0.3 deg per axis. The balance law of the take-over, the first head picture and a second table row of the
first part pose start a new interpreter each time. One process after the other, as in the run. The load and the free memory (MemAvailable) before and after each
one are in the table, because the slots are judged by real time. They hold only up to load_limit and down to memory_limit_gb: the range in which EVERY calculation was measured
(smallest of the largest loads, largest of the smallest free memories). User time and system time stand apart: with numpy's huge memory pages the system time took up to 4 s of a
call, and it changed from call to call; therefore run B needs NUMPY_MADVISE_HUGEPAGE=0, here as in the run. Exit code 0 only when the chain ends in the state 'done'.

python -B -m trimstack.run_b_replay RUN OUT.json --template T.npz --stage1 S.npz --entry E.npz --later-W PATH.npz --odometry X Y [--late mark] [--timing N [--timing-rest M] [--seed K]]"""
import argparse
import hashlib
import json
import os
import resource
import select
import signal
import sys
import time
from pathlib import Path

import numpy as np

CHAIN = ('dock wrist estimate', 'wrist estimate, picture 1', 'wrist estimate, picture 2', 'nominal plan', 'stage 1 row check', 'leg law table of stage 1', 'leg law table of the legs', 'correction, leg 1', 'correction, leg 2')      # calculations with a slot that the run itself has to reach
CLOSE = ('dock wrist estimate', 'wrist estimate, picture 1', 'wrist estimate, picture 2', 'first part pose, new interpreter', 'balance law of the take-over, new interpreter', 'correction, leg 1', 'correction, leg 2')      # little room in the slot: more calls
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


def settings(a):
    """Environment of the live run, as far as the continuation reads it."""
    return dict(NUMPY_MADVISE_HUGEPAGE=os.environ.get('NUMPY_MADVISE_HUGEPAGE', ''), TRIM_RUN_B_CPUS=','.join(str(k) for k in sorted(os.sched_getaffinity(0))), TRIM_INSERT_CONT='insert', TRIM_INSERT_STATE='own', TRIM_INSERT_TAKEOVER_H='1', TRIM_INSERT_KI_ATT='0', TRIM_INSERT_BLEND_S='0.05', TRIM_INSERT_ARM_PATH='constant',
                TRIM_INSERT_CONSTANT_TEMPLATE=a.template, TRIM_INSERT_NO_RETARGET='1', PART_KG='0.135', TRIM_RUN_B='1', TRIM_DEST_FIT_IMU_YAW='1', TRIM_WRIST_FIT='1',
                TRIM_RUN_B_LATE=a.late, TRIM_TRANSFER_TICKS='141000', TRIM_RUN_B_PICTURE_AFTER_S=a.picture_after, TRIM_RUN_B_STOP_PICTURE_AFTER_S=a.stop_picture_after, TRIM_RUN_B_ENTRY=a.entry, TRIM_RUN_B_ENTRY_SHA256=sha(a.entry), TRIM_RUN_B_STAGE1=a.stage1, TRIM_RUN_B_STAGE1_SHA256=sha(a.stage1))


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


def replay(a):
    from . import arm_fk, armhold_law as AH, insert_arm as IA, insert_cont as IC, motion, run_b_assembly as RA, run_b_live as RL, standhold as SH
    from .foot_flat import FootFlat
    from .inhand_calibration import load_calibration
    from .rest_feet import carry_to_full, transit_rest_fit
    from .insert_cont import PATH_JOINTS
    from .sensor_contract import design_tree
    from .unloaded import sonic
    load = lambda f, keys: (lambda z: {k: z[k] for k in keys})(np.load(f, allow_pickle=False))      # arrays once, not at every tick
    D = load(a.run + '/insert_inputs.npz', ('t', 'joints', 'rates', 'gyro', 'attitude', 'leg_done', 'W', 'prev_legs', 'prev_arm'))
    sensors, N, T = load(a.run + '/bus.npz', ('sensors',))['sensors'], len(D['t']), D['t'][:, 0]
    design = Path(a.out.replace('.json', '_design'))
    design_tree(a.run + '/wrist_root', design, all_racks=True)      # the folder that the policy gets in the engine: camera, no placements
    arm = motion._Arm(design); m = arm.m; leg_ids = np.array([int(m.actuator(n).id) for n in sonic.NAMES[:12]]); kp, kd, lim = IC.arm_gains(m, arm)
    fk = arm_fk.build_arm_model_from_design(str(design)); kg, com = arm_fk.part_scene_json(str(design)); wid = m.body('right_wrist_yaw_link').id
    module = IA.ArmInsertion(None, fk, kg, com, retarget_fn=None, planned=True, part_geom_model=fk)
    lib, W_log = json.load(open(a.run + '/library.json')), D['W'][-1].reshape(4, 4); grip = lambda c: np.linalg.inv(np.array(c['T_part_hand'], float))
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
    insert = dict(module=module, arm_delay_s=2.0, cap_s=60.0, seated_hold_s=3.0, path_sha=sha(a.template), path_provider=IA.constant_provider(a.template), require_retarget=False,
                  correction='run B', state_mode='own', truth=no_truth, state=own, state_src=lambda: 'own: replay',
                  law_build=lambda j, i, p, W: AH.build_hold_law(m, module.q, PATH_JOINTS, j, i, p, wid, kg, W, com),
                  h_build=h_build)
    rules = RL.start_rules(os.environ)
    cont = IC.Continuation(None, m, leg_ids, lambda t, j, i: SH.BalanceHold(m, 'right_wrist_yaw_link', kg, leg_ids, None, request_t=float(t), controller='lqr'), (kp, kd), lim, IC.leg_limits(m, leg_ids),
                           IC.feet_fn(m), hold_s=rules['run_s'], log_file=None, move=None, insert=insert)
    env = dict(os.environ); os.environ['TRIM_RUN_B_DEPTH'] = 'half'      # the record holds half-size head pictures only; the start rules see the live setting
    live = RA.start(cont, m, design, 'S15', dict(calibration=load_calibration(a.run + '/inhand_calibration.json')), cand, (kp, kd), lim, env=env)
    if live is None:
        raise SystemExit('REFUSED AT START: %s' % cont.reason)
    real_fit, W_later = live.p['picture_fit'], np.array(np.load(a.later_W, allow_pickle=True)['W_stage2'], float)
    live.p['picture_fit'] = lambda depth, joints, last, t: W_later.copy()
    table, rng = {}, np.random.default_rng(a.seed); calls = lambda name: a.timing if name in CLOSE else a.timing_rest or a.timing
    frames, dock = {int(f.stem): f for f in (Path(a.run) / 'carry').glob('*.npz')}, dict(np.load(a.run + '/dock_wrist.npz'))
    at = int(np.argmin(np.abs(T - float(dock['frame_s'])))); later = (dock['depth'], D['joints'][at].copy(), None, float(dock['frame_s']))
    if a.timing:                                                          # later pictures: the real fit on the recorded picture of the walk's end, the replay itself takes --later-W
        RL.SlotJob = measured_jobs(RL.SlotJob, calls, table, rng, lambda name: (real_fit, later[:2] + (live.jobs[0].value,) + later[3:], {}) if name.startswith('wrist estimate, picture') else None)
    legs_before, arm_before, ask, rows, base, steps, ticks = None, None, False, [], None, [], []
    start = T[np.where(D['leg_done'][:, 0] <= .5)[0][-1]] - 0.4;      # just before the end of the LAST leg
    k = int(round((start - T[0]) * 1000)); wall = time.perf_counter()
    while True:
        i = min(k, N - 1); t = round(float(T[0]) + k * 1e-3, 6); tick = int(round(t * 1000)); standin = live.track is not None or k >= N
        if standin and base is None:
            base = i                                                  # the body stands still from here on
        i = i if base is None else base
        j, r = fed(D['joints'][i], D['rates'][i], live, t)
        if legs_before is None or base is None:
            legs_before, arm_before = D['prev_legs'][i].copy(), D['prev_arm'][i].copy()
        depth = np.load(frames[tick])['depth'] if base is None and tick in frames else None
        feed = dict(t=t, gyro=D['gyro'][i].copy(), accel=sensors[min(tick, len(sensors) - 1)][89:92].copy(), rates=r.copy(), joints=j.copy(), imu=D['attitude'][i].copy(), odometry_xy=list(a.odometry),
                    depth=depth, depth_t=None if depth is None else t, depth_joints=None if depth is None else j.copy())
        if ask:
            feed.update(wrist_depth=dock['depth'].copy(), wrist_t=t, wrist_joints=j.copy()); ask = False
        cont.sensor_feed = feed
        clock = time.perf_counter(); n_jobs, n_fits = len(live.jobs), len(live.rest_fits)
        legs, tau, reason = cont.update(t, j, r, D['gyro'][i].copy(), D['attitude'][i].copy(), bool(D['leg_done'][i, 0] > .5), legs_before.copy(), arm_before.copy())
        clock = time.perf_counter() - clock; inside = sum(q.rec['wall_s'] or 0. for q in live.jobs[n_jobs:] if q is not live.rest_job) + sum(x[1] for x in live.rest_fits[n_fits:]) + (cont.h_build_wall if abs(cont.h_built_at - t) < 5e-4 else 0.)
        ticks.append((t, clock - inside, live.conn.state))                # what the control tick calculates itself, without a slot of its own
        if getattr(cont, 'wrist_request', False):
            cont.wrist_request = False; ask = True
        if legs is not None and live.track is not None:
            legs_before = legs.copy()
        if tau is not None:
            steps.append((round(t, 3), float(np.abs(tau - arm_before).max()))); arm_before = tau.copy()
        if legs is not None:
            rows.append(np.r_[t, legs, np.full(8, np.nan) if tau is None else tau, np.full(8, np.nan) if live.track is None else live.track.q])
        k += 1
        if reason or t > 160.:
            break
    s = live.summary(); print('END %.3f s: %s (real time %.0f s)' % (t, reason, time.perf_counter() - wall)); [print('  ', e) for e in s['events']]
    for q in s['jobs']:
        print('   %-28s start %.3f  slot %.1f  computing time %.3f  %s' % (q['name'], q['t_start'], q['slot_s'], q['wall_s'], q['outcome']))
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
        for case in (('first part pose, new interpreter', RL.DOCK_SLOT_S, in_new_process, (first_part_pose, str(design), 'S15', load_calibration(a.run + '/inhand_calibration.json'), grip(cand)) + later[:2] + later[3:], None),
                     ('balance law of the take-over, new interpreter', IC.H_BUILD_S, in_new_process, (first_hold_law, str(design)) + tuple(h_args[-1]), None),
                     ('rest fit, first head picture, new interpreter', None, in_new_process, (first_rest_fit, str(design), head, D['joints'][i].copy(), D['attitude'][i].copy(), -a.odometry[0]), None),
                     ('rest fit of a further head picture', RL.REST_SLOT_S, transit_rest_fit, (head, D['joints'][i].copy(), D['attitude'][i].copy(), -a.odometry[0], design), dict(flag_yaw=True))):
            table[case[0]] = measure(*case, calls(case[0]), rng)
        missing = [n for n in CHAIN if n not in table]
        if missing:
            print('TABLE NOT COMPLETE, the chain stopped before: ' + ', '.join(missing))
        top, low, cpus = min(r['load_max'] for r in table.values()), max(r['free_gb_min'] for r in table.values()), sorted(os.sched_getaffinity(0))
        print('every calculation was measured up to load %.2f and down to %.2f GB of free memory; threads %s, nice %d, processors %s, NUMPY_MADVISE_HUGEPAGE=%s' % (top, low, os.environ.get('OMP_NUM_THREADS'), os.nice(0), cpus, os.environ.get('NUMPY_MADVISE_HUGEPAGE')))
        json.dump(dict(jobs=table, load_limit=top, memory_limit_gb=low, numpy_huge_pages=os.environ.get('NUMPY_MADVISE_HUGEPAGE'), nice=os.nice(0), processors=cpus, threads=os.environ.get('OMP_NUM_THREADS'), missing=missing), open(a.out.replace('.json', '_timing.json'), 'w'), indent=1)
    return s['state']


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0]); p.add_argument('run'); p.add_argument('out')
    for n in ('--template', '--stage1', '--entry', '--later-W'):
        p.add_argument(n, required=True, type=os.path.abspath)
    for n, what in (('--picture-after', 'waiting time before the first picture (s)'), ('--stop-picture-after', 'shortest waiting time before the picture at the 0.20 m stop (s)')):
        p.add_argument(n, required=True, help=what)
    p.add_argument('--late', default='refuse', choices=('refuse', 'mark')); p.add_argument('--timing', type=int, default=0); p.add_argument('--timing-rest', type=int, default=0); p.add_argument('--seed', type=int, default=20261223, help='of the small changes of the part pose; another one for each block of a measurement')
    p.add_argument('--odometry', type=float, nargs=2, required=True, help='own estimate of the walk at its end (start value of the rest fit)')
    a = p.parse_args(argv); a.run, a.out = os.path.abspath(a.run), os.path.abspath(a.out)
    if os.path.exists(a.out):
        p.error('%s exists' % a.out)
    if not os.environ.get('TRIM_ROOT'):
        p.error('TRIM_ROOT unset')
    os.environ.update(settings(a)); os.environ.pop('TRIM_RUN_B_DEPTH', None)
    return 0 if replay(a) == 'done' else 1


if __name__ == '__main__':
    sys.exit(main())
