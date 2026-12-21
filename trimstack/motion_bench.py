"""Motion bench (development; simulation only; NOTES 34).

The engine's own scene, model and contact options, driven by the engine's own control law: every 1 ms the real
motion.Pick.step gets exact encoders, rates and the controller-style IMU and its 43 torques are applied, as in
engine.simulate. Stroke 1 runs from the nominal dock; stroke 2 and the regrasp from a nominal stance built from the
sequence constants, with the part pulled out by the planned strokes. Plans come from the runtime planner calls with
the part's simulated pose as the estimate. No perception, no recorded run and no seed enters a prediction.
"""
import argparse
import json
import tempfile
from collections import Counter
from pathlib import Path

import numpy as np
import mujoco as mj

from . import engine
from . import shelf_regrasp as S
from .job import ROOT
from . import motion
from .motion import Pick, dock_qpos as stand_qpos
from .policy import dock_qpos, settings_for, cad_path   # policy.dock_qpos is motion.observe_qpos: the engine's start

SLOT = 'S07'
HOLD_S = .65            # controller hold before the stroke-1 plan (the engine registers the head image at 0.65 s)
SETTLE_S = 1.5          # robot and part settle at the nominal stance before a stroke-2 or regrasp plan
STROKE1_MAX_S = 15.
STANCE_MAX_S = 25.
OFFSET_M = .004
YAW_RAD = .01
LOST = ('opposed finger load lost', 'no opposed finger load')
HELD = 'visual lift confirmation required'
INDEX_CLEAR = 0.          # the runs' recorded index clearance
EXCLUDE_PREFIXES = ('dg-', 'ctl-')   # diagnostic and control runs (TRIM_SHELF_DIAG, support gate off)
MAX_EXCLUDED_FRAC = .5
STROKE2_OPEN = 'part2-37-4782-c80'   # the stroke-2 candidate whose open posture the release leaves the hand in at
                                     # observe 3 in the current-code runs (environment state, NOTES 34)
CURRENT_CODE = ('motion.py', 'shelf_regrasp.py', 'policy.py', 'engine.py')
PUBLIC = ('id T_part_hand open close approach_m quality validated '
          'closure_allowance_rad sampled_rack_lower_mm sort_score bench_full cluster').split()


def poses():
    """The 7 part offsets: nominal, x and y +-OFFSET_M, yaw +-YAW_RAD (dx, dy, yaw)."""
    out = [(0., 0., 0.)]
    out += [(s * OFFSET_M, 0., 0.) for s in (-1, 1)] + [(0., s * OFFSET_M, 0.) for s in (-1, 1)]
    out += [(0., 0., s * YAW_RAD) for s in (-1, 1)]
    return out


# Stance states for stroke 2 and the regrasp (base x, base y, base yaw in rad): the median of the dev runs' stance
# estimates (S07 seeds 421-469, 54 stances; environment state, no outcome) and its 10th/90th percentiles in x and in
# yaw, one at a time (NOTES 34, amendment). The constants-only stance (dock range + STEP_BACK_M) lies outside them.
STANCES = ((-.499, 1.174, np.radians(3.6)),
           (-.519, 1.174, np.radians(3.6)), (-.445, 1.174, np.radians(3.6)),
           (-.499, 1.174, np.radians(-.7)), (-.499, 1.174, np.radians(6.5)))


def public(c):
    return {k: c[k] for k in PUBLIC if k in c}


class Sim:
    """One engine model and data for one bench case."""

    def __init__(self, root=ROOT, slot=SLOT):
        self.root, self.slot = Path(root), slot
        self.m = engine.model(engine.scene_for(slot, 'standard', True))
        self.m.opt.impratio = 50.                        # the gate's 'stick' profile, as engine.simulate
        assert self.m.nu == 43 and self.m.opt.timestep == .001
        self.d = mj.MjData(self.m)
        body = self.m.body('part_' + slot)
        self.body = body.id
        self.adr = int(self.m.jnt_qposadr[body.jntadr[0]])
        self.gyro = self.m.sensor('imu-pelvis-angular-velocity').id
        self.t = 0

    def reset(self, q_robot, dx=0., dy=0., yaw=0., pull=0.):
        """Robot at q_robot (50); every part at its stock placement; the target part moved by (dx - pull, dy)
        and turned by yaw about the vertical (the same composition as the engine's seed offsets)."""
        m, d = self.m, self.d
        mj.mj_resetData(m, d)
        d.qpos[:50] = q_robot
        a = self.adr
        d.qpos[a] += dx - pull
        d.qpos[a + 1] += dy
        q = np.empty(4)
        mj.mju_axisAngle2Quat(q, np.array([0., 0., 1.]), yaw)
        mj.mju_mulQuat(d.qpos[a + 3:a + 7], q, d.qpos[a + 3:a + 7].copy())
        mj.mj_forward(m, d)
        self.imu = np.asarray(q_robot[3:7], float).copy()
        self.t = 0

    def part_pose(self):
        T = np.eye(4)
        T[:3, :3] = self.d.xmat[self.body].reshape(3, 3)
        T[:3, 3] = self.d.xpos[self.body]
        return T

    def drive(self, ex, seconds, until_done=True):
        """Step the executor's torques until it is done (until_done) or seconds elapse. Returns 'done', 'timeout'
        or an error. A finished Pick keeps returning its hold torques, so a hold runs with until_done=False."""
        m, d = self.m, self.d
        for _ in range(int(round(seconds * 1000))):
            if self.t > 0:
                mj.mju_quatIntegrate(self.imu, d.sensordata[m.sensor_adr[self.gyro]:m.sensor_adr[self.gyro] + 3].copy(),
                                     .001)
            cmd = ex.step(d.qpos[7:50].copy(), d.qvel[6:49].copy(), self.imu, .001, None)
            if not np.isfinite(cmd).all():
                return 'non-finite command'
            d.ctrl[:] = cmd
            mj.mj_step(m, d)
            self.t += 1
            if any(w.number for w in d.warning) or not np.isfinite(d.qpos).all():
                return 'solver warning'
            if until_done and getattr(ex, 'done', False):
                return 'done'
        return 'timeout'


def stance_qpos(stance=STANCES[0], stage='regrasp', root=ROOT, slot=SLOT, hand=None):
    """A stance state as ShelfRegrasp._begin_stance builds it: from the dock configuration at base (x, y, yaw), the
    planned stance transition (approach_align._plan, feet planted) to base height 0.779, the observation arms and
    torso (_observe_torso) and the right hand at zero (the step-back arm goal). For the regrasp the right arm is
    then at the stow posture (release 2 ends with 'stow arm' and 'observe torso') and the right hand at hand (the
    open posture the release leaves it in: STROKE2_OPEN's). None when no stance transition plans."""
    from .approach_align import _plan
    q = stand_qpos(root, slot).copy()
    q[0], q[1] = stance[0], stance[1]
    q[3:7] = [np.cos(stance[2] / 2), 0., 0., np.sin(stance[2] / 2)]
    q[43:50] = 0.
    arm = Pick(root, slot, None, [], start=stand_qpos(root, slot)).arm
    out = None
    for z in (.779, .772, .764):                     # _begin_stance's height fallbacks
        goal = q.copy()
        goal[2] = min(q[2], z)
        goal[19:] = S.observe_qpos(root, slot)[19:]
        w = goal[19:22].copy()
        w[2] = max(w[2], S.STANCE_WAIST_PITCH)
        goal[19:22] = w
        goal[-7:] = q[-7:]
        try:
            out = np.asarray(_plan(arm, q, goal)[-1], float).copy()
            break
        except S.Unreachable:
            continue
    if out is None:
        return None
    if stage == 'regrasp':
        out = S.stow_qpos(out)
        if hand is not None:
            out[43:50] = hand
    return out


def _outcome(status, pick):
    if status != 'done':
        return dict(planned=True, outcome='other', reason=status)
    r = pick.reason
    return dict(planned=True, outcome='LOST' if r in LOST else 'HELD' if r == HELD else 'other', reason=r)


def stroke1(c, offset, root=ROOT, slot=SLOT):
    """Stroke 1 of candidate c at one part offset."""
    sim = Sim(root, slot)
    nom = dock_qpos(root, slot)
    sim.reset(nom, *offset)
    status = sim.drive(Pick(root, slot, None, [], start=nom), HOLD_S, until_done=False)
    if status not in ('timeout', 'done'):
        return dict(planned=False, outcome='other', reason='hold: ' + status)
    assert motion.PAD_STOP_N == 0, 'the bench passes no tactile channel'
    pk = Pick(root, slot, sim.part_pose(), [public(c)], start=nom, index_clear=INDEX_CLEAR,
              turn=None, insert_pull_m=S.STROKES[0], hand_rack_clear_m=S.HAND_RACK_CLEAR_M)
    if pk.candidate is None:
        return dict(planned=False, outcome=None, reason=pk.hold_reason)
    return _outcome(sim.drive(pk, STROKE1_MAX_S), pk)


def _shelf(root, slot, lib, bank):
    order = dict(source=slot, destination='D01', part=lib['part_id'])
    w = tempfile.mkdtemp(prefix='mb-')
    sr = S.ShelfRegrasp(root, order, lib, dict(settings_for({}), index_clear=INDEX_CLEAR), w, [public(c) for c in bank])
    sr.clearance = S.PartClearance(sr.hold.arm, cad_path(root, slot))
    return sr


def stance_case(stage, c, stance, lib, bank, variant=None, root=ROOT, slot=SLOT):
    """Stroke 2 (stage 'stroke 2') or the regrasp (stage 'regrasp', variant None / 0.30 / 0.40) of candidate c
    from one stance state, the part at its stock placement pulled out by the planned strokes."""
    sim = Sim(root, slot)
    hand = None
    if stage == 'regrasp':
        opener = next(x for x in lib['candidates'] if x['id'] == STROKE2_OPEN)
        hand = Pick(root, slot, None, [], start=stand_qpos(root, slot)).arm.fingers_q(opener['open'])
    q0 = stance_qpos(stance, stage, root, slot, hand)
    if q0 is None:
        return dict(planned=False, outcome=None, reason='stance transition blocked')
    pull = S.STROKES[0] + (S.STROKES[1] if stage == 'regrasp' else 0.)
    sim.reset(q0, pull=pull)
    status = sim.drive(Pick(root, slot, None, [], start=q0), SETTLE_S, until_done=False)
    if status not in ('timeout', 'done'):
        return dict(planned=False, outcome='other', reason='settle: ' + status)
    sr = _shelf(root, slot, lib, bank)
    T = sim.part_pose()
    q = sim.d.qpos[:50].copy()
    if stage == 'stroke 2':
        kw = dict(insert_pull_m=S.STROKES[1], hand_rack_clear_m=S.HAND_RACK_CLEAR_M, support_margin_m=S.SUPPORT_MARGIN_M)
        label = 'stroke 2'
    else:
        kw = dict(pull_m=S.FINAL_PULL_M, grip_monitor=S.GRIP_MONITOR, support_margin_m=S.SUPPORT_MARGIN_M)
        body = None
        if variant is not None:
            found = [v for v in sr._body_clear_variants(T, q) if abs(abs(v['torso'][0]) - variant) < 1e-6]
            if not found:
                return dict(planned=False, outcome=None, reason='variant unavailable')
            body = found[0]
        kw['body_clear'] = body
        label = 'default' if variant is None else 'yaw %.2f' % variant
    try:
        pick, rej, dist = sr._plan_clear(T, [public(c)], q, kw)
    except (S.Unreachable, ValueError, KeyError) as exc:
        return dict(planned=False, outcome=None, reason='planning error: ' + str(exc)[:80], variant=label)
    if pick is None:
        return dict(planned=False, outcome=None, reason=(rej[0]['reason'] if rej else 'refused')[:80], variant=label)
    return dict(_outcome(sim.drive(pick, STANCE_MAX_S), pick), variant=label)


def predict(rows):
    """Configuration prediction over its states (NOTES 34): LOST if any planned state lost load, HELD if every
    planned state held, else None."""
    planned = [r for r in rows if r['planned']]
    if any(r['outcome'] == 'LOST' for r in planned):
        return 'LOST'
    if planned and all(r['outcome'] == 'HELD' for r in planned):
        return 'HELD'
    return None


# ---- engine labels from the logs (evaluation only; NOTES 34) ------------------------------------------------
def _variant_class(label):
    if not label or label == 'default':
        return 'default'
    yaw = abs(float(label.split()[2]))
    return 'yaw %.2f' % yaw


def current_code_runs(store, slot=SLOT):
    """Runs whose recorded source hashes of CURRENT_CODE equal the files in this package."""
    import hashlib
    here = Path(__file__).parent
    want = {f: hashlib.sha256((here / f).read_bytes()).hexdigest() for f in CURRENT_CODE}
    out = set()
    for run in Path(store).glob('shelf-%s-*' % slot.lower()):
        try:
            src = json.loads((run / 'config.json').read_text())['source']
        except (FileNotFoundError, KeyError, json.JSONDecodeError):
            continue
        if all(src.get(f) == h for f, h in want.items()):
            out.add(run.name)
    return out


def engine_labels(store, seeds=range(421, 476), slot=SLOT):
    """[(stage, configuration, label, run)] for every labelled stage of every run of the slot in store."""
    out = []
    for run in sorted(Path(store).glob('shelf-%s-*' % slot.lower())):
        if run.name[len('shelf-%s-' % slot.lower()):].startswith(EXCLUDE_PREFIXES):
            continue
        try:
            seed = int(json.loads((run / 'config.json').read_text())['seed'])
        except (FileNotFoundError, KeyError, ValueError, json.JSONDecodeError):
            continue
        if seed not in seeds:
            continue
        try:
            pol = json.loads((run / 'shelf_stages.json').read_text())['policy']
        except (FileNotFoundError, KeyError, json.JSONDecodeError):
            continue
        ends = [e for e in pol if e.get('event') == 'stroke end']
        stop = next((e for e in pol if e.get('event') == 'stop'), None)
        obs = json.loads((run / 'observation.json').read_text()) if (run / 'observation.json').exists() else {}
        for k, stage in enumerate(('stroke 1', 'stroke 2')):
            if len(ends) > k:
                out.append((stage, ends[k]['candidate'], 'HELD', run.name))
            elif stop is not None and stop.get('state') == stage and len(ends) == k:
                reason = stop['reason'].split(': ', 1)[-1]
                cand = obs.get('candidate') if k == 0 else next(
                    (e.get('candidate') for e in reversed(pol) if e.get('event') == 'plan' and e.get('ok')), None)
                if reason in LOST and cand:
                    out.append((stage, cand, 'LOST', run.name))
        end = next((e for e in pol if e.get('event') == 'regrasp end'), None)
        plan = [e for e in pol if e.get('event') == 'plan' and e.get('ok') and str(e.get('state', '')).startswith('observe 3')]
        if end is not None and plan:
            conf = plan[-1]['candidate'] + ' | ' + _variant_class(plan[-1].get('variant'))
            if end['reason'] in LOST:
                out.append(('regrasp', conf, 'LOST', run.name))
            elif end['reason'] == HELD:
                out.append(('regrasp', conf, 'HELD', run.name))
    return out


def wilson(k, n, z=1.96):
    if n == 0:
        return None
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return round(100 * max(0., c - h), 1), round(100 * min(1., c + h), 1)


def validate(labels, predictions):
    """Primary (per configuration) and secondary (per run) confusion tables and the pre-registered pass rule.
    predictions maps (stage, configuration) to 'LOST', 'HELD' or None; every labelled configuration must have an
    entry (a missing one is an error, not an exclusion)."""
    by = {}
    for stage, conf, lab, run in labels:
        by.setdefault((stage, conf), []).append(lab)
    missing = [k for k in by if k not in predictions]
    if missing:
        raise ValueError('no bench result for %s' % missing)
    prim, excluded = [], []
    for key, labs in sorted(by.items()):
        eng = 'LOST' if labs.count('LOST') >= len(labs) / 2 else 'HELD'
        pred = predictions[key]
        (prim if pred else excluded).append(dict(stage=key[0], configuration=key[1], engine=eng, bench=pred,
                                                 runs=len(labs), lost=labs.count('LOST')))
    sec = [dict(run=run, stage=stage, configuration=conf, engine=lab, bench=predictions[(stage, conf)])
           for stage, conf, lab, run in labels if predictions[(stage, conf)]]

    def table(rows):
        cm = Counter((r['engine'], r['bench']) for r in rows)
        n = len(rows)
        agree = cm[('LOST', 'LOST')] + cm[('HELD', 'HELD')]
        lost = cm[('LOST', 'LOST')] + cm[('LOST', 'HELD')]
        held = cm[('HELD', 'HELD')] + cm[('HELD', 'LOST')]
        return dict(n=n, confusion={'%s/%s' % k: v for k, v in sorted(cm.items())},
                    agreement=None if not n else round(agree / n, 4), agreement_ci=wilson(agree, n),
                    sensitivity=None if not lost else round(cm[('LOST', 'LOST')] / lost, 4),
                    specificity=None if not held else round(cm[('HELD', 'HELD')] / held, 4))
    p, s = table(prim), table(sec)
    stages = {st: table([r for r in prim if r['stage'] == st]) for st in ('stroke 1', 'stroke 2', 'regrasp')}
    capped = len(excluded) <= MAX_EXCLUDED_FRAC * (len(prim) + len(excluded))
    passed = bool(p['n'] and capped and p['agreement'] >= .8 and (p['sensitivity'] or 0) >= .5
                  and (p['specificity'] or 0) >= .5)
    return dict(primary=p, secondary=s, per_stage=stages, excluded_within_cap=capped, passed=passed,
                configurations=prim, excluded=excluded)


def _claim(path):
    out = Path(path)
    if not out.parent.is_dir():
        raise SystemExit('output directory does not exist')
    try:
        return open(out, 'x')
    except FileExistsError:
        raise SystemExit('refusing to overwrite an existing result')


def _pool(paths):
    pool = {}
    for p in paths:
        for c in json.loads(Path(p).read_text())['candidates']:
            pool.setdefault(c['id'], c)
    return pool


def bench_configuration(stage, conf, pool, lib, bank):
    """Bench rows and prediction of one labelled configuration (NOTES 34)."""
    rows = []
    if stage == 'regrasp':
        cid, var = conf.split(' | ')
        variant = None if var == 'default' else float(var.split()[1])
    else:
        cid, variant = conf, None
    c = pool[cid]
    for state in (poses() if stage == 'stroke 1' else STANCES):
        r = stroke1(c, state) if stage == 'stroke 1' else stance_case(stage, c, state, lib, bank, variant)
        rows.append(dict(r, state=[float(x) for x in state]))
    return dict(stage=stage, configuration=conf, prediction=predict(rows), rows=rows)


def main():
    ap = argparse.ArgumentParser(description='motion bench validation (dev, NOTES 34)')
    sub = ap.add_subparsers(dest='cmd', required=True)
    g = sub.add_parser('run', help='bench every labelled configuration of one shard')
    g.add_argument('--store', required=True)
    g.add_argument('--source', action='append', required=True, help='library and bank jsons holding the candidates')
    g.add_argument('--library', required=True)
    g.add_argument('--bank', required=True)
    g.add_argument('--shard', default='0/1')
    g.add_argument('out')
    k = sub.add_parser('score', help='confusion tables and the pass rule over shard results')
    k.add_argument('--store', required=True)
    k.add_argument('results', nargs='+')
    a = ap.parse_args()
    labels = engine_labels(a.store)
    confs = sorted({(st, cf) for st, cf, _, _ in labels})
    if a.cmd == 'score':
        pred = {}
        for p in a.results:
            for r in json.loads(Path(p).read_text())['results']:
                pred[(r['stage'], r['configuration'])] = r['prediction']
        res = validate(labels, pred)
        cur = current_code_runs(a.store)
        sub_labels = [x for x in labels if x[3] in cur]
        res['current_code'] = dict(runs=sorted(cur), **{k: v for k, v in validate(
            sub_labels, {k: v for k, v in pred.items() if k in {(x[0], x[1]) for x in sub_labels}}).items()
            if k in ('primary', 'secondary', 'per_stage', 'configurations', 'excluded', 'passed')}) if sub_labels else None
        print(json.dumps(res, indent=1))
        return
    i, n = (int(x) for x in a.shard.split('/'))
    pool = _pool(a.source)
    lib = json.loads(Path(a.library).read_text())
    lib = dict(count=lib.get('count', 0), part_id=lib['part_id'], candidates=[public(c) for c in lib['candidates']])
    bank = json.loads(Path(a.bank).read_text())['candidates']
    f = _claim(a.out)
    try:
        res = [bench_configuration(st, cf, pool, lib, bank) for st, cf in confs[i::n]]
        with f:
            f.write(json.dumps(dict(shard=a.shard, results=res), indent=1))
    except BaseException:
        out = Path(a.out)
        if out.exists() and out.stat().st_size == 0:
            out.unlink()
        raise


if __name__ == '__main__':
    main()
