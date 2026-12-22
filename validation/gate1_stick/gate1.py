"""Gate 1 retention runner and summariser (pre-registered in PLAN.json).

run:       python -B validation/gate1_stick/gate1.py run --profile stick [--dev]
summarise: python -B validation/gate1_stick/gate1.py summarise --profile stick
Simulation only. Runs go to $TRIM_RUNS (a private copy of the libraries); nothing is written to the archive.
"""
import argparse, json, math, os, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from trimstack.diag_guard import refuse_if_diagnostic, DiagnosticRunRefused

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
PLAN_FILE = HERE / 'PLAN.json'  # --plan overrides; the pass rule is taken from whichever plan is used
PLAN = json.loads(PLAN_FILE.read_text())
PY = '/home/r2r/nissan-dec-runtime/bin/python'
MAX_JOBS = 3
MAX_LOAD = 40.0  # default back-off threshold; --max-load overrides
OUT_TAG = None   # --tag: changes the id prefix, study directory and results file name

def env():
    e = dict(os.environ)
    e.update(TRIM_ROOT='/home/r2r/nissan_workcell_2026-12-13',
             TRIM_MODELS='/home/r2r/nissan-8770-backup-20261213/weights',
             MUJOCO_GL='egl', OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
    return e

def store():
    return Path(os.environ['TRIM_RUNS']).resolve()

def wait_for_capacity():
    while True:
        load = float(Path('/proc/loadavg').read_text().split()[0])
        mem = {l.split(':')[0]: int(l.split()[1]) for l in Path('/proc/meminfo').read_text().splitlines()}
        if load < MAX_LOAD and mem['MemAvailable'] / 1048576 >= 6:
            return
        print('backing off: load %.1f, available %.1f GB' % (load, mem['MemAvailable'] / 1048576), flush=True)
        time.sleep(60)

def trial_list(profile, dev):
    if dev:
        return [dict(id=f"g1dev{profile[0]}-{t['slot']}-{t['seed']}", slot=t['slot'], seed=t['seed'])
                for t in PLAN['dev_check']['trials']]
    prefix = ('g1s' if profile == 'stick' else 'g1r') + ('-' + OUT_TAG if OUT_TAG else '')
    return [dict(id=f"{prefix}-{t['slot']}-{t['seed']}", slot=t['slot'], seed=t['seed']) for t in PLAN['trials']]

def run_one(profile, t, study):
    folder = store() / t['id']
    if folder.exists():
        return t['id'], 'exists-not-rerun'
    wait_for_capacity()
    cmd = [PY, '-B', '-m', 'trimstack.engine', '--id', t['id'], '--slot', t['slot'], '--seed', str(t['seed']),
           '--stock', '--backend', 'native', '--profile', 'standard', '--solver', profile]
    with (study / (t['id'] + '.log')).open('x') as log:
        rc = subprocess.call(cmd, cwd=REPO, env=env(), stdout=log, stderr=subprocess.STDOUT)
    print(t['id'], rc, flush=True)
    return t['id'], rc

def run(profile, dev):
    study = store() / 'studies' / (('gate1-dev-' if dev else 'gate1-') + profile + ('-' + OUT_TAG if OUT_TAG else ''))
    study.mkdir(parents=True, exist_ok=False)
    trials = trial_list(profile, dev)
    (study / 'plan.json').write_text(json.dumps(dict(profile=profile, dev=dev, trials=trials), indent=1))
    with ThreadPoolExecutor(MAX_JOBS) as pool:
        status = dict(pool.map(lambda t: run_one(profile, t, study), trials))
    (study / 'status.json').write_text(json.dumps(status, indent=1))

def wilson(k, n, z=1.959964):
    if n == 0:
        return (0.0, 1.0)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))

def pct(xs, q):
    xs = sorted(xs)
    if not xs:
        return None
    i = (len(xs) - 1) * q / 100
    lo, hi = math.floor(i), math.ceil(i)
    return round(xs[lo] + (xs[hi] - xs[lo]) * (i - lo), 3)

def summarise(profile):
    rows = []
    for t in trial_list(profile, False):
        path = store() / t['id'] / 'audit.json'
        row = dict(id=t['id'], slot=t['slot'], seed=t['seed'])
        if not path.exists():
            row.update(status='no-audit', passed=False, failure_class='no audit (run error or not run)')
            rows.append(row)
            continue
        a = json.loads(path.read_text())
        cfg = store() / t['id'] / 'config.json'
        st = store() / t['id'] / 'state.json'
        try:
            refuse_if_diagnostic(t['id'], audit=a, state=json.loads(st.read_text()) if st.exists() else None,
                                 config=json.loads(cfg.read_text()) if cfg.exists() else None)
        except DiagnosticRunRefused as exc:
            sys.exit('REFUSED: ' + str(exc))   # a labelled run never scores; no results file is written
        passed = bool(a.get('retention_screen'))
        cls = None
        if not passed:
            if not a.get('extended_hold'):
                cls = 'failed before hold: ' + str(a.get('stop'))
            elif a.get('hold_ms', 0) < 6998:
                cls = 'hold incomplete: ' + str(a.get('stop'))
            elif a.get('opposed_ms', 0) < 6998 or a.get('solver_warnings', 0):
                cls = 'lost opposition or solver warning'
            elif a.get('contact_links') is not None and a.get('fixture_hits') or not a.get('right_only_clean', True):
                cls = 'fixture or left-arm contact'
            elif a.get('min_front_clearance_mm', 1e3) <= 10:
                cls = 'front clearance <= 10 mm'
            elif a.get('min_floor_clearance_mm', 1e3) <= 50:
                cls = 'floor margin <= 50 mm'
            else:
                cls = 'drift over 5 mm or 3 deg'
        row.update(status='ok', passed=passed, failure_class=cls, stop=a.get('stop'),
                   hold_ms=a.get('hold_ms'), opposed_ms=a.get('opposed_ms'),
                   grip_drift_mm=a.get('grip_drift_mm'), grip_angle_deg=a.get('grip_angle_deg'),
                   closure_end_mm=a.get('closure_end_mm'), closure_end_deg=a.get('closure_end_deg'),
                   closure_max_mm=a.get('closure_max_mm'), closure_max_deg=a.get('closure_max_deg'),
                   min_front_clearance_mm=a.get('min_front_clearance_mm'),
                   min_floor_clearance_mm=a.get('min_floor_clearance_mm'),
                   fixture_hits=len(a.get('fixture_hits', [])), left_contact_steps=a.get('left_contact_steps'),
                   solver_warnings=a.get('solver_warnings'), withdraw_mm=a.get('withdraw_mm'),
                   sim_seconds=a.get('sim_seconds'), wall_seconds=a.get('wall_seconds'))
        rows.append(row)
    n = len(rows)
    k = sum(r['passed'] for r in rows)
    lo, hi = wilson(k, n)
    out = dict(profile=profile, n=n, passed=k, wilson95=[round(lo, 4), round(hi, 4)],
               median_hold_drift_mm=pct([r['grip_drift_mm'] for r in rows if r.get('grip_drift_mm') is not None], 50),
               p95_hold_drift_mm=pct([r['grip_drift_mm'] for r in rows if r.get('grip_drift_mm') is not None], 95),
               median_hold_angle_deg=pct([r['grip_angle_deg'] for r in rows if r.get('grip_angle_deg') is not None], 50),
               p95_hold_angle_deg=pct([r['grip_angle_deg'] for r in rows if r.get('grip_angle_deg') is not None], 95),
               median_closure_mm=pct([r['closure_end_mm'] for r in rows if r.get('closure_end_mm') is not None], 50),
               p95_closure_mm=pct([r['closure_end_mm'] for r in rows if r.get('closure_end_mm') is not None], 95),
               median_closure_deg=pct([r['closure_end_deg'] for r in rows if r.get('closure_end_deg') is not None], 50),
               p95_closure_deg=pct([r['closure_end_deg'] for r in rows if r.get('closure_end_deg') is not None], 95),
               per_slot={}, trials=rows)
    for slot in sorted({r['slot'] for r in rows}):
        sub = [r for r in rows if r['slot'] == slot]
        kk = sum(r['passed'] for r in sub)
        out['per_slot'][slot] = dict(n=len(sub), passed=kk, wilson95=[round(x, 4) for x in wilson(kk, len(sub))])
    out['adoption'] = dict(X=PLAN['adoption']['X'], lower_bound=round(lo, 4),
                           gate1_pass=bool(lo >= PLAN['adoption']['X'] and n == PLAN['n']))
    out_name = ('results-%s.json' % profile) if not OUT_TAG else ('results-%s-%s.json' % (profile, OUT_TAG))
    (HERE / out_name).write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps({k: v for k, v in out.items() if k not in ('trials',)}, indent=1))

if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('cmd', choices=['run', 'summarise'])
    p.add_argument('--profile', choices=['stick', 'release'], required=True)
    p.add_argument('--dev', action='store_true')
    p.add_argument('--plan', default=None, help='alternative pre-registered plan JSON (same schema)')
    p.add_argument('--tag', default=None, help='suffix for run ids, study dir and results file')
    p.add_argument('--max-load', type=float, default=None)
    a = p.parse_args()
    if a.plan:
        PLAN = json.loads(Path(a.plan).read_text())
    if a.tag:
        OUT_TAG = a.tag
    if a.max_load is not None:
        MAX_LOAD = a.max_load
    if a.cmd == 'run':
        run(a.profile, a.dev)
    else:
        summarise(a.profile)
