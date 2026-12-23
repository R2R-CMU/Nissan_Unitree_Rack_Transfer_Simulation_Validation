"""Run a trial plan with at most --parallel engine processes (simulation only).

python -B validation/gate1_relook/drive.py PLAN.json --parallel 3
The plan lists trials (id, slot, seed) and the environment for every trial. Existing trial folders are never re-run.
"""
import argparse, json, os, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

PY = '/home/r2r/nissan-dec-runtime/bin/python'
REPO = Path(__file__).resolve().parents[2]

def run_one(plan, t, store, study):
    folder = Path(store) / t['id']
    if folder.exists():
        return t['id'], 'exists-not-rerun'
    env = dict(os.environ)
    env.update(TRIM_RUNS=str(store), TRIM_ROOT='/home/r2r/nissan_workcell_2026-12-13',
               TRIM_MODELS='/home/r2r/nissan-8770-backup-20261213/weights', MUJOCO_GL='egl',
               OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
    env.update({k: str(v) for k, v in plan.get('env', {}).items()})
    cmd = [PY, '-B', '-m', 'trimstack.engine', '--id', t['id'], '--left-rest', 'off', '--slot', t['slot'], '--seed', str(t['seed']),
           '--stock', '--backend', 'native', '--profile', 'standard', '--solver', plan.get('solver', 'stick')]
    with (study / (t['id'] + '.log')).open('x') as log:
        rc = subprocess.call(cmd, cwd=REPO, env=env, stdout=log, stderr=subprocess.STDOUT)
    return t['id'], rc

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('plan')
    ap.add_argument('--store', required=True)
    ap.add_argument('--parallel', type=int, default=3)
    a = ap.parse_args()
    plan = json.loads(Path(a.plan).read_text())
    store = Path(a.store)
    study = store / 'studies' / plan['study']
    study.mkdir(parents=True, exist_ok=True)
    (study / 'plan.json').write_text(json.dumps(plan, indent=1))
    with ThreadPoolExecutor(a.parallel) as pool:
        status = dict(pool.map(lambda t: run_one(plan, t, store, study), plan['trials']))
    (study / 'status.json').write_text(json.dumps(status, indent=1))
    print('done', len(status), flush=True)

if __name__ == '__main__':
    main()
