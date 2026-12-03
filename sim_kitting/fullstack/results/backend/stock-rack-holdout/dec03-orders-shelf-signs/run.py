"""Paired physical trials for a preregistered protocol. One polite GPU lane, station orders first.

Usage: python3 run.py            (reads protocol.json beside this file)
Every launch goes through the shared advisory lease and the station status check used by
nov29-head-rgb-min-tags/worker.py. Existing scored runs are skipped; partial runs are kept and reported.
"""
import fcntl, json, os, subprocess, sys, time
from pathlib import Path

study = Path(__file__).resolve().parent
plan = json.loads((study/'protocol.json').read_text())
deploy = Path.home()/'.local/share/reel-to-real'
runs = deploy/'latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
lease = Path.home()/'.cache/reel-to-real/onboard-gpu'/os.environ.get('R2R_LEASE', str(plan.get('lease', 3)))
WORKER, WORKERS = int(os.environ.get('R2R_WORKER', 0)), int(os.environ.get('R2R_WORKERS', 1))
tree = lambda cohort: deploy/('onboard-frozen-'+cohort)


def run(root, *args):
    env = {**os.environ, 'PYTHONPATH': str(root), 'OMP_NUM_THREADS': '1', 'OPENBLAS_NUM_THREADS': '1', 'MUJOCO_GL': 'egl'}
    return subprocess.run([str(root/'venv/bin/python'), '-u', *map(str, args)], env=env, cwd=root)


def reserved(root, *args):
    while True:
        with lease.open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                pass
            else:
                if json.loads((runs/'.station.json').read_text()).get('status') not in {'running', 'queued', 'rendering'}:
                    return run(root, *args)
        time.sleep(2)


def profile_of(cohort):
    # A protocol may give each arm its own sensor profile.
    by_arm = plan.get('profiles', {})
    return next((by_arm[a] for a, c in plan['arms'].items() if c == cohort and a in by_arm), plan['profile'])


def folder(cohort, case):
    tag = 'shipment' if case.get('source') is None else 's%02d' % case['source']
    return runs/f"{cohort}-{case['seed']}-{profile_of(cohort)}-{tag}"


def main():
    log = (study/('launches-%d.jsonl' % WORKER)).open('a')
    note = lambda **row: (log.write(json.dumps(dict(wall=time.strftime('%Y-%m-%dT%H:%M:%S%z'), **row))+'\n'), log.flush())
    for cohort in plan['arms'].values():
        audit = tree(cohort)/'sim_kitting/fullstack/results/onboard-audit.json'
        if not audit.is_file():
            code = reserved(tree(cohort), '-m', 'sim_kitting.fullstack.onboard_qualification').returncode
            note(event='qualification', cohort=cohort, returncode=code)
            if code:
                sys.exit('Qualification failed for '+cohort)
        check = ("from sim_kitting.fullstack.onboard_campaign import frozen_revision;"
                 "from sim_kitting.fullstack.onboard_trials import HERE,fingerprints;import json;"
                 "a=json.loads((HERE/'results/onboard-audit.json').read_text());"
                 "assert a['passed'] and a['source_hashes']==fingerprints();"
                 "frozen_revision(HERE/'results/onboard',%r)" % cohort)
        if run(tree(cohort), '-c', check).returncode:
            sys.exit('Audit or frozen revision mismatch for '+cohort)
    arms = list(plan['arms'].items())
    for n, case in enumerate(plan['cases']):
        if n % WORKERS != WORKER:
            continue
        # Alternate which arm goes first so shared-machine load does not favor one arm.
        for arm, cohort in (arms if n % 2 == 0 else arms[::-1]):
            target = folder(cohort, case)
            if not (target/'onboard-score.json').exists():
                if target.exists() and any(target.iterdir()):
                    note(event='partial_retained', run=target.name)
                    continue
                args = ['-m', 'sim_kitting.fullstack.onboard_trials', target, '--profile', profile_of(cohort),
                        '--seed', case['seed'], '--cohort', cohort]
                if case.get('source') is not None:
                    args += ['--source', case['source']]
                begin = time.time()
                code = reserved(tree(cohort), *args).returncode
                note(event='trial', arm=arm, run=target.name, returncode=code, wall_s=round(time.time()-begin, 1))
                if code:
                    continue
            if not (target/'sensor-replay.json').is_file():
                code = run(tree(cohort), '-m', 'sim_kitting.fullstack.onboard_replay', target).returncode
                note(event='replay', run=target.name, returncode=code)
    note(event='protocol_pass_complete')


if __name__ == '__main__':
    main()
