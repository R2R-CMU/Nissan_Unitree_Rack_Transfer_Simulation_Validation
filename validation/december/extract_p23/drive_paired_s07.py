"""Paired S07 driver (NOTES 52.5). Prepared, not launched.

Runs the 20 section-49 seeds at S07 with the section-49 flags, changing only the regrasp bank to the rule-built bank
of section 51. Default is a dry run that prints the commands and checks the input digests; `--launch` starts the
runs one at a time, with the launch gate of section 52, and one rerun (suffix -r1) only after an infrastructure kill
(return code below zero, or stderr containing 'Sensor process timed out'), as in section 49.

All paths are arguments, made absolute before use. Nothing in this file names a store or a workstation.
"""
import argparse, hashlib, json, os, re, subprocess, sys, time

SEEDS = [526, 527, 528, 529, 530, 543, 544, 545, 546, 547, 548, 549, 550, 551, 552, 553, 554, 556, 557, 558]
BANK_SHA_PREFIX = 'd328ee5e'     # rule-built S07 bank (section 51a), engine digest
SET_SHA_PREFIX = 'bbeef78f'      # stroke-1 set of section 49 (one candidate), engine digest
REVISION = '6392e0bb'            # frozen revision of the section 51 pilot


def engine_digest(path):
    """The engine re-saves its inputs (indent 2, trailing newline), so its digest is that of the re-serialised file."""
    with open(path) as f:
        data = json.load(f)
    return hashlib.sha256((json.dumps(data, indent=2, allow_nan=False) + '\n').encode()).hexdigest()


def free_gb():
    for line in subprocess.run(['free', '-g'], capture_output=True, text=True).stdout.splitlines():
        if line.startswith('Mem:'):
            return int(line.split()[6])
    raise RuntimeError('free output has no Mem line')


def sim_procs():
    out = subprocess.run(['ps', '-eo', 'pid,args'], capture_output=True, text=True).stdout.splitlines()
    return [l for l in out if re.search(r'trimstack\.(engine|insert_bench)|run_pinned', l) and 'ps -eo' not in l]


def gate(log):
    """Returns only when the gate passes."""
    while True:
        a1 = free_gb(); time.sleep(5); a2 = free_gb()
        load1 = float(open('/proc/loadavg').read().split()[0])
        n = len(sim_procs())
        ok = a1 >= 20 and a2 >= 20 and load1 < 40 and n <= 2
        log('gate', ok, dict(free1=a1, free2=a2, load1=load1, sim_procs=n))
        if ok:
            return
        time.sleep(30)


def infra_kill(rc, err_path):
    text = open(err_path, errors='replace').read() if os.path.exists(err_path) else ''
    return rc < 0 or 'Sensor process timed out' in text


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--worktree', required=True, help='code tree at the frozen revision (trimstack)')
    ap.add_argument('--python', required=True)
    ap.add_argument('--root', required=True, help='scene tree (TRIM_ROOT, read only)')
    ap.add_argument('--models', required=True, help='TRIM_MODELS')
    ap.add_argument('--runs', required=True, help='new run store (TRIM_RUNS), made with mktemp')
    ap.add_argument('--bank', required=True, help='rule-built S07 regrasp bank (section 51)')
    ap.add_argument('--stroke1-set', required=True)
    ap.add_argument('--launch', action='store_true')
    ap.add_argument('--log', required=True)
    a = ap.parse_args()
    for name in ('worktree', 'python', 'root', 'models', 'runs', 'bank', 'stroke1_set', 'log'):
        setattr(a, name, os.path.abspath(getattr(a, name)))
    logf = open(a.log, 'a')

    def log(*x):
        print(time.strftime('%H:%M:%S'), *x, file=logf, flush=True)

    bank_dig, set_dig = engine_digest(a.bank), engine_digest(a.stroke1_set)
    log('engine digests: bank', bank_dig[:8], 'stroke-1', set_dig[:8])
    if not bank_dig.startswith(BANK_SHA_PREFIX) or not set_dig.startswith(SET_SHA_PREFIX):
        log('engine digest differs from the section 51 record; stop before launch')
        if a.launch:
            sys.exit(2)
    if a.launch:
        for part in ('part1', 'part2', 'part3'):
            if not os.path.exists(os.path.join(a.runs, 'libraries', part + '.json')):
                log('missing library', part, '; stop before launch')
                sys.exit(2)
    env = {'PATH': os.environ.get('PATH', ''), 'HOME': os.environ.get('HOME', ''), 'TRIM_REVISION': REVISION,
           'TRIM_RUNS': a.runs, 'TRIM_ROOT': a.root, 'TRIM_MODELS': a.models, 'MUJOCO_GL': 'egl',
           'OMP_NUM_THREADS': '1'}

    def command(rid, seed):
        return [a.python, '-B', '-m', 'trimstack.engine', '--slot', 'S07', '--stock', '--solver', 'stick',
                '--seed', str(seed), '--id', rid,
                '--shelf-regrasp', a.bank, '--stroke1-set', a.stroke1_set,
                '--regrasp-recentre', 'refused', '--release2-relax', '--regrasp-squeeze', '0.04',
                '--regrasp-recentre-again']

    for seed in SEEDS:
        rid = 'shelf-s07-xp52paired-%d' % seed
        if not a.launch:
            print(' '.join(command(rid, seed)))
            continue
        for attempt in (rid, rid + '-r1'):
            gate(log)
            log('launch', attempt)
            out_p = os.path.join(a.runs, attempt + '.out')
            err_p = os.path.join(a.runs, attempt + '.err')
            with open(out_p, 'w') as out, open(err_p, 'w') as err:
                p = subprocess.Popen(command(attempt, seed), cwd=a.worktree, env=env, stdout=out, stderr=err,
                                     start_new_session=True)
                rc = p.wait()
            log('finish', attempt, 'rc', rc)
            if not infra_kill(rc, err_p):
                break
            log('infrastructure kill on', attempt, '; rerun once as the -r1 suffix (section 49 rule)')
        else:
            log('second infrastructure kill for', rid, '; counted as a failed run')


if __name__ == '__main__':
    main()
