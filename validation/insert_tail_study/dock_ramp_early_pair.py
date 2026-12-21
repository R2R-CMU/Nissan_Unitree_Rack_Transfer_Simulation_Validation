"""Paired evaluation driver for TRIM_DEST_RAMP_EARLY (NOTES 39al-a, 39ao, 39ap). Simulation only; development.

Usage (run from the worktree root, with a FRESH store directory that already holds libraries/part1.json):
  python -B validation/insert_tail_study/dock_ramp_early_pair.py --store STORE --cal CAL/calibration.json \
      --root ROOT --models MODELS [--lanes 2] [--dry-run]

For every seed 9601-9620 it launches a control run (ctl-s<seed>) and a treatment run (trt-s<seed>). Both arms use the same
flag set; the treatment adds TRIM_DEST_RAMP_EARLY=1 and nothing else. Before each run the driver writes <id>.env in the store
root: every environment variable it sets and `git rev-parse HEAD`. A run without its sidecar is not scored.
Lane rule: a launch needs free memory (MemAvailable) >= 20 GB on two readings and at most 3 engine, insert_bench or run_pinned
processes on the machine (counted from /proc, including this driver's own). At most --lanes (2) of this driver's runs at once.
The driver refuses to start if trimstack/ differs from the frozen code commit 80cd0ed8.
"""
import argparse, json, os, subprocess, sys, threading, time
from pathlib import Path

FROZEN = '80cd0ed8'
SEEDS = list(range(9601, 9621))
FLAGS = dict(TRIM_TRANSFER_PLACE='1', TRIM_PLACE_LEFT_HOLD='1', TRIM_DEST_RAMP_IN_HOLD='1', TRIM_STAND_HEADING_HOLD='1',
             TRIM_PLACE_REESTIMATE='1', TRIM_DEST_FIT_IMU_YAW='1', TRIM_ARM_VEL_REF='1', TRIM_PLACE_MEASURED_FINGERS='1',
             TRIM_DEST_LAT_HOLD_WINDOW='1', TRIM_TRUTH_PHASES='1', TRIM_TICK_LOG='1')
ARMS = {'ctl': {}, 'trt': {'TRIM_DEST_RAMP_EARLY': '1'}}
MONITOR = ('trimstack.engine', 'insert_bench', 'run_pinned')
LAUNCH_LOCK = threading.Lock()


def sh(args, cwd=None):
    return subprocess.run(args, cwd=cwd, capture_output=True, text=True, check=True).stdout.strip()


def free_gb():
    for line in open('/proc/meminfo'):
        if line.startswith('MemAvailable:'):
            return int(line.split()[1]) / 1024 / 1024
    return 0.0


def monitored_procs():
    n = 0
    for d in Path('/proc').iterdir():
        if not d.name.isdigit():
            continue
        try:
            argv = (d / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue
        exe = argv.split(' ', 1)[0].rsplit('/', 1)[-1]
        if exe.startswith('python') and any(m in argv for m in MONITOR):   # python processes only, not shell wrappers
            n += 1
    return n


def load1():
    return float(open('/proc/loadavg').read().split()[0])


def lane_ok():
    # lead rule (infrastructure): 1-minute load under 28 before each new launch, and memory and process counts as above
    return free_gb() >= 20 and monitored_procs() <= 3 and load1() < 28


def wait_for_lane():
    while True:
        with LAUNCH_LOCK:
            if lane_ok():
                time.sleep(15)
                if lane_ok():
                    return
        time.sleep(60)


def env_for(arm, a, head):
    env = dict(PATH=os.environ['PATH'], HOME=os.environ.get('HOME', ''), MUJOCO_GL='egl', OMP_NUM_THREADS='1',
               TRIM_ROOT=str(a.root), TRIM_MODELS=str(a.models), TRIM_RUNS=str(a.store))
    env.update(FLAGS)
    env.update(ARMS[arm])
    return env


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--store', required=True)
    ap.add_argument('--cal', required=True)
    ap.add_argument('--root', required=True)
    ap.add_argument('--models', required=True)
    ap.add_argument('--lanes', type=int, default=2)
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--ids', nargs='*', help='explicit run ids such as trt-s9620 or ctl-s9610-r1 (rerun after an infrastructure kill); '
                                             'default: all 40 first-pass runs')
    a = ap.parse_args()
    a.store, a.cal, a.root, a.models = Path(a.store), Path(a.cal), Path(a.root), Path(a.models)
    repo = Path(__file__).resolve().parents[2]
    head = sh(['git', 'rev-parse', 'HEAD'], cwd=repo)
    drift = sh(['git', 'diff', '--name-only', FROZEN, 'HEAD', '--', 'trimstack'], cwd=repo)
    if drift:
        sys.exit('refusing to start: trimstack/ differs from the frozen commit ' + FROZEN + ': ' + drift)
    assert a.lanes <= 2
    if a.ids:
        jobs = []
        for rid in a.ids:
            arm, seed = rid.split('-')[0], int(rid.split('-')[1][1:])
            assert arm in ARMS and seed in SEEDS, rid
            jobs.append((arm, seed, rid))
    else:
        jobs = [(arm, s, '%s-s%d' % (arm, s)) for s in SEEDS for arm in ('ctl', 'trt')]
    if a.dry_run:
        for arm, s, rid in jobs[:4]:
            print(rid, json.dumps(env_for(arm, a, head), sort_keys=True)[:120])
        print('jobs', len(jobs), 'head', head)
        return
    queue = list(jobs)
    qlock = threading.Lock()
    sf = a.store / 'driver_status.json'
    status = json.loads(sf.read_text()) if sf.exists() else {}     # merge with earlier driver invocations (reruns)

    def lane():
        while True:
            with qlock:
                if not queue:
                    return
                arm, seed, rid = queue.pop(0)
            env = env_for(arm, a, head)
            cmd = [sys.executable, '-B', '-m', 'trimstack.engine', '--slot', 'S15', '--seed', str(seed), '--stock',
                   '--solver', 'stick', '--transfer', 'D01', '--inhand-dock', '--inhand-calibration', str(a.cal), '--id', rid]
            wait_for_lane()
            (a.store / (rid + '.env')).write_text(''.join('%s=%s\n' % kv for kv in sorted(env.items()))
                                                  + 'GIT_HEAD=%s\nCODE_FROZEN_AT=%s\nCOMMAND=%s\n' % (head, FROZEN, ' '.join(cmd)))
            with open(a.store / (rid + '.out'), 'w') as out:
                p = subprocess.Popen(cmd, cwd=str(repo), env=env, stdout=out, stderr=subprocess.STDOUT)
                time.sleep(20)
                status[rid] = {'pid': p.pid, 'launched': time.strftime('%H:%M:%S')}
                rc = p.wait(timeout=3600)
            status[rid]['rc'] = rc
            with qlock:
                (a.store / 'driver_status.json').write_text(json.dumps(status, indent=1, sort_keys=True))

    threads = [threading.Thread(target=lane) for _ in range(a.lanes)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    print('done', json.dumps(status, sort_keys=True))


if __name__ == '__main__':
    main()
