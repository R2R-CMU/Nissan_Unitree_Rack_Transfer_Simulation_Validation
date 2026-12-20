"""Driver for the wrist in-hand path with per-run calibration and the palm gross-bias screen (dev, simulation only).

Per planned run (engine seed, slot), in plan order:
  (a) calibration: python -m trimstack.inhand_calibration CAL DRAW, with DRAW from the run's fixed draw block;
  (b) palm screen (trimstack.palm_screen, policy inputs only) with threshold T. beta_hat > T, no accepted frame or a
      non-finite statistic is a reject; a calibration QA failure (exit 1) or a palm-screen error (exit 1) also consumes
      the draw. At most R redraws. A run with no accepted draw is FAILED, never skipped. A step that ends by a signal or
      any exit code other than 0/1 ends that run with no redraw: a signal exit is 'killed' (rerun-eligible), any other code
      is FAILED 'integrity: ...' (not rerun). An integrity SystemExit is never 'killed'; only SIGINT/SIGTERM are.
      The evaluator-only truth report is written after the decision is recorded and is never read here.
  (c) engine, exactly as /tmp/inhand_dev/batch.sh: python -m trimstack.engine --slot S --seed N --stock --solver stick
      --inhand-wrist --inhand-calibration CAL/calibration.json --inhand-select 4l --id ID   (TRIM_REVISION removed;
      HEAD and a clean tree re-checked before every engine start)
  (d) assertions from the run folder (config, order.json calibration hash, run copy of the calibration, audit, result);
  (e) exact sensor replay; (f) records, never overwritten.

Plan: written ONCE to BATCH/plan.json. Runs are pinned in order (engine seed, then slot number); run i owns the fixed block
draws[i*(R+1):(i+1)*(R+1)]. With --heldout the draws are the frozen list from its start (--draws heldout).
Palm frame seed of a draw: 3,000,000 + 2*draw (its bootstrap seed +1 is odd, so it never equals another frame seed).

Ledger (store/heldout611/ledger, exclusive creates): a run's seed/slot and its draw block are ledgered inside the run,
just before its first calibration, with its 'started' record. A run that never started holds no ledger entry.

Records (BATCH/records): SLOT-sSEED-aN.started.json, SLOT-sSEED-aN.json (final), SLOT-sSEED-aN.abortedK.json (not run).
Resume: --resume BATCH/plan.json starts only planned runs without a final record, with their original blocks:
  - never started (aborted, or not reached): attempt 1;
  - started without a final record (driver killed), or final with killed=True (a step ended by a signal): ONE labelled
    attempt 2 with identical inputs (same draws and frame seeds, fresh cal-a2/ directory, run id suffix -a2). Both
    records are kept; analyze.py uses attempt 1 for the primary result and reports attempt 2 as sensitivity.
SIGINT/SIGTERM set a stop flag: runs not yet started get 'aborted' records; running steps finish and are recorded.

Registrations (registration.py; each file pinned by sha): heldout611 (SPENT, seeds 611-615, heldout611/heldout_draws.json)
and heldout_v2 (seeds 641-645, heldout_v2/heldout_draws.json). Reserved: the engine seeds of every known registration and
RESERVED_SEEDS = every derived calibration seed (d+1000r, d+1000r+7, r=0..2) and palm seed (3,000,000+2d, +1) of every
registered draw list. Without --heldout these are refused (also on resume).

--heldout needs --registration FILE and enforces every field of it unconditionally: the full slot x engine-seed grid,
redraws, threshold, the frozen draws from the start of the list (--draws heldout), relook (--relook must be given iff the
registration has relook) and index_clear (--index-clear must equal it), palm_n_frames (= palm_screen.N_FRAMES, also passed
to palm_screen), relook_max (= policy.RELOOK_MAX), solver/selection/wrist path (= this driver's engine command). A spent
registration is refused. HEAD must contain REQUIRED_ANCESTORS and the registration's required_ancestors
(git merge-base --is-ancestor); the result is recorded in plan.json. A resumed held-out plan re-verifies the registration
sha; legacy held-out plans (no registration) are not resumed.

Usage: driver.py --batch NAME --runs S13:0 [S19:1 ...] --draws 70100-70102 --threshold-mm 4.94 [--redraws 2] [--lanes 1]
                 [--dry-run] [--relook] [--index-clear M]
       driver.py --heldout --registration validation/december/heldout_v2/registration.json --batch NAME --runs S13:641 ...
                 --draws heldout --threshold-mm 4.94 --redraws 2 --relook --index-clear 0.005 [--lanes 2] [--dry-run]
       driver.py --resume STORE/heldout611/NAME/plan.json [--lanes 1] [--dry-run]
Env as in the study plan (TRIM_ROOT, TRIM_MODELS, TRIM_RUNS, MUJOCO_GL=egl, OMP_NUM_THREADS=1). TRIM_RUNS must hold libraries/.

Gate-1 configuration (Amendments 7 and 8): --relook sets TRIM_RELOOK=1 and --index-clear M sets TRIM_INDEX_CLEAR_DEV=M for
the engine. Both are written to plan.json (relook, index_clear, engine_env) and asserted in each run's config.json
(relook, relook_max, index_clear) in both directions. The caller's TRIM_RELOOK / TRIM_INDEX_CLEAR_DEV and the other
policy dev knobs (STRIPPED_ENV) are removed from the driver environment, so only the planned values reach any step;
plan.json and every run record list each of them with the value the steps received (null = removed). A resumed batch
takes them from plan.json, never from the command line or the shell. Plans without these keys (made before the
options existed) resume with relook off and index_clear 0, asserted.
"""
import argparse, hashlib, json, math, os, re, signal, subprocess, sys, threading, time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
PY = sys.executable
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import registration as regmod                                   # noqa: E402
HELDOUT_SEEDS = set(range(611, 616))                            # heldout611 (spent); legacy plans
HELDOUT_FILE = Path(__file__).with_name('heldout_draws.json')
HELDOUT_FILE_SHA = '565e6547a43b58df479a052ff56893df083ffe633ac400791842cefe08961dcf'
CAL_ATTEMPTS = 3                  # inhand_calibration.MAX_ATTEMPTS: seeds draw + 1000 r (+7 for the bootstrap)
FRAME_SEED_BASE = 3_000_000
MAX_LANES = 2
RELOOK_MAX = 2                    # trimstack.policy.RELOOK_MAX, recorded by the engine when re-look is on
# Policy dev knobs read from the environment; none may leak from the caller's shell into a planned run.
DEV_KNOBS = ('TRIM_RELOOK', 'TRIM_INDEX_CLEAR_DEV', 'TRIM_PRESHAPE_DEV', 'TRIM_PAD_STOP_DEV', 'TRIM_PAD_MODE', 'TRIM_OBS_ONLY',
             'TRIM_ESTIMATE_LOG')
STRIPPED_ENV = ('TRIM_REVISION',) + DEV_KNOBS     # removed from the caller's environment; gate-1 knobs then set explicitly
# Gate-1 implementation commits (Amendments 7, 7 addendum, 8) every held-out plan's HEAD must contain.
REQUIRED_ANCESTORS = ('fd642af5d2b6b657858a19912c71cdb6e864c0f6', 'cecb999904a12251c7044473e3162739a3ee4a02',
                      'b3d236f875e005e29720c5778143cfae58e33538')
ENGINE_SPEC = dict(solver='stick', inhand_select='4l', inhand_wrist=True, in_hand_cam='wrist_cam', stock=True)


def gate1_env(relook, index_clear):
    """The engine environment for the planned gate-1 configuration (always explicit, also when off)."""
    return {'TRIM_RELOOK': '1' if relook else '0', 'TRIM_INDEX_CLEAR_DEV': repr(float(index_clear))}


def frame_seed(d):
    return FRAME_SEED_BASE + 2 * d


def load_heldout_draws():
    if hashlib.sha256(HELDOUT_FILE.read_bytes()).hexdigest() != HELDOUT_FILE_SHA:
        raise SystemExit('heldout_draws.json differs from the frozen list')
    return json.loads(HELDOUT_FILE.read_text())['draws']


def utc():
    return datetime.now(timezone.utc).isoformat(timespec='seconds')


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def finite(x):
    """Non-finite floats become None so records stay strict JSON."""
    if isinstance(x, float) and not math.isfinite(x):
        return None
    if isinstance(x, dict):
        return {k: finite(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [finite(v) for v in x]
    return x


def write_new(path, data):
    """Write JSON to a new file; refuses to overwrite. Serialised first, so a failure leaves no file."""
    path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)
    txt = json.dumps(finite(data), indent=1, allow_nan=False, default=float) + '\n'
    with path.open('x') as f:
        f.write(txt)


def parse_draws(spec):
    out = []
    for part in spec.split(','):
        if '-' in part:
            a, b = part.split('-'); out += list(range(int(a), int(b) + 1))
        elif part:
            out.append(int(part))
    if len(set(out)) != len(out):
        raise SystemExit('repeated draw in --draws')
    return out


def derived_seeds(d):
    return [d + 1000 * r + k for r in range(CAL_ATTEMPTS) for k in (0, 7)]


def seeds_of(d):
    """Every RNG seed a draw consumes: calibration attempts, their bootstrap, the palm frame seed and its bootstrap."""
    return derived_seeds(d) + [frame_seed(d), frame_seed(d) + 1]


HELDOUT_DRAWS = load_heldout_draws()                            # heldout611 list (legacy name)
REGISTRATIONS = regmod.all_known()
if REGISTRATIONS['heldout611']['_draws'] != HELDOUT_DRAWS:
    raise SystemExit('heldout611 registration and heldout_draws.json disagree')
RESERVED_ENGINE_SEEDS = frozenset(n for r in REGISTRATIONS.values() for n in r['engine_seeds'])
RESERVED_SEEDS = frozenset(s for r in REGISTRATIONS.values() for d in r['_draws'] for s in seeds_of(d))


def reserved_draw(d):
    return bool(set(seeds_of(d)) & RESERVED_SEEDS)


def ancestry():
    """git merge-base --is-ancestor for each REQUIRED_ANCESTORS commit (and those passed). Returns {commit: bool}."""
    return {c: subprocess.run(['git', 'merge-base', '--is-ancestor', c, 'HEAD'], cwd=REPO, capture_output=True).returncode == 0
            for c in REQUIRED_ANCESTORS}


def check_registration(reg, runs, draws_spec, redraws, threshold_mm, relook, index_clear):
    """Every field of a held-out registration, unconditionally. Raises SystemExit on the first violation.
    Returns the recorded checks (ancestry included)."""
    from trimstack import palm_screen, policy
    name = reg['name']
    def need(ok, msg):
        if not ok:
            raise SystemExit(f'--heldout {name}: {msg}')
    need(reg['status'] == 'registered' and not reg['_spent'],
         f'registration is spent (status {reg["status"]!r}, registration.SPENT); only an unspent registration can run')
    need({(s, n) for s, n in runs} == {(s, n) for s in reg['slots'] for n in reg['engine_seeds']} and len(runs) == reg['n_runs'],
         f'runs must be the full grid {len(reg["slots"])} slots x engine seeds {reg["engine_seeds"]} ({reg["n_runs"]} runs)')
    need(draws_spec == 'heldout', 'draws must be the frozen list from its start (--draws heldout)')
    need(redraws == reg['redraws'], f'--redraws {redraws} differs from the registration ({reg["redraws"]})')
    need(threshold_mm == reg['threshold_mm'], f'--threshold-mm {threshold_mm} differs from the registration ({reg["threshold_mm"]})')
    need(bool(relook) is bool(reg['relook']), f'--relook is {"on" if relook else "missing"}; the registration has relook={reg["relook"]}')
    need(float(index_clear) == float(reg['index_clear']), f'--index-clear {index_clear} differs from the registration ({reg["index_clear"]})')
    need(reg['relook_max'] == (RELOOK_MAX if reg['relook'] else 0) and policy.RELOOK_MAX == RELOOK_MAX,
         f'relook_max: registration {reg["relook_max"]}, driver {RELOOK_MAX}, policy {policy.RELOOK_MAX}')
    need(palm_screen.N_FRAMES == reg['palm_n_frames'], f'palm_screen.N_FRAMES {palm_screen.N_FRAMES} != {reg["palm_n_frames"]}')
    need(all(reg[k] == v for k, v in ENGINE_SPEC.items()), f'engine spec {ENGINE_SPEC} differs from the registration')
    anc = ancestry()
    anc.update({c: subprocess.run(['git', 'merge-base', '--is-ancestor', c, 'HEAD'], cwd=REPO, capture_output=True).returncode == 0
                for c in reg['required_ancestors']})
    need(all(anc.values()), f'HEAD does not contain {[c[:8] for c, ok in anc.items() if not ok]}')
    blobs = regmod.blob_checks(reg)
    need(bool(blobs), 'registration pins no implementation blobs (pinned_blobs)')
    need(all(blobs.values()), f'gate-1 implementation files differ from the registration\'s pinned blobs: {[p for p, ok in blobs.items() if not ok]}')
    return dict(registration=reg['name'], registration_sha=reg['_sha'], ancestry=anc, ancestry_ok=True, pinned_blobs_ok=blobs,
                palm_n_frames=palm_screen.N_FRAMES, policy_relook_max=policy.RELOOK_MAX)


def preflight_slot(slot, store):
    """The engine's own pre-physics checks for a slot, without physics: inventory order and library hashes."""
    from trimstack.job import Inventory, ROOT, sha as jsha
    from trimstack.grasp_bench import hand_hash
    order = Inventory().next(slot)
    pid = order['part']
    lib = json.loads((store / 'libraries' / (pid + '.json')).read_text())
    db = Inventory()
    ok = (lib['part_id'] == pid and lib['mesh_sha256'] == jsha(ROOT / db.byid[pid]['visual'])
          and lib['hand_sha256'] == hand_hash(ROOT))
    if not ok:
        raise SystemExit(f'slot {slot}: library for {pid} does not match the release')
    return dict(slot=slot, part=pid, destination=order.get('destination'))


def mem_available_gb():
    for line in Path('/proc/meminfo').read_text().splitlines():
        if line.startswith('MemAvailable:'):
            return int(line.split()[1]) / 1048576.
    return 0.


_mem_lock = threading.Lock()


def wait_for_memory(min_gb, log):
    with _mem_lock:
        while mem_available_gb() < min_gb:
            log(f'waiting: MemAvailable {mem_available_gb():.1f} GB < {min_gb} GB')
            time.sleep(30)
        time.sleep(5)


def timed(cmd, env, cwd, log_path, time_path):
    """Run cmd under /usr/bin/time -v. Returns exit code, wall seconds and peak RSS (kB) of the largest process."""
    t0 = time.time()
    with open(log_path, 'x') as lf:
        p = subprocess.run(['/usr/bin/time', '-v', '-o', str(time_path)] + cmd, env=env, cwd=cwd, stdout=lf, stderr=subprocess.STDOUT)
    wall = time.time() - t0
    rss = None
    if Path(time_path).exists():
        m = re.search(r'Maximum resident set size \(kbytes\): (\d+)', Path(time_path).read_text())
        rss = int(m.group(1)) if m else None
    return p.returncode, round(wall, 1), rss


def assert_run(run, cal_json, slot, seed, relook=False, index_clear=0.):
    """Checks (d): the run used the calibrated wrist path, 4l, this attempt's calibration file and the planned
    gate-1 configuration (re-look and index clearance, checked both on and off). Returns failures."""
    bad = []
    def need(ok, msg):
        if not ok:
            bad.append(msg)
    cfg = json.loads((run / 'config.json').read_text())
    need(cfg.get('inhand_wrist') is True, 'config.inhand_wrist is not True')
    need(cfg.get('inhand_select') == '4l', 'config.inhand_select is not 4l')
    need(cfg.get('in_hand_cam') == 'wrist_cam', 'config.in_hand_cam is not wrist_cam')
    need(cfg.get('solver') == 'stick', 'config.solver is not stick')
    need(cfg.get('stock') is True and cfg.get('depth') is True, 'config is not stock+depth')
    need(cfg.get('seed') == seed and cfg.get('slot') == slot, 'config seed/slot differ from the plan')
    need(cfg.get('relook') is bool(relook), f'config.relook is {cfg.get("relook")!r}, plan {bool(relook)}')
    need(cfg.get('relook_max') == (RELOOK_MAX if relook else 0), f'config.relook_max is {cfg.get("relook_max")!r}')
    need(isinstance(cfg.get('index_clear'), (int, float)) and float(cfg['index_clear']) == float(index_clear),
         f'config.index_clear is {cfg.get("index_clear")!r}, plan {float(index_clear)}')
    need('insert_pull' not in cfg, 'config has dev flag insert_pull')
    need('shelf_regrasp' not in cfg, 'config has dev flag shelf_regrasp')
    oc = json.loads((run / 'order.json').read_text()).get('config', {})
    need(oc.get('relook') == cfg.get('relook') and oc.get('index_clear') == cfg.get('index_clear'),
         'order.json config relook/index_clear differ from config.json')
    order = json.loads((run / 'order.json').read_text())
    want = sha(cal_json)
    need(sha(run / 'inhand_calibration.json') == want, 'run inhand_calibration.json differs from the accepted calibration.json')
    need(order.get('inhand_wrist', {}).get('calibration_sha') == want, 'order.json calibration_sha differs from the accepted calibration')
    need(order.get('config', {}).get('inhand_select') == '4l', 'order.json config.inhand_select is not 4l')
    audit = json.loads((run / 'audit.json').read_text()) if (run / 'audit.json').exists() else {}
    need(audit.get('in_hand', {}).get('camera') == 'wrist_cam', 'audit in_hand.camera is not wrist_cam (or no hold)')
    need((run / 'result.json').exists(), 'result.json missing')
    return bad, dict(revision=cfg.get('revision'), calibration_sha=want, relook=cfg.get('relook'),
                     relook_max=cfg.get('relook_max'), index_clear=cfg.get('index_clear'))


def slot_key(slot):
    return int(slot[1:])


def killed_code(code):
    """A subprocess exit that is not a normal outcome of the step: a signal (negative, or >= 128 from a shell/time
    wrapper) or any code other than 0 and 1."""
    return code is None or code < 0 or code >= 128 or code not in (0, 1)


def signal_code(code):
    """The step ended by a signal (GNU time reports 128 + signal; Python reports a negative code)."""
    return code is not None and (code < 0 or code >= 128)


def orphan_pids(batch_dir, name):
    """PIDs of live processes from an earlier driver of this batch (cmdline names the batch dir or a run id of it)."""
    out = []
    for d in Path('/proc').iterdir():
        if not d.name.isdigit() or int(d.name) == os.getpid():
            continue
        try:
            cmd = (d / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue
        if str(batch_dir) in cmd or f' {name}-S' in cmd:
            out.append((int(d.name), cmd[:160]))
    return out


class Driver:
    def __init__(self, batch, opts):
        self.o = opts                         # threshold_mm, redraws, lanes, min_free_gb, heldout, revision
        self.store = Path(os.environ['TRIM_RUNS']).resolve()
        self.batch = self.store / 'heldout611' / batch
        self.name = batch
        env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1', MUJOCO_GL='egl',
                   PYTHONPATH=str(REPO))
        for k in STRIPPED_ENV:                # real git HEAD; only the planned gate-1 values reach the steps (set below)
            env.pop(k, None)
        env.update(gate1_env(opts['relook'], opts['index_clear']))
        self.env = env
        self.lock = threading.Lock()
        self.stop = None                      # integrity stop or signal: queued runs are recorded 'aborted', not run
        self.signal_stop = False              # True only when SIGINT/SIGTERM set the stop (rerun-eligible 'killed')
        self.ledger = self.store / 'heldout611' / 'ledger'

    def log(self, msg):
        with self.lock:
            print(f'[{utc()}] {msg}', flush=True)

    # ---------------------------------------------------------------- plan
    def make_plan(self, a, reg=None):
        from trimstack.inhand_study import SLOTS
        runs = []
        for spec in a.runs:
            slot, seed = spec.split(':'); seed = int(seed)
            if slot not in SLOTS:
                raise SystemExit(f'unknown slot {slot}')
            runs.append((slot, seed))
        if len(set(runs)) != len(runs):
            raise SystemExit('repeated run in --runs')
        runs.sort(key=lambda r: (r[1], slot_key(r[0])))          # pinned order: seed, then slot
        k = a.redraws + 1
        seeds = {s for _, s in runs}
        checks = None
        if not a.heldout:
            if reg is not None:
                raise SystemExit('--registration is only for --heldout plans')
            if a.draws == 'heldout':
                raise SystemExit("--draws heldout needs --heldout and --registration")
            draws = parse_draws(a.draws)
            if seeds & RESERVED_ENGINE_SEEDS:
                raise SystemExit(f'engine seeds {sorted(seeds & RESERVED_ENGINE_SEEDS)} are reserved for a held-out registration')
            bad = [d for d in draws if reserved_draw(d)]
            if bad:
                raise SystemExit(f'draws {bad[:5]} touch RESERVED_SEEDS of a registered held-out list')
        else:
            if reg is None:
                raise SystemExit('--heldout needs --registration FILE')
            checks = check_registration(reg, runs, a.draws, a.redraws, a.threshold_mm, a.relook, a.index_clear)
            draws = reg['_draws']
        if len(draws) < k * len(runs):
            raise SystemExit(f'need {k * len(runs)} draws for {len(runs)} runs with {a.redraws} redraws, got {len(draws)}')
        draws = draws[:k * len(runs)]
        if a.heldout and draws != reg['_draws'][:len(draws)]:
            raise SystemExit('--heldout draws must be the frozen list from its start (use --draws heldout)')
        all_seeds = [s for d in draws for s in seeds_of(d)]
        if len(set(all_seeds)) != len(all_seeds):
            raise SystemExit('draws share derived calibration seeds (draw + 1000 r); space them apart')
        rev = git_rev()
        from trimstack.palm_screen import N_FRAMES
        plan = [dict(index=i, slot=s, seed=n, draws=draws[i * k:(i + 1) * k]) for i, (s, n) in enumerate(runs)]
        return dict(schema='heldout611_driver_plan/3', created=utc(), simulation_only=True, heldout=bool(a.heldout),
                    batch=self.name, revision=rev, worktree_dirty=git_dirty(), repo=str(REPO), store=str(self.store),
                    threshold_mm=a.threshold_mm, redraws=a.redraws,
                    registration=(dict(name=reg['name'], path=regmod.KNOWN[reg['name']][0], sha=reg['_sha'],
                                       engine_seeds=reg['engine_seeds'], slots=reg['slots']) if reg else None),
                    registration_checks=checks, ancestry=checks['ancestry'] if checks else ancestry(),
                    reserved_registrations={n: r['_sha'] for n, r in REGISTRATIONS.items()},
                    frame_seed_rule=f'{FRAME_SEED_BASE} + 2*draw',
                    heldout_draws_sha=reg['draws_sha'] if reg else HELDOUT_FILE_SHA, palm_n_frames=N_FRAMES,
                    solver='stick', inhand_select='4l', inhand_wrist=True,
                    relook=bool(a.relook), relook_max=RELOOK_MAX if a.relook else 0, index_clear=float(a.index_clear),
                    engine_env={kk: gate1_env(a.relook, a.index_clear).get(kk) for kk in STRIPPED_ENV},
                    stripped_env_knobs=list(STRIPPED_ENV),
                    order_rule='runs sorted by engine seed, then slot number', draw_rule='run i uses draws[i*(R+1):(i+1)*(R+1)]',
                    attempt_rule='attempt 1 is primary; a run killed before its final record (or by a signal) may be '
                                 'rerun once as attempt 2 with identical inputs, reported as sensitivity',
                    engine_cmd=' '.join(f'{k}={v}' for k, v in gate1_env(a.relook, a.index_clear).items()) +
                               ' python -m trimstack.engine --slot S --seed N --stock --solver stick --inhand-wrist '
                               '--inhand-calibration CAL/calibration.json --inhand-select 4l --id ID',
                    runs=plan)

    # ---------------------------------------------------------------- records
    def rec_name(self, item, attempt, kind=''):
        return self.batch / 'records' / f'{item["slot"]}-s{item["seed"]}-a{attempt}{kind}.json'

    def state(self, item):
        """Per planned run: which attempts have a started and a final record, and whether attempt 1 was killed."""
        out = {}
        for att in (1, 2):
            fin = self.rec_name(item, att)
            killed, bad = False, False
            if fin.exists():
                try:
                    killed = bool(json.loads(fin.read_text()).get('killed'))
                except Exception:
                    bad = True
            out[att] = dict(started=self.rec_name(item, att, '.started').exists(), final=fin.exists(), killed=killed,
                            unreadable=bad)
        return out

    def ledger_take(self, item, attempt):
        """Exclusive ledger entries for this run, taken right after its started record is written.
        Recoverable: an entry already held by this batch's attempt 1 of the same run (crash between entries) is accepted;
        an entry held by anything else is an integrity failure. Attempt 2 also (re)takes any missing attempt-1 entry."""
        self.ledger.mkdir(parents=True, exist_ok=True)
        mine1 = f'{self.name} a1 {item["slot"]}-s{item["seed"]} '
        a1_names = self.ledger_names(item, 1)
        names = a1_names + (self.ledger_names(item, 2) if attempt == 2 else [])
        taken = []
        for n in names:
            p = self.ledger / n
            if not p.exists():
                continue
            if n in a1_names and p.read_text().startswith(mine1):
                continue
            taken.append(n)
        if taken:
            raise SystemExit(f'integrity: ledger entries already taken: {taken}')
        for n in names:
            p = self.ledger / n
            if p.exists():
                continue
            tag = (mine1 if n in a1_names else f'{self.name} a{attempt} {item["slot"]}-s{item["seed"]} ') + utc() + '\n'
            with p.open('x') as f:
                f.write(tag)
        return names

    @staticmethod
    def ledger_names(item, attempt):
        if attempt == 1:
            return [f'seed{item["slot"]}-{item["seed"]}'] + [f'draw{d}' for d in item['draws']]
        return [f'seed{item["slot"]}-{item["seed"]}.a2']

    def ledger_conflicts(self, todo):
        """Entries a todo run would need that are held by anything other than this batch's attempt 1 of that run."""
        bad = []
        for item, att in todo:
            mine1 = f'{self.name} a1 {item["slot"]}-s{item["seed"]} '
            a1_names = self.ledger_names(item, 1)
            for n in a1_names + (self.ledger_names(item, 2) if att == 2 else []):
                p = self.ledger / n
                if p.exists() and not (n in a1_names and p.read_text().startswith(mine1)):
                    bad.append(n)
        return bad

    def check_tree(self):
        rev, dirty = git_rev(), git_dirty()
        if rev != self.o['revision'] or dirty:
            raise SystemExit(f'worktree changed since the plan (HEAD {rev[:8]}, dirty={dirty}); integrity stop')

    def one(self, item, attempt=1):
        """Never loses a run. Not started because of a stop: an 'aborted' record (not final; resumable)."""
        rec = dict(schema='heldout611_run/2', batch=self.name, slot=item['slot'], seed=item['seed'], plan_index=item['index'],
                   attempt=attempt, draw_block=item['draws'], threshold_mm=self.o['threshold_mm'], draws_tried=[],
                   status=None, palm_rejects=0, calibration_failures=0, palm_errors=0)
        if self.stop:
            return self.abort(item, attempt, rec, f'not started: {self.stop}')
        try:
            return self._one(item, rec, attempt)
        except BaseException as exc:          # noqa: BLE001 - recorded, never swallowed silently
            import traceback
            if isinstance(exc, KeyboardInterrupt):
                self.signal_stop = True
            if isinstance(exc, (SystemExit, KeyboardInterrupt)) and not self.stop:
                self.stop = f'{type(exc).__name__}: {exc}'
            msg = f'{type(exc).__name__}: {exc}'
            if not rec.get('_started_here'):
                # Failed before the started record (tree check, ledger): nothing consumed; not final, resumable.
                self.stop = self.stop or f'pre-start failure: {msg}'
                return self.abort(item, attempt, rec, f'pre-start failure: {msg}')
            kind = 'killed by signal' if isinstance(exc, KeyboardInterrupt) else 'integrity' if isinstance(exc, SystemExit) else 'driver exception'
            rec.update(status='FAILED', failures=rec.get('failures', []) + [f'{kind}: {msg}'],
                       traceback=traceback.format_exc()[-4000:], ended=utc())
            if isinstance(exc, KeyboardInterrupt) or (self.signal_stop and not isinstance(exc, SystemExit)):
                rec['killed'] = True              # signal stop mid-run: eligible for one labelled rerun
            self.counters(rec)
            self.log(f"{item['slot']} s{item['seed']} a{attempt}: FAILED by exception {msg}")
            rec.pop('_started_here', None)
            if not self.rec_name(item, attempt).exists():
                write_new(self.rec_name(item, attempt), rec)
            return rec

    def stopped(self, item, rec, attempt, where):
        """Stop flag seen mid-run: rerun-eligible ('killed') only if a signal set it; otherwise an integrity failure."""
        if self.signal_stop:
            rec.update(killed=True, failures=[f'killed by signal: stopped {where} ({self.stop})'])
        else:
            rec.update(failures=[f'integrity: stopped {where} ({self.stop})'])
        return self.finish(item, rec, attempt, None)

    def step_stop(self, item, rec, attempt, tr, step, code):
        """A step ended by a signal (rerun-eligible) or by an unexpected exit code (integrity, not rerun)."""
        if signal_code(code):
            tr['outcome'] = f'{step} killed by signal (exit {code})'
            rec.update(killed=True, failures=[tr['outcome']])
        else:
            tr['outcome'] = f'integrity: {step} exit {code}'
            rec.update(failures=[tr['outcome']])
        return self.finish(item, rec, attempt, None)

    def abort(self, item, attempt, rec, reason):
        rec = {k: v for k, v in rec.items() if not k.startswith('_')}
        rec.update(status='ABORTED', reason=reason, at=utc())
        n = 0
        while self.rec_name(item, attempt, f'.aborted{n}').exists():
            n += 1
        write_new(self.rec_name(item, attempt, f'.aborted{n}'), rec)
        self.log(f"{item['slot']} s{item['seed']} a{attempt}: ABORTED ({reason})")
        return rec

    @staticmethod
    def counters(rec):
        for k, lab in (('palm_rejects', 'palm reject'), ('calibration_failures', 'calibration QA failed'), ('palm_errors', 'palm screen error')):
            rec[k] = sum(1 for t in rec['draws_tried'] if t.get('outcome') == lab)

    def _one(self, item, rec, attempt):
        o, slot, seed = self.o, item['slot'], item['seed']
        logs = self.batch / 'logs' / f'a{attempt}'
        logs.mkdir(parents=True, exist_ok=True)
        calroot = self.batch / ('cal' if attempt == 1 else f'cal-a{attempt}')
        self.check_tree()
        rec.update(status='STARTED', started=utc(), ledger=self.ledger_names(item, 1) + (self.ledger_names(item, 2) if attempt == 2 else []))
        write_new(self.rec_name(item, attempt, '.started'), rec)
        rec['_started_here'] = True
        self.ledger_take(item, attempt)
        accepted = None
        for draw in item['draws']:
            if self.stop:
                return self.stopped(item, rec, attempt, f'before draw {draw}')
            cal = calroot / f'draw{draw}'
            if cal.exists():
                raise SystemExit(f'{cal} exists: a draw is never reused')
            tr = dict(draw=draw, cal_dir=str(cal), frame_seed=frame_seed(draw))
            rec['draws_tried'].append(tr)
            wait_for_memory(o['min_free_gb'], self.log)
            code, wall, rss = timed([PY, '-B', '-m', 'trimstack.inhand_calibration', str(cal), str(draw)], self.env, REPO,
                                    logs / f'cal-{draw}.log', logs / f'cal-{draw}.time')
            tr['calibration'] = dict(exit=code, wall_s=wall, peak_rss_kb=rss, ok=code == 0 and (cal / 'calibration.json').exists())
            if killed_code(code):
                return self.step_stop(item, rec, attempt, tr, 'calibration', code)
            if not tr['calibration']['ok']:
                tr['outcome'] = 'calibration QA failed'
                self.log(f'{slot} s{seed} draw {draw}: calibration QA failed'); continue
            out = cal / 'palm_screen.json'
            code, wall, rss = timed([PY, '-B', '-m', 'trimstack.palm_screen', str(cal), str(tr['frame_seed']),
                                     '--threshold-mm', str(o['threshold_mm']), '--n-frames', str(o['palm_n_frames']),
                                     '--out', str(out)], self.env, REPO,
                                    logs / f'palm-{draw}.log', logs / f'palm-{draw}.time')
            tr['palm'] = dict(exit=code, wall_s=wall, peak_rss_kb=rss, result=str(out))
            if killed_code(code):
                return self.step_stop(item, rec, attempt, tr, 'palm screen', code)
            if code != 0 or not out.exists():
                tr['outcome'] = 'palm screen error'
                self.log(f'{slot} s{seed} draw {draw}: palm screen error'); continue
            res = json.loads(out.read_text())
            if res.get('policy_inputs_only') is not True:
                raise SystemExit('palm screen result is not marked policy_inputs_only')
            dec = res['decision']
            tr['palm'].update(beta_hat_mm=finite(res['beta_hat_mm']), n_accepted=res['n_accepted'], n_frames=res['n_frames'],
                              accept=dec['accept'], reason=dec['reason'], calibration_sha=res['calibration_sha'])
            tr['outcome'] = 'accepted' if dec['accept'] else 'palm reject'
            self.log(f'{slot} s{seed} a{attempt} draw {draw}: beta_hat {res["beta_hat_mm"]} ({res["n_accepted"]}/{res["n_frames"]}) -> {tr["outcome"]}')
            write_new(cal / 'palm_decision.json', dict(draw=draw, decision=dec, decided=utc()))
            code, _, _ = timed([PY, '-B', '-m', 'trimstack.palm_screen', str(cal), str(tr['frame_seed']), '--truth-from', str(out)],
                               self.env, REPO, logs / f'truth-{draw}.log', logs / f'truth-{draw}.time')
            tr['truth_report'] = dict(path=str(cal / 'palm_screen_eval.json'), exit=code, note='evaluator only; not read by the driver')
            if killed_code(code):
                return self.step_stop(item, rec, attempt, tr, 'truth report', code)
            if dec['accept']:
                accepted = tr; break
        if accepted is None:
            rec['failures'] = ['no accepted calibration draw within the redraw limit']
            return self.finish(item, rec, attempt, None)
        rid = f'{self.name}-{slot}-s{seed}-d{accepted["draw"]}' + ('' if attempt == 1 else f'-a{attempt}')
        if not re.fullmatch('[a-zA-Z0-9_-]{1,65}', rid) or (self.store / rid).exists():
            raise SystemExit(f'run id {rid} is invalid or taken')
        cal_json = Path(accepted['cal_dir']) / 'calibration.json'
        rec.update(run_id=rid, run_dir=str(self.store / rid), accepted_draw=accepted['draw'], calibration_json=str(cal_json),
                   calibration_sha=sha(cal_json))
        if accepted['palm']['calibration_sha'] != rec['calibration_sha']:
            raise SystemExit(f'{cal_json} changed after the palm screen')
        cmd = [PY, '-B', '-m', 'trimstack.engine', '--slot', slot, '--seed', str(seed), '--stock', '--solver', 'stick',
               '--inhand-wrist', '--inhand-calibration', str(cal_json), '--inhand-select', '4l', '--id', rid]
        rec['engine_cmd'] = cmd
        rec['engine_env'] = {k: self.env.get(k) for k in STRIPPED_ENV}     # null = removed from the caller's environment
        wait_for_memory(o['min_free_gb'], self.log)
        if self.stop:
            return self.stopped(item, rec, attempt, 'before the engine')
        self.check_tree()
        self.log(f'{rid}: engine start')
        code, wall, rss = timed(cmd, self.env, REPO, logs / f'{rid}.log', logs / f'{rid}.time')
        run = self.store / rid
        st = json.loads((run / 'state.json').read_text()) if (run / 'state.json').exists() else {}
        rec['engine'] = dict(exit=code, wall_s=wall, peak_rss_kb=rss, state=st.get('state'), reason=st.get('reason'),
                             phase=st.get('phase'))
        self.log(f'{rid}: engine exit {code} state {st.get("state")} ({wall} s, {rss} kB)')
        failures = []
        if code != 0 or st.get('state') == 'error':
            failures.append(f'engine exit {code}, state {st.get("state")}')
            if signal_code(code):
                rec['killed'] = True
        if (run / 'config.json').exists() and (run / 'order.json').exists():
            try:
                bad, info = assert_run(run, cal_json, slot, seed, o['relook'], o['index_clear'])
            except Exception as exc:
                bad, info = [f'assertion check error: {type(exc).__name__}: {exc}'], {}
            rec['assertions'] = dict(passed=not bad, failures=bad, **info)
            failures += bad
        else:
            rec['assertions'] = dict(passed=False, failures=['config.json or order.json missing'])
            failures.append('config.json or order.json missing')
        if (run / 'bus.npz').exists() and (run / 'order.json').exists():
            out = self.batch / 'replay' / f'{rid}.json'; out.parent.mkdir(parents=True, exist_ok=True)
            code, wall, rss = timed([PY, '-B', '-m', 'trimstack.sensor_replay', rid, '--out', str(out)], self.env, REPO,
                                    logs / f'replay-{rid}.log', logs / f'replay-{rid}.time')
            rp = dict(exit=code, wall_s=wall, peak_rss_kb=rss, path=str(out))
            if out.exists() and json.loads(out.read_text()).get('trials'):
                t = json.loads(out.read_text())['trials'][0]
                rp.update(exact=t['exact'], hold_exact=t['hold_exact'], different_commands=t['different_commands'],
                          hold_frames=t['hold_frames'], hold_checked=t['hold_checked'], ticks=t['ticks'])
            else:
                rp.update(exact=False, different_commands=None, error='replay wrote no record')
            rec['replay'] = rp
            self.log(f'{rid}: replay exact={rp.get("exact")} differing commands={rp.get("different_commands")}')
            if not rp.get('exact') or code != 0:
                failures.append(f'replay not exact or boundary checks failed (exit {code})')
        else:
            rec['replay'] = dict(exact=False, different_commands=None, error='no bus.npz to replay')
            failures.append('no replay')
        rec['failures'] = failures
        return self.finish(item, rec, attempt, rid)

    def finish(self, item, rec, attempt, rid):
        self.counters(rec)
        rec.pop('_started_here', None)
        rec.update(status='FAILED' if rec.get('failures') else 'OK', ended=utc())
        rec.setdefault('run_id', rid)
        write_new(self.rec_name(item, attempt), rec)
        return rec


def take_lock(drv):
    """One driver process per batch, held for the process lifetime (the open file is returned and kept)."""
    import fcntl
    drv.batch.mkdir(parents=True, exist_ok=True)
    lockf = open(drv.batch / 'driver.lock', 'a')
    try:
        fcntl.flock(lockf, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit(f'another driver holds {drv.batch / "driver.lock"}')
    return lockf


def git_rev():
    return subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=REPO, text=True).strip()


def git_dirty():
    return bool(subprocess.check_output(['git', 'status', '--porcelain'], cwd=REPO, text=True).strip())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--batch', help='batch name (new plan)')
    ap.add_argument('--runs', nargs='+', help='SLOT:SEED, e.g. S13:0 (new plan; order is pinned by seed then slot)')
    ap.add_argument('--draws', help="calibration draws, e.g. 70100-70108 or 70100,70101; 'heldout' = frozen list")
    ap.add_argument('--threshold-mm', type=float)
    ap.add_argument('--redraws', type=int, default=2)
    ap.add_argument('--heldout', action='store_true', help='a held-out plan: needs --registration, enforced in full')
    ap.add_argument('--registration', help='held-out registration JSON (validation/december/heldout_v2/registration.json)')
    ap.add_argument('--resume', help='PLANFILE: run only planned runs without a final record (original blocks)')
    ap.add_argument('--lanes', type=int, default=1)
    ap.add_argument('--min-free-gb', type=float, default=18., help='MemAvailable needed before each sim (12 GB reserve + one sim)')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--relook', action='store_true', help='gate-1 Amendment 8 re-look: TRIM_RELOOK=1 (new plan only)')
    ap.add_argument('--index-clear', type=float, default=0., metavar='M',
                    help='gate-1 Amendment 7 index clearance in metres: TRIM_INDEX_CLEAR_DEV=M (new plan only; 0 = off)')
    a = ap.parse_args()
    if not 1 <= a.lanes <= MAX_LANES:
        raise SystemExit(f'lanes must be 1..{MAX_LANES}')
    if a.resume:
        planfile = Path(a.resume).resolve()
        head = json.loads(planfile.read_text())
        if head.get('schema') not in ('heldout611_driver_plan/2', 'heldout611_driver_plan/3'):
            raise SystemExit('not a plan file of this driver')
        if a.relook or a.index_clear != 0. or a.registration or a.heldout:
            raise SystemExit('--relook/--index-clear/--registration/--heldout are fixed by the plan; a resume takes them from plan.json')
        if head['heldout']:
            if not head.get('registration'):
                raise SystemExit('legacy held-out plan without a registration (heldout611 is spent); not resumed')
            reg = regmod.load(head['registration']['name'])
            if reg['_sha'] != head['registration']['sha'] or head['heldout_draws_sha'] != reg['draws_sha']:
                raise SystemExit('plan was made with another registration or held-out list')
            check_registration(reg, [(r['slot'], r['seed']) for r in head['runs']], 'heldout', head['redraws'],
                               head['threshold_mm'], head.get('relook'), head.get('index_clear'))
            if [d for r in sorted(head['runs'], key=lambda r: r['index']) for d in r['draws']] != reg['_draws'][:reg['block'] * len(head['runs'])]:
                raise SystemExit('plan draws are not the registered frozen list')
            want_env = {k: gate1_env(reg['relook'], reg['index_clear']).get(k) for k in STRIPPED_ENV}
            if (head.get('palm_n_frames') != reg['palm_n_frames'] or head.get('engine_env') != want_env
                    or head.get('solver') != reg['solver'] or head.get('inhand_select') != reg['inhand_select']
                    or head.get('relook_max') != reg['relook_max']):
                raise SystemExit('plan palm_n_frames/engine_env/solver/inhand_select/relook_max differ from the registration')
        else:
            if {r['seed'] for r in head['runs']} & RESERVED_ENGINE_SEEDS or any(reserved_draw(d) for r in head['runs'] for d in r['draws']):
                raise SystemExit('plan uses engine seeds or draws reserved for a held-out registration')
        drv = Driver(head['batch'], dict(threshold_mm=head['threshold_mm'], redraws=head['redraws'], lanes=a.lanes,
                                         min_free_gb=a.min_free_gb, heldout=head['heldout'], revision=head['revision'],
                                         relook=bool(head.get('relook', False)), index_clear=float(head.get('index_clear', 0.)),
                                         palm_n_frames=int(head.get('palm_n_frames', 12))))
        if planfile != (drv.batch / 'plan.json').resolve():
            raise SystemExit('the plan file must be BATCH/plan.json of its own batch')
        lockf = take_lock(drv)                                    # before reading any run state
        todo = []
        for item in head['runs']:
            stt = drv.state(item)
            if stt[1]['unreadable'] or stt[2]['unreadable']:
                print(f'{item["slot"]}:{item["seed"]}: unreadable final record; not resumed (inspect by hand)', flush=True)
                continue
            killed1 = (stt[1]['started'] and not stt[1]['final']) or stt[1]['killed']
            if not stt[1]['started'] and not stt[1]['final']:
                todo.append((item, 1))                                  # never started (aborted or not reached)
            elif killed1 and not stt[2]['started']:
                todo.append((item, 2))                                  # killed: one labelled rerun, identical inputs
            elif killed1:
                print(f'{item["slot"]}:{item["seed"]}: attempt 2 already started; no third attempt', flush=True)
        print(f'resume {head["batch"]}: {len(todo)} of {len(head["runs"])} planned runs to start: '
              + ', '.join(f'{i["slot"]}:{i["seed"]}/a{t}' for i, t in todo), flush=True)
        if a.dry_run:
            return
    else:
        if not (a.batch and a.runs and a.draws and a.threshold_mm is not None):
            raise SystemExit('a new plan needs --batch, --runs, --draws and --threshold-mm')
        if not re.fullmatch('[a-zA-Z0-9_]{1,24}', a.batch) or a.redraws < 0:
            raise SystemExit('bad batch name or redraws')
        if not (0. <= a.index_clear <= .02):
            raise SystemExit('--index-clear must be 0 to 0.02 m')
        if bool(a.heldout) != bool(a.registration):
            raise SystemExit('--heldout and --registration go together')
        reg = regmod.load(a.registration) if a.registration else None
        from trimstack.palm_screen import N_FRAMES
        drv = Driver(a.batch, dict(threshold_mm=a.threshold_mm, redraws=a.redraws, lanes=a.lanes, min_free_gb=a.min_free_gb,
                                   heldout=a.heldout, revision=None, relook=a.relook, index_clear=a.index_clear,
                                   palm_n_frames=N_FRAMES))
        if not (drv.store / 'libraries').is_dir():
            raise SystemExit('TRIM_RUNS has no libraries/ (copy them as batch.sh does)')
        head = drv.make_plan(a, reg)
        head['slot_preflight'] = [preflight_slot(s, drv.store) for s in sorted({p['slot'] for p in head['runs']}, key=slot_key)]
        if a.dry_run:
            print(json.dumps(head, indent=1))
            print(f'{len(head["runs"])} runs; slots preflighted: {len(head["slot_preflight"])}')
            for p in head['runs']:
                print(f"run {p['index']}: slot {p['slot']} seed {p['seed']} draws {p['draws']}")
            return
        if head['worktree_dirty']:
            raise SystemExit('runs need a clean worktree (commit first)')
        if (drv.batch / 'plan.json').exists():
            raise SystemExit('batch already has a plan; use --resume BATCH/plan.json')
        conflicts = drv.ledger_conflicts([(item, 1) for item in head['runs']])
        if conflicts:
            raise SystemExit(f'ledger entries already taken: {conflicts[:6]}')
        (drv.batch / 'records').mkdir(parents=True, exist_ok=True)
        lockf = take_lock(drv)
        write_new(drv.batch / 'plan.json', head)                  # written once
        drv.o['revision'] = head['revision']
        todo = [(item, 1) for item in head['runs']]
    if not (drv.store / 'libraries').is_dir():
        raise SystemExit('TRIM_RUNS has no libraries/')
    drv.check_tree()
    orphans = orphan_pids(drv.batch, drv.name)
    if orphans:
        print(f'WARNING: {len(orphans)} live process(es) from an earlier driver of this batch (not killed):', flush=True)
        for pid, cmd in orphans:
            print(f'  pid {pid}: {cmd}', flush=True)
    if a.resume:
        conflicts = drv.ledger_conflicts(todo)
        if conflicts:
            raise SystemExit(f'ledger entries already taken: {conflicts[:6]}')

    def on_signal(signum, frame):
        drv.signal_stop = True
        drv.stop = drv.stop or f'signal {signal.Signals(signum).name}'
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    with ThreadPoolExecutor(max_workers=drv.o['lanes']) as ex:
        futs = [ex.submit(drv.one, item, att) for item, att in todo]
        recs = []
        for f in futs:
            while True:
                try:
                    recs.append(f.result()); break
                except KeyboardInterrupt:
                    drv.signal_stop = True
                    drv.stop = drv.stop or 'KeyboardInterrupt'   # queued runs record 'aborted'; running ones finish
    if drv.stop:
        print(f'STOPPED: {drv.stop}', flush=True)
    print(json.dumps([dict(slot=r['slot'], seed=r['seed'], attempt=r['attempt'], status=r['status'], run_id=r.get('run_id'))
                      for r in recs], indent=1))
    if any(r['status'] != 'OK' for r in recs):
        sys.exit(1)


if __name__ == '__main__':
    main()
