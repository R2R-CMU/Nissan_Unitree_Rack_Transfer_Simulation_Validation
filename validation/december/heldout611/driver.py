"""Driver for the wrist in-hand path with per-run calibration and the palm gross-bias screen (dev, simulation only).

Per planned run (engine seed, slot), in plan order:
  (a) calibration: python -m trimstack.inhand_calibration CAL DRAW, with DRAW from the run's draw block;
  (b) palm screen (trimstack.palm_screen, policy inputs only) with threshold T. beta_hat > T, no accepted frame or a
      non-finite statistic is a reject; a calibration QA failure also consumes the draw. At most R redraws
      (R + 1 draws per run). A run with no accepted draw is recorded as FAILED, never skipped.
      The evaluator-only truth report is written after the decision is recorded and is never read here.
  (c) engine, exactly as /tmp/inhand_dev/batch.sh: python -m trimstack.engine --slot S --seed N --stock --solver stick
      --inhand-wrist --inhand-calibration CAL/calibration.json --inhand-select 4l --id ID
  (d) assertions from the run folder: config (wrist path, wrist_cam, 4l, stick, stock, seed, slot), order.json
      calibration_sha == sha(run/inhand_calibration.json) == sha(CAL/calibration.json), audit in_hand camera, result.json;
  (e) exact sensor replay (python -m trimstack.sensor_replay ID --out ...), differing-command count recorded;
  (f) per-run record JSON (opened exclusively, never overwritten).

Draw allocation (independent of lane timing): run i of the plan gets the fixed block draws[i*(R+1) : (i+1)*(R+1)] and
uses it in order. Palm frame seed of a draw: 3,000,000 + 2*draw (even; its bootstrap seed +1 is odd, so it never equals
another draw's frame seed), recorded per attempt.

Reserved for the held-out test: engine seeds 611-615, the frozen draw list heldout_draws.json (sha pinned below) and
RESERVED_SEEDS = every derived calibration seed (d+1000r, d+1000r+7, r=0..2) and palm seed (3,000,000+2d, +1) of those
draws. Without --heldout, any engine seed in 611-615 or any draw whose derived or palm seeds meet RESERVED_SEEDS is
refused. With --heldout, engine seeds must be in 611-615 and draws come from the list (--draws heldout takes them in
list order); every held-out seed/slot and draw is written to a store-level ledger with exclusive creates.

Robustness: a 'started' record is written before the engine starts, every step is wrapped, and a final record (OK or
FAILED with the reason) is always written.

Usage: python -B validation/december/heldout611/driver.py --batch NAME --runs S13:0 [S19:1 ...] --draws 70100-70102
           --threshold-mm 4.94 [--redraws 2] [--lanes 1] [--dry-run] [--heldout]
Env as in the study plan (TRIM_ROOT, TRIM_MODELS, TRIM_RUNS, MUJOCO_GL=egl, OMP_NUM_THREADS=1). TRIM_RUNS must hold libraries/.
"""
import argparse, hashlib, json, math, os, re, subprocess, sys, threading, time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
PY = sys.executable
sys.path.insert(0, str(REPO))
HELDOUT_SEEDS = set(range(611, 616))
HELDOUT_FILE = Path(__file__).with_name('heldout_draws.json')
HELDOUT_FILE_SHA = '565e6547a43b58df479a052ff56893df083ffe633ac400791842cefe08961dcf'
CAL_ATTEMPTS = 3                  # inhand_calibration.MAX_ATTEMPTS: seeds draw + 1000 r (+7 for the bootstrap)
FRAME_SEED_BASE = 3_000_000
MAX_LANES = 2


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


HELDOUT_DRAWS = load_heldout_draws()
RESERVED_SEEDS = frozenset(s for d in HELDOUT_DRAWS for s in seeds_of(d))


def reserved_draw(d):
    return bool(set(seeds_of(d)) & RESERVED_SEEDS)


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


def assert_run(run, cal_json, slot, seed):
    """Checks (d): the run used the calibrated wrist path, 4l and this attempt's calibration file. Returns failures."""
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
    order = json.loads((run / 'order.json').read_text())
    want = sha(cal_json)
    need(sha(run / 'inhand_calibration.json') == want, 'run inhand_calibration.json differs from the accepted calibration.json')
    need(order.get('inhand_wrist', {}).get('calibration_sha') == want, 'order.json calibration_sha differs from the accepted calibration')
    need(order.get('config', {}).get('inhand_select') == '4l', 'order.json config.inhand_select is not 4l')
    audit = json.loads((run / 'audit.json').read_text()) if (run / 'audit.json').exists() else {}
    need(audit.get('in_hand', {}).get('camera') == 'wrist_cam', 'audit in_hand.camera is not wrist_cam (or no hold)')
    need((run / 'result.json').exists(), 'result.json missing')
    return bad, dict(revision=cfg.get('revision'), calibration_sha=want)


class Driver:
    def __init__(self, a):
        self.a = a
        self.store = Path(os.environ['TRIM_RUNS']).resolve()
        self.batch = self.store / 'heldout611' / a.batch
        self.env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1', MUJOCO_GL='egl',
                        PYTHONPATH=str(REPO))
        self.lock = threading.Lock()
        self.stop = None                      # set by an integrity stop or an interrupt; queued runs are then not run
        self.ledger = self.store / 'heldout611' / 'heldout_ledger'

    def next_heldout_index(self):
        """Index in the frozen list after the last ledgered held-out draw (draws are used in list order)."""
        used = {int(p.name[4:]) for p in self.ledger.glob('draw*')} if self.ledger.is_dir() else set()
        idx = [i for i, d in enumerate(HELDOUT_DRAWS) if d in used]
        return max(idx) + 1 if idx else 0

    def log(self, msg):
        with self.lock:
            print(f'[{utc()}] {msg}', flush=True)

    def plan(self):
        a = self.a
        from trimstack.inhand_study import SLOTS
        runs = []
        for spec in a.runs:
            slot, seed = spec.split(':'); seed = int(seed)
            if slot not in SLOTS:
                raise SystemExit(f'unknown slot {slot}')
            runs.append((slot, seed))
        if len(set(runs)) != len(runs):
            raise SystemExit('repeated run in --runs')
        k = a.redraws + 1
        if a.draws == 'heldout':
            i0 = self.next_heldout_index()
            draws = HELDOUT_DRAWS[i0:i0 + k * len(runs)]
        else:
            draws = parse_draws(a.draws)
        if len(draws) < k * len(runs):
            raise SystemExit(f'need {k * len(runs)} draws for {len(runs)} runs with {a.redraws} redraws, got {len(draws)}')
        seeds = {s for _, s in runs}
        if not a.heldout:
            if seeds & HELDOUT_SEEDS:
                raise SystemExit('engine seeds 611-615 are reserved for the held-out test (use --heldout)')
            bad = [d for d in draws if reserved_draw(d)]
            if bad:
                raise SystemExit(f'draws {bad[:5]} touch RESERVED_SEEDS of the held-out list (use --heldout)')
        else:
            if not seeds <= HELDOUT_SEEDS:
                raise SystemExit('--heldout runs must use engine seeds 611-615')
            i0 = self.next_heldout_index()
            if draws != HELDOUT_DRAWS[i0:i0 + len(draws)] or len(draws) < k * len(runs):
                raise SystemExit(f'--heldout draws must be the next unused stretch of heldout_draws.json, from index {i0}')
        all_seeds = [s for d in draws for s in seeds_of(d)]
        if len(set(all_seeds)) != len(all_seeds):
            raise SystemExit('draws share derived calibration seeds (draw + 1000 r); space them apart')
        plan = [dict(index=i, slot=s, seed=n, draws=draws[i * k:(i + 1) * k]) for i, (s, n) in enumerate(runs)]
        return plan

    def header(self, plan):
        rev = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=REPO, text=True).strip()
        dirty = subprocess.check_output(['git', 'status', '--porcelain'], cwd=REPO, text=True).strip()
        return dict(schema='heldout611_driver_plan/1', created=utc(), simulation_only=True, heldout=bool(self.a.heldout),
                    revision=rev, worktree_dirty=bool(dirty), repo=str(REPO), store=str(self.store),
                    threshold_mm=self.a.threshold_mm, redraws=self.a.redraws, lanes=self.a.lanes,
                    frame_seed_rule=f'{FRAME_SEED_BASE} + 2*draw', heldout_draws_sha=HELDOUT_FILE_SHA, draw_rule='run i uses draws[i*(R+1):(i+1)*(R+1)] in order',
                    engine_cmd='python -m trimstack.engine --slot S --seed N --stock --solver stick --inhand-wrist '
                               '--inhand-calibration CAL/calibration.json --inhand-select 4l --id ID',
                    id_rule=f'{self.a.batch}-SLOT-sSEED-dDRAW (+ -rN if taken)', runs=plan)

    def run_id(self, slot, seed, draw):
        base = f'{self.a.batch}-{slot}-s{seed}-d{draw}'
        rid, n = base, 1
        while (self.store / rid).exists() or (self.batch / 'records' / f'{rid}.json').exists():
            rid = f'{base}-r{n}'; n += 1
        if not re.fullmatch('[a-zA-Z0-9_-]{1,65}', rid):
            raise SystemExit(f'bad run id {rid}')
        return rid

    def one(self, item):
        """Never loses a run: any exception becomes a FAILED final record with the reason."""
        rec = dict(schema='heldout611_run/1', slot=item['slot'], seed=item['seed'], plan_index=item['index'],
                   draw_block=item['draws'], threshold_mm=self.a.threshold_mm, started=utc(), draws_tried=[], status=None)
        try:
            if self.stop:
                raise RuntimeError(f'aborted before start: {self.stop}')
            return self._one(item, rec)
        except BaseException as exc:          # noqa: BLE001 - recorded, never swallowed silently
            import traceback
            if isinstance(exc, (SystemExit, KeyboardInterrupt)) and not self.stop:
                self.stop = f'{type(exc).__name__}: {exc}'   # integrity stop: no further run starts
            rec.update(status='FAILED', failures=rec.get('failures', []) + [f'driver exception: {type(exc).__name__}: {exc}'],
                       traceback=traceback.format_exc()[-4000:], ended=utc())
            self.log(f"{item['slot']} s{item['seed']}: FAILED by exception {type(exc).__name__}: {exc}")
            rid = rec.get('run_id') or self.run_id(item['slot'], item['seed'], 'err')
            for k in ('palm_rejects', 'calibration_failures', 'palm_errors'):
                rec.setdefault(k, 0)
            try:
                write_new(self.batch / 'records' / f'{rid}.json', rec)
            except FileExistsError:
                write_new(self.batch / 'records' / f'{rid}-exc-{int(time.time())}.json', rec)
            return rec

    def _one(self, item, rec):
        a, slot, seed = self.a, item['slot'], item['seed']
        logs = self.batch / 'logs'
        accepted = None
        for draw in item['draws']:
            cal = self.batch / 'cal' / f'draw{draw}'
            if cal.exists():
                raise SystemExit(f'{cal} exists: a draw is never reused')
            tr = dict(draw=draw, cal_dir=str(cal), frame_seed=frame_seed(draw))
            rec['draws_tried'].append(tr)
            wait_for_memory(a.min_free_gb, self.log)
            code, wall, rss = timed([PY, '-B', '-m', 'trimstack.inhand_calibration', str(cal), str(draw)], self.env, REPO,
                                    logs / f'cal-{draw}.log', logs / f'cal-{draw}.time')
            tr['calibration'] = dict(exit=code, wall_s=wall, peak_rss_kb=rss, ok=code == 0 and (cal / 'calibration.json').exists())
            if not tr['calibration']['ok']:
                tr['outcome'] = 'calibration QA failed'
                self.log(f'{slot} s{seed} draw {draw}: calibration failed (exit {code})'); continue
            out = cal / 'palm_screen.json'
            code, wall, rss = timed([PY, '-B', '-m', 'trimstack.palm_screen', str(cal), str(tr['frame_seed']),
                                     '--threshold-mm', str(a.threshold_mm), '--out', str(out)], self.env, REPO,
                                    logs / f'palm-{draw}.log', logs / f'palm-{draw}.time')
            tr['palm'] = dict(exit=code, wall_s=wall, peak_rss_kb=rss, result=str(out))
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
            self.log(f'{slot} s{seed} draw {draw}: beta_hat {res["beta_hat_mm"]} ({res["n_accepted"]}/{res["n_frames"]}) -> {tr["outcome"]}')
            # Evaluator-only truth report: after the decision is fixed, written beside the calibration, not read here.
            write_new(cal / 'palm_decision.json', dict(draw=draw, decision=dec, decided=utc()))
            code, _, _ = timed([PY, '-B', '-m', 'trimstack.palm_screen', str(cal), str(tr['frame_seed']), '--truth-from', str(out)],
                               self.env, REPO, logs / f'truth-{draw}.log', logs / f'truth-{draw}.time')
            tr['truth_report'] = dict(path=str(cal / 'palm_screen_eval.json'), exit=code, note='evaluator only; not read by the driver')
            if dec['accept']:
                accepted = tr; break
        rec['palm_rejects'] = sum(1 for t in rec['draws_tried'] if t.get('outcome') == 'palm reject')
        rec['calibration_failures'] = sum(1 for t in rec['draws_tried'] if t.get('outcome') == 'calibration QA failed')
        rec['palm_errors'] = sum(1 for t in rec['draws_tried'] if t.get('outcome') == 'palm screen error')
        if accepted is None:
            rec.update(status='FAILED', failure='no accepted calibration draw within the redraw limit', ended=utc())
            rid = self.run_id(slot, seed, 'none')
            rec['run_id'] = None
            write_new(self.batch / 'records' / f'{rid}.json', rec)
            return rec
        rid = self.run_id(slot, seed, accepted['draw'])
        cal_json = Path(accepted['cal_dir']) / 'calibration.json'
        rec.update(run_id=rid, run_dir=str(self.store / rid), accepted_draw=accepted['draw'], calibration_json=str(cal_json),
                   calibration_sha=sha(cal_json))
        if accepted['palm']['calibration_sha'] != rec['calibration_sha']:
            raise SystemExit(f'{cal_json} changed after the palm screen')
        cmd = [PY, '-B', '-m', 'trimstack.engine', '--slot', slot, '--seed', str(seed), '--stock', '--solver', 'stick',
               '--inhand-wrist', '--inhand-calibration', str(cal_json), '--inhand-select', '4l', '--id', rid]
        rec['engine_cmd'] = cmd
        wait_for_memory(a.min_free_gb, self.log)
        rec['status'] = 'STARTED'
        write_new(self.batch / 'records' / f'{rid}.started.json', rec)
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
        if (run / 'config.json').exists() and (run / 'order.json').exists():
            try:
                bad, info = assert_run(run, cal_json, slot, seed)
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
        rec.update(status='FAILED' if failures else 'OK', failures=failures, ended=utc())
        write_new(self.batch / 'records' / f'{rid}.json', rec)
        return rec


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--batch', required=True, help='batch name (store subfolder and run-id prefix)')
    ap.add_argument('--runs', nargs='+', required=True, help='SLOT:SEED, e.g. S13:0')
    ap.add_argument('--draws', required=True, help="calibration draws, e.g. 70100-70108 or 70100,70101; 'heldout' = frozen list in order")
    ap.add_argument('--threshold-mm', type=float, required=True)
    ap.add_argument('--redraws', type=int, default=2)
    ap.add_argument('--lanes', type=int, default=1)
    ap.add_argument('--min-free-gb', type=float, default=18., help='MemAvailable needed before each sim (12 GB reserve + one sim)')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--heldout', action='store_true', help='allow the reserved held-out seeds and draws')
    a = ap.parse_args()
    if not re.fullmatch('[a-zA-Z0-9_]{1,24}', a.batch):
        raise SystemExit('bad batch name')
    if not 1 <= a.lanes <= MAX_LANES or a.redraws < 0:
        raise SystemExit(f'lanes must be 1..{MAX_LANES}, redraws >= 0')
    drv = Driver(a)
    if not (drv.store / 'libraries').is_dir():
        raise SystemExit('TRIM_RUNS has no libraries/ (copy them as batch.sh does)')
    plan = drv.plan()
    head = drv.header(plan)
    head['slot_preflight'] = [preflight_slot(s, drv.store) for s in sorted({p['slot'] for p in plan})]
    if a.dry_run:
        print(json.dumps(head, indent=1))
        print(f'{len(plan)} runs; slots preflighted: {len(head["slot_preflight"])}')
        for p in plan:
            print(f"run {p['index']}: slot {p['slot']} seed {p['seed']} draws {p['draws']} -> id {a.batch}-{p['slot']}-s{p['seed']}-d<draw>")
        return
    if a.heldout and head['worktree_dirty']:
        raise SystemExit('held-out runs need a clean worktree')
    if not (drv.store / 'libraries').is_dir():
        raise SystemExit('TRIM_RUNS has no libraries/ (copy them as batch.sh does)')
    for p in plan:
        for d in p['draws']:
            if (drv.batch / 'cal' / f'draw{d}').exists():
                raise SystemExit(f'draw {d} already used in this batch')
    if a.heldout:
        # Store-level ledger: a reserved seed or draw is used once across all batches.
        ledger = drv.ledger
        ledger.mkdir(parents=True, exist_ok=True)
        names = [n for p in plan for n in [f'seed{p["slot"]}-{p["seed"]}'] + [f'draw{d}' for d in p['draws']]]
        used = [n for n in names if (ledger / n).exists()]
        if used:
            raise SystemExit(f'held-out entries already used: {used[:5]} (ledger {ledger})')
        for n in names:                       # exclusive create: a concurrent batch cannot take the same entry
            with (ledger / n).open('x') as f:
                f.write(a.batch + '\n')
    (drv.batch / 'logs').mkdir(parents=True, exist_ok=True)
    write_new(drv.batch / f'plan-{datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S")}.json', head)
    with ThreadPoolExecutor(max_workers=a.lanes) as ex:
        futs = [ex.submit(drv.one, p) for p in plan]
        try:
            recs = [f.result() for f in futs]
        except KeyboardInterrupt:
            drv.stop = 'KeyboardInterrupt'      # queued runs record FAILED 'aborted' without running
            recs = [f.result() for f in futs]
    if drv.stop:
        print(f'STOPPED: {drv.stop}', flush=True)
    summary = [dict(slot=r['slot'], seed=r['seed'], status=r['status'], run_id=r.get('run_id')) for r in recs]
    print(json.dumps(summary, indent=1))
    if any(r['status'] != 'OK' for r in recs):
        sys.exit(1)


if __name__ == '__main__':
    main()
