"""Analysis of a driver batch (dev, simulation only). Evaluator side: reads truth via each run's result.json.

Never raises on a run: every violation or missing file is recorded on that run and makes it FAILED.

Primary figures (over every planned run): a run that is not OK (FAILED, STARTED without a final record, or planned
without any record) enters availability and the issued figures with 0 issued. Expected hold frames per run are
max(70, recorded); more than 70 recorded is flagged. Raw figures of runs that are not OK are reported separately.
Calibrated path: each run folder is re-checked (config, order.json calibration hash, run copy of the calibration).
Plan header checks: held-out flag, clean tree, single revision, seeds 611-615, slot set S13-S24 (reported, not raised).

Attempts: attempt 1 is primary (a killed attempt 1 counts as failed); an attempt-2 rerun is reported under
sensitivity_attempt2. Duplicate finals of one attempt are flagged; records of unplanned keys are not counted.
'valid' requires every plan-header check (held-out flag, clean tree, single revision, pinned list sha, frozen draws,
all 12 slots, seeds 611-615) and no batch problem (an unreadable plan file makes the analysis invalid).

Gate-1 configuration (opt-in): --require-relook and/or --require-index-clear M add plan_spec checks that the plan
header records relook=True / index_clear=M (and the matching engine_env), and that every run folder's config.json
records relook=True with relook_max=2 / index_clear=M. Without these options the output is unchanged.

Registration (--registration FILE, e.g. validation/december/heldout_v2/registration.json): the plan-spec and 'valid'
checks are read from the registration (engine seeds, slots, n_runs, redraws, block, threshold, palm frames, the frozen
list and its sha), the gate-1 checks become mandatory with the registration's relook / index_clear, and the plan must
record that registration (name and sha) with every ancestry check true. Header key seeds_611_615 is then named
seeds_registered. Without --registration the spent heldout611 spec below is used unchanged, so its analysis reproduces.

Usage: python -B validation/december/heldout611/analyze.py BATCH_DIR [--out FILE] [--require-relook] [--require-index-clear M]
                                                                     [--registration FILE]
"""
import argparse, hashlib, json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))

GATE_MM, GATE_DEG = 5., 3.
NOMINAL_HOLD_FRAMES = 70       # 'hold for visual check' lasts 7.0 s (motion.py) and is sampled every 100 ticks (engine.py)
FLOOR = 0.90
HELDOUT_SEEDS = set(range(611, 616))
ALL_SLOTS = {f'S{i}' for i in range(13, 25)}
PINNED_SHA = '565e6547a43b58df479a052ff56893df083ffe633ac400791842cefe08961dcf'   # = driver.HELDOUT_FILE_SHA
_hf = Path(__file__).with_name('heldout_draws.json')
FROZEN = set(json.loads(_hf.read_text())['draws']) if _hf.exists() and hashlib.sha256(_hf.read_bytes()).hexdigest() == PINNED_SHA else set()


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def load(p):
    try:
        return json.loads(Path(p).read_text()), None
    except Exception as exc:
        return None, f'{Path(p).name}: {type(exc).__name__}: {exc}'


def calibrated_path(run, cal_json):
    """Returns (checks, revision, problems). Never raises."""
    probs = []
    cfg, e1 = load(run / 'config.json'); order, e2 = load(run / 'order.json')
    probs += [e for e in (e1, e2) if e]
    if cfg is None or order is None:
        return None, None, probs
    try:
        want = sha(cal_json)
        checks = dict(inhand_wrist=cfg.get('inhand_wrist') is True, inhand_select_4l=cfg.get('inhand_select') == '4l',
                      wrist_cam=cfg.get('in_hand_cam') == 'wrist_cam', solver_stick=cfg.get('solver') == 'stick',
                      run_calibration_matches=sha(run / 'inhand_calibration.json') == want,
                      order_calibration_sha_matches=order.get('inhand_wrist', {}).get('calibration_sha') == want)
    except Exception as exc:
        return None, cfg.get('revision'), probs + [f'calibrated-path check error: {type(exc).__name__}: {exc}']
    probs += [f'calibrated path violated: {k}' for k, v in checks.items() if not v]
    return checks, cfg.get('revision'), probs


def frames_stats(run):
    """Recomputed from result.json frame rows. Returns (stats, problems)."""
    res, err = load(run / 'result.json')
    if res is None:
        return None, [err]
    probs = []
    rows = res.get('frames', [])
    issued = [r for r in rows if r.get('issued')]
    bad = [r for r in issued if r.get('issued_err_mm') is None or r.get('issued_err_deg') is None]
    if bad:
        probs.append(f'{len(bad)} issued frames without an evaluator error (counted out of gate)')
    oog = [r for r in issued if r in bad or r['issued_err_mm'] > GATE_MM or r['issued_err_deg'] > GATE_DEG]
    raw_acc = [r for r in rows if r.get('raw_ok')]
    raw_oog = [r for r in raw_acc if r.get('raw_err_mm') is None or r.get('raw_err_deg') is None
               or r['raw_err_mm'] > GATE_MM or r['raw_err_deg'] > GATE_DEG]
    reasons = {}
    for r in rows:
        if not r.get('raw_ok'):
            reasons[r.get('raw_reason')] = reasons.get(r.get('raw_reason'), 0) + 1
    if len(rows) > NOMINAL_HOLD_FRAMES:
        probs.append(f'{len(rows)} hold frames recorded, more than the nominal {NOMINAL_HOLD_FRAMES} (flag)')
    return dict(recorded_frames=len(rows), issued=len(issued), issued_out_of_gate=len(oog),
                issued_err_mm_max=max((r['issued_err_mm'] for r in issued if r not in bad), default=None),
                issued_err_deg_max=max((r['issued_err_deg'] for r in issued if r not in bad), default=None),
                raw_accepted=len(raw_acc), raw_out_of_gate=len(raw_oog), raw_refused_by_reason=reasons), probs


def header_checks(plans):
    heads = [h for h in plans if h]
    runs = [r for h in heads for r in h.get('runs', [])]
    revs = sorted({str(h.get('revision')) for h in heads})
    return dict(n_plan_files=len(heads), heldout_flag=all(h.get('heldout') for h in heads) if heads else False,
                clean_tree=not any(h.get('worktree_dirty') for h in heads), single_revision=len(revs) == 1, revisions=revs,
                **{SEEDS_KEY: bool(runs) and {r['seed'] for r in runs} <= HELDOUT_SEEDS},
                slot_set_all_12=bool(runs) and {r['slot'] for r in runs} == ALL_SLOTS,
                heldout_draws_sha=sorted({h.get('heldout_draws_sha') for h in heads if h.get('heldout_draws_sha')}),
                heldout_draws_sha_pinned=bool(heads) and all(h.get('heldout_draws_sha') == PINNED_SHA for h in heads),
                draws_from_frozen_list=bool(runs) and all(d in FROZEN for r in runs for d in r.get('draws', [])),
                draws_frozen_list_in_order=bool(runs) and bool(FROZEN) and
                [d for r in sorted(runs, key=lambda r: r.get('index', 0)) for d in r.get('draws', [])] ==
                frozen_list()[:sum(len(r.get('draws', [])) for r in runs)])


SEEDS_KEY = 'seeds_611_615'
REG = None


def frozen_list():
    return json.loads(_hf.read_text())['draws'] if FROZEN else []


def configure(reg):
    """Use a registration's spec instead of the spent heldout611 constants."""
    global HELDOUT_SEEDS, ALL_SLOTS, PINNED_SHA, _hf, FROZEN, REGISTERED, SEEDS_KEY, REG
    HELDOUT_SEEDS, ALL_SLOTS, PINNED_SHA = set(reg['engine_seeds']), set(reg['slots']), reg['draws_sha']
    _hf = Path(reg['_path']).parents[3] / reg['draws_file']
    FROZEN = set(reg['_draws'])
    REGISTERED = dict(n_runs=reg['n_runs'], redraws=reg['redraws'], threshold_mm=reg['threshold_mm'],
                      palm_n_frames=reg['palm_n_frames'], block=reg['block'], relook_max=reg['relook_max'])
    SEEDS_KEY, REG = 'seeds_registered', reg


def registration_checks(plans, reg, records=()):
    """Registration checks. Ancestry and the pinned gate-1 blobs are recomputed with git against the plan's revision
    (not only read from plan.json); every non-gate dev knob must be null in the plan's and in each record's engine_env."""
    import registration as regmod
    h = plans[0] if len(plans) == 1 else {}
    pr = h.get('registration') or {}
    anc = h.get('ancestry') or {}
    rev = h.get('revision')
    c = dict(plan_registration=pr.get('name') == reg['name'] and pr.get('sha') == reg['_sha'],
             plan_ancestry_ok=bool(anc) and all(anc.values()) and
             set(reg['required_ancestors']) <= set(anc) and bool((h.get('registration_checks') or {}).get('ancestry_ok')))
    try:
        c['revision_ancestry_recomputed'] = bool(rev) and all(regmod.ancestry_checks(reg, rev).values())
        blobs = regmod.blob_checks(reg, rev) if rev else {}
        c['revision_pinned_blobs'] = bool(rev) and bool(blobs) and all(blobs.values())
    except Exception:
        c['revision_ancestry_recomputed'] = c['revision_pinned_blobs'] = False
    gate = {'TRIM_RELOOK': '1' if reg['relook'] else '0', 'TRIM_INDEX_CLEAR_DEV': repr(float(reg['index_clear']))}
    def env_ok(env):
        return (isinstance(env, dict) and set(env) == set(h.get('engine_env') or {}) and set(gate) <= set(env)
                and all(env.get(k) == gate.get(k) for k in env))
    c['plan_engine_env_exact'] = env_ok(h.get('engine_env'))
    c['records_engine_env_exact'] = all(env_ok(r.get('engine_env')) for r in records if r.get('engine_cmd'))   # engine command built
    return c


def analyse_record(r):
    row = dict(slot=r.get('slot'), seed=r.get('seed'), run_id=r.get('run_id'), status=r.get('status'),
               draws_tried=[t.get('draw') for t in r.get('draws_tried', [])], accepted_draw=r.get('accepted_draw'),
               palm_beta_hat_mm=[t.get('palm', {}).get('beta_hat_mm') for t in r.get('draws_tried', [])],
               palm_rejects=r.get('palm_rejects', 0), calibration_failures=r.get('calibration_failures', 0),
               palm_errors=r.get('palm_errors', 0), problems=list(r.get('failures') or ([r['failure']] if r.get('failure') else [])))
    if r.get('status') == 'STARTED':
        row['problems'].append('no final record (driver stopped after the started record)')
    run = Path(r['run_dir']) if r.get('run_dir') else None
    st = None
    if run is not None:
        checks, rev, probs = calibrated_path(run, r.get('calibration_json', ''))
        row.update(calibrated_path=checks, revision=rev); row['problems'] += probs
        cal = Path(r.get('calibration_json', '')).parent
        e, _ = load(cal / 'calibration_eval.json')
        if e:
            row['calibration_truth_err'] = dict(t_mm=e.get('err_t_mm'), r_deg=e.get('err_r_deg'))
        pe, _ = load(cal / 'palm_screen_eval.json')
        if pe:
            row['palm_beta_true_mm'] = pe.get('beta_true_mm')
        st, probs = frames_stats(run)
        row['problems'] += probs
    rp = r.get('replay') or {}
    row['replay'] = dict(exact=rp.get('exact'), different_commands=rp.get('different_commands'), hold_exact=rp.get('hold_exact'))
    if r.get('run_id') and not (rp.get('exact') and rp.get('exit', 0) == 0):
        row['problems'].append('replay not exact')
    ok = r.get('status') == 'OK' and not [p for p in row['problems'] if not p.endswith('(flag)')]
    row['ok'] = ok
    row['raw'] = st                                   # as recorded, also for failed runs
    row['recorded_frames'] = st['recorded_frames'] if st else 0
    row['expected_frames'] = max(NOMINAL_HOLD_FRAMES, row['recorded_frames'])
    row['issued_counted'] = st['issued'] if (st and ok) else 0
    row['issued_out_of_gate_counted'] = st['issued_out_of_gate'] if (st and ok) else 0
    row['availability'] = row['issued_counted'] / row['expected_frames']
    row['availability_floor_met'] = row['availability'] >= FLOOR
    return row


REGISTERED = dict(n_runs=60, redraws=2, threshold_mm=4.94, palm_n_frames=12, block=3)


def spec_checks(plans, finals, planned):
    """The registered held-out plan, exactly. Returns (checks, reasons)."""
    c, why = {}, []
    h = plans[0] if len(plans) == 1 else {}
    runs = h.get('runs', [])
    frozen = frozen_list()
    keys = {(r.get('slot'), r.get('seed')) for r in runs}
    c['single_plan_file'] = len(plans) == 1
    c['n_runs_60'] = len(runs) == REGISTERED['n_runs'] and len(keys) == len(runs)
    c['full_grid_12x5' if REG is None else 'full_grid_registered'] = keys == {(s_, n) for s_ in ALL_SLOTS for n in HELDOUT_SEEDS}
    c['redraws_2'] = h.get('redraws') == REGISTERED['redraws']
    c['blocks_3_frozen_in_order'] = (all(len(r.get('draws', [])) == REGISTERED['block'] for r in runs) and bool(frozen) and
                                     [d for r in sorted(runs, key=lambda r: r.get('index', 0)) for d in r.get('draws', [])]
                                     == frozen[:REGISTERED['block'] * len(runs)])
    c['threshold_4_94'] = h.get('threshold_mm') == REGISTERED['threshold_mm']
    cmd = h.get('engine_cmd', '')
    c['engine_cmd_stick_4l_wrist'] = all(t in cmd for t in ('--solver stick', '--inhand-select 4l', '--inhand-wrist', '--inhand-calibration'))
    c['plan_palm_n_frames_12'] = h.get('palm_n_frames') == REGISTERED['palm_n_frames']
    pn = [t.get('palm', {}).get('n_frames') for by in finals.values() for lst in by.values() for r in lst
          for t in r.get('draws_tried', []) if t.get('palm', {}).get('n_frames') is not None]
    c['records_palm_n_frames_12'] = all(n == REGISTERED['palm_n_frames'] for n in pn)
    c['complete_attempt1_finals'] = bool(planned) and all(1 in finals.get(k, {}) for k in planned)
    why = [k for k, v in c.items() if not v]
    return c, why


def gate1_checks(plans, runs, relook, index_clear):
    """Opt-in plan_spec checks for the gate-1 configuration (Amendments 7 and 8). Never raises."""
    c = {}
    h = plans[0] if len(plans) == 1 else {}
    env = h.get('engine_env') or {}
    if relook:
        c['plan_relook'] = h.get('relook') is True and h.get('relook_max') == REGISTERED.get('relook_max', 2) and env.get('TRIM_RELOOK') == '1'
    if index_clear is not None:
        c['plan_index_clear'] = (isinstance(h.get('index_clear'), (int, float)) and float(h['index_clear']) == index_clear
                                 and env.get('TRIM_INDEX_CLEAR_DEV') == repr(float(index_clear)))
    ok_r = ok_i = True
    for r in runs:
        if not r.get('run_id') or not r.get('run_dir'):
            continue
        cfg, _ = load(Path(r['run_dir']) / 'config.json')
        cfg = cfg if isinstance(cfg, dict) else {}
        if relook and not (cfg.get('relook') is True and cfg.get('relook_max') == REGISTERED.get('relook_max', 2)):
            ok_r = False
        if index_clear is not None and not (isinstance(cfg.get('index_clear'), (int, float)) and float(cfg['index_clear']) == index_clear):
            ok_i = False
    if relook:
        c['runs_config_relook'] = ok_r
    if index_clear is not None:
        c['runs_config_index_clear'] = ok_i
    return c


def empty_row(key, status, problem):
    return dict(slot=key[0], seed=key[1], status=status, ok=False, problems=[problem], raw=None, recorded_frames=0,
                expected_frames=NOMINAL_HOLD_FRAMES, issued_counted=0, issued_out_of_gate_counted=0, availability=0.,
                availability_floor_met=False, palm_rejects=0, calibration_failures=0, palm_errors=0, replay={})


def row_for(r, key, plan_row, plan_revs):
    try:
        row = analyse_record(r)
    except Exception as exc:
        row = empty_row(key, r.get('status'), f'analysis error: {type(exc).__name__}: {exc}')
        row['run_id'] = r.get('run_id')
    tried = row.get('draws_tried') or []
    if plan_row is not None and tried != plan_row['draws'][:len(tried)]:
        row['problems'].append('draws tried are not a prefix of the planned draw block'); row['ok'] = False
    if row.get('revision') and row['revision'] not in plan_revs:
        row['problems'].append(f'run revision {row["revision"][:8]} differs from the plan revision'); row['ok'] = False
    if not row['ok']:
        row['issued_counted'] = row['issued_out_of_gate_counted'] = 0
        row['availability'] = 0.; row['availability_floor_met'] = False
    row['attempt'] = r.get('attempt', 1)
    return row


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('batch'); ap.add_argument('--out')
    ap.add_argument('--require-relook', action='store_true', help='require the Amendment 8 re-look (plan and every run config)')
    ap.add_argument('--require-index-clear', type=float, default=None, metavar='M',
                    help='require Amendment 7 index clearance M metres (plan and every run config)')
    ap.add_argument('--registration', help='read the plan spec and valid checks from this held-out registration')
    a = ap.parse_args()
    if a.registration:
        import registration as regmod
        reg = regmod.load(a.registration)
        if reg['name'] == 'heldout611':
            raise SystemExit('heldout611 predates registrations: analyse it without --registration (the default spec)')
        configure(reg)
        if a.require_relook and not reg['relook'] or (a.require_index_clear is not None and a.require_index_clear != reg['index_clear']):
            raise SystemExit('--require-relook/--require-index-clear contradict the registration')
        a.require_relook = bool(reg['relook'])
        a.require_index_clear = float(reg['index_clear'])
    batch = Path(a.batch)
    problems = []
    plans = []
    for p in sorted(batch.glob('plan.json')) + sorted(batch.glob('plan-*.json')):
        h, err = load(p)
        if not isinstance(h, dict):
            problems.append(f'unreadable plan file {p.name}: {err or "not a JSON object"} (analysis invalid)'); continue
        plans.append(h)
    if not plans:
        problems.append('no readable plan file (analysis invalid)')
    planned = [(r['slot'], r['seed']) for h in plans for r in h.get('runs', [])]
    plan_rows = {(r['slot'], r['seed']): r for h in plans for r in h.get('runs', [])}
    plan_revs = {h.get('revision') for h in plans}
    if len(set(planned)) != len(planned):
        problems.append('a (slot, seed) is planned more than once in this batch')
    finals, started, aborted = {}, {}, {}
    for p in sorted((batch / 'records').glob('*.json')):
        r, err = load(p)
        if r is not None and not isinstance(r, dict):
            r, err = None, f'{p.name}: not a JSON object'
        if r is None:
            problems.append(f'unreadable record {err}'); continue
        key, att = (r.get('slot'), r.get('seed')), r.get('attempt', 1)
        if '.aborted' in p.name:
            aborted.setdefault(key, []).append(r)
        elif p.name.endswith('.started.json'):
            started.setdefault(key, {})[att] = r
        else:
            finals.setdefault(key, {}).setdefault(att, []).append(r)
    for key, by in finals.items():
        for att, lst in by.items():
            if len(lst) > 1:
                problems.append(f'{len(lst)} final records for {key} attempt {att}; the earliest started is used')
                lst.sort(key=lambda r: r.get('started') or r.get('ended') or '')
    unplanned = sorted({k for k in list(finals) + list(started) + list(aborted) if k not in plan_rows}, key=str)
    if unplanned:
        problems.append(f'records not in any plan (not counted): {unplanned}')
    runs, sensitivity = [], []
    for key in planned:
        f1 = finals.get(key, {}).get(1)
        if f1:
            row = row_for(f1[0], key, plan_rows[key], plan_revs)
        elif 1 in started.get(key, {}):
            row = row_for(started[key][1], key, plan_rows[key], plan_revs)
            row.update(ok=False, issued_counted=0, issued_out_of_gate_counted=0, availability=0., availability_floor_met=False)
            row['problems'].append('attempt 1 has no final record (killed)')
        elif any(r.get('attempt', 1) == 1 for r in aborted.get(key, [])):
            row = empty_row(key, 'ABORTED', 'never started (aborted)')
        else:
            row = empty_row(key, 'MISSING', 'planned run without any record')
        runs.append(row)
        f2 = finals.get(key, {}).get(2)
        if f2:
            sensitivity.append(row_for(f2[0], key, plan_rows[key], plan_revs))
        elif 2 in started.get(key, {}):
            sensitivity.append(empty_row(key, 'STARTED', 'attempt 2 has no final record'))
        elif any(r.get('attempt') == 2 for r in aborted.get(key, [])):
            sensitivity.append(empty_row(key, 'ABORTED', 'attempt 2 aborted before start'))
    okr = [r for r in runs if r['ok']]; bad = [r for r in runs if not r['ok']]
    exp = sum(r['expected_frames'] for r in runs); iss = sum(r['issued_counted'] for r in runs)
    oog = sum(r['issued_out_of_gate_counted'] for r in runs)
    pooled = dict(runs=len(runs), ok=len(okr), failed=len(bad), expected_frames=exp, issued=iss, issued_out_of_gate=oog,
                  availability=iss / exp if exp else None, availability_floor_met=bool(exp) and iss / exp >= FLOOR,
                  issued_in_gate_fraction=(iss - oog) / iss if iss else None,
                  per_run_floor_met=sum(r['availability_floor_met'] for r in runs),
                  palm_rejects=sum(r['palm_rejects'] for r in runs), calibration_failures=sum(r['calibration_failures'] for r in runs),
                  palm_errors=sum(r['palm_errors'] for r in runs),
                  replay_differing_commands=sum((r['replay'] or {}).get('different_commands') or 0 for r in runs),
                  all_runs_calibrated_path=all(r.get('calibrated_path') and all(r['calibrated_path'].values()) for r in runs if r.get('run_id')))
    raw_failed = dict(runs=len(bad), recorded_frames=sum((r['raw'] or {}).get('recorded_frames', 0) for r in bad),
                      issued=sum((r['raw'] or {}).get('issued', 0) for r in bad),
                      issued_out_of_gate=sum((r['raw'] or {}).get('issued_out_of_gate', 0) for r in bad),
                      note='As recorded in runs that are not OK; not part of the primary figures.')
    hdr = header_checks(plans)
    spec, spec_fail = spec_checks(plans, finals, planned)
    if REG is not None:
        rc = registration_checks(plans, REG, [r for by in finals.values() for lst in by.values() for r in lst])
        spec.update(rc)
        spec_fail += [k for k, v in rc.items() if not v]
    if a.require_relook or a.require_index_clear is not None:
        run_recs = [f[1][0] for by in finals.values() for f in by.items()]
        g1 = gate1_checks(plans, run_recs, a.require_relook, a.require_index_clear)
        spec.update(g1)
        spec_fail += [k for k, v in g1.items() if not v]
    hdr_keys = ('heldout_flag', 'clean_tree', 'single_revision', 'heldout_draws_sha_pinned', 'draws_from_frozen_list',
                'draws_frozen_list_in_order', 'slot_set_all_12', SEEDS_KEY)
    invalid_reasons = ([f'header: {k}' for k in hdr_keys if not hdr[k]] + [f'spec: {k}' for k in spec_fail] +
                       [f'problem: {p}' for p in problems] + ([] if plans else ['no plan']))
    if not spec['complete_attempt1_finals']:
        missing = [f'{k[0]}:{k[1]}' for k in planned if 1 not in finals.get(k, {})]
        invalid_reasons.append(f'incomplete: {len(missing)} planned runs without an attempt-1 final record ({", ".join(missing[:6])})')
    valid = not invalid_reasons
    out = dict(scope='Dev analysis, simulation only. Evaluator truth from result.json. No pass decision.',
               gate_mm=GATE_MM, gate_deg=GATE_DEG, nominal_hold_frames=NOMINAL_HOLD_FRAMES, floor=FLOOR, batch=str(batch),
               valid=valid, invalid_reasons=invalid_reasons, plan_spec=spec, plan_header=hdr, batch_problems=problems, pooled=pooled, failed_runs_raw=raw_failed,
               runs=runs, sensitivity_attempt2=sensitivity,
               sensitivity_note='Attempt-2 reruns (identical inputs) after a killed attempt 1; not part of the primary figures.')
    txt = json.dumps(out, indent=1, default=float)
    if a.out:
        with open(a.out, 'x') as f:
            f.write(txt + '\n')
    print(txt)


if __name__ == '__main__':
    main()
