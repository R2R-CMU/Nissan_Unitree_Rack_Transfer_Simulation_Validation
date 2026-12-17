"""Analysis of a driver batch (dev, simulation only). Evaluator side: reads truth via each run's result.json.

Never raises on a run: every violation or missing file is recorded on that run and makes it FAILED.

Primary figures (over every planned run): a run that is not OK (FAILED, STARTED without a final record, or planned
without any record) enters availability and the issued figures with 0 issued. Expected hold frames per run are
max(70, recorded); more than 70 recorded is flagged. Raw figures of runs that are not OK are reported separately.
Calibrated path: each run folder is re-checked (config, order.json calibration hash, run copy of the calibration).
Plan header checks: held-out flag, clean tree, single revision, seeds 611-615, slot set S13-S24 (reported, not raised).

Usage: python -B validation/december/heldout611/analyze.py BATCH_DIR [--out FILE]
"""
import argparse, hashlib, json
from pathlib import Path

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
    revs = sorted({h.get('revision') for h in heads})
    return dict(n_plan_files=len(heads), heldout_flag=all(h.get('heldout') for h in heads) if heads else False,
                clean_tree=not any(h.get('worktree_dirty') for h in heads), single_revision=len(revs) == 1, revisions=revs,
                seeds_611_615=bool(runs) and {r['seed'] for r in runs} <= HELDOUT_SEEDS,
                slot_set_all_12=bool(runs) and {r['slot'] for r in runs} == ALL_SLOTS,
                heldout_draws_sha=sorted({h.get('heldout_draws_sha') for h in heads if h.get('heldout_draws_sha')}),
                heldout_draws_sha_pinned=bool(heads) and all(h.get('heldout_draws_sha') == PINNED_SHA for h in heads),
                draws_from_frozen_list=bool(runs) and all(d in FROZEN for r in runs for d in r.get('draws', [])))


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


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('batch'); ap.add_argument('--out')
    a = ap.parse_args()
    batch = Path(a.batch)
    plans = [load(p)[0] for p in sorted(batch.glob('plan-*.json'))]
    planned = [(r['slot'], r['seed']) for h in plans if h for r in h.get('runs', [])]
    plan_rows = {(r['slot'], r['seed']): r for h in plans if h for r in h.get('runs', [])}
    problems = []
    if len(set(planned)) != len(planned):
        problems.append('a (slot, seed) is planned more than once in this batch')
    final, started = {}, {}
    for p in sorted((batch / 'records').glob('*.json')):
        r, err = load(p)
        if r is not None and not isinstance(r, dict):
            r, err = None, f'{p.name}: not a JSON object'
        if r is None:
            problems.append(f'unreadable record {err}'); continue
        key = (r.get('slot'), r.get('seed'))
        if p.name.endswith('.started.json'):
            started[key] = r
        elif key in final:
            problems.append(f'more than one final record for {key}; the first is used')
        else:
            final[key] = r
    runs = []
    for key in dict.fromkeys(planned + list(final) + list(started)):
        r = final.get(key) or started.get(key)
        if key not in planned:
            problems.append(f'record not in any plan: {key}')
        if r is None:
            row = dict(slot=key[0], seed=key[1], status='MISSING', ok=False, problems=['planned run without any record'],
                       raw=None, recorded_frames=0, expected_frames=NOMINAL_HOLD_FRAMES, issued_counted=0,
                       issued_out_of_gate_counted=0, availability=0., availability_floor_met=False,
                       palm_rejects=0, calibration_failures=0, palm_errors=0, replay={})
        else:
            try:
                row = analyse_record(r)
            except Exception as exc:
                row = dict(slot=key[0], seed=key[1], status=r.get('status'), run_id=r.get('run_id'), ok=False,
                           problems=[f'analysis error: {type(exc).__name__}: {exc}'], raw=None, recorded_frames=0,
                           expected_frames=NOMINAL_HOLD_FRAMES, issued_counted=0, issued_out_of_gate_counted=0,
                           availability=0., availability_floor_met=False, palm_rejects=0, calibration_failures=0,
                           palm_errors=0, replay={})
            plan_row = plan_rows.get(key)
            tried = row.get('draws_tried') or []
            if plan_row is not None and tried != plan_row['draws'][:len(tried)]:
                row['problems'].append('draws tried are not a prefix of the planned draw block'); row['ok'] = False
            plan_revs = {h.get('revision') for h in plans if h}
            if row.get('revision') and row['revision'] not in plan_revs:
                row['problems'].append(f'run revision {row["revision"][:8]} differs from the plan revision'); row['ok'] = False
            if not row['ok']:
                row['issued_counted'] = row['issued_out_of_gate_counted'] = 0
                row['availability'] = 0.; row['availability_floor_met'] = False
        runs.append(row)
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
    out = dict(scope='Dev analysis, simulation only. Evaluator truth from result.json. No pass decision.',
               gate_mm=GATE_MM, gate_deg=GATE_DEG, nominal_hold_frames=NOMINAL_HOLD_FRAMES, floor=FLOOR, batch=str(batch),
               plan_header=header_checks(plans), batch_problems=problems, pooled=pooled, failed_runs_raw=raw_failed, runs=runs)
    txt = json.dumps(out, indent=1, default=float)
    if a.out:
        with open(a.out, 'x') as f:
            f.write(txt + '\n')
    print(txt)


if __name__ == '__main__':
    main()
