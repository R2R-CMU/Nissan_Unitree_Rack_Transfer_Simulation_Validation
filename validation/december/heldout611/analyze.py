"""Analysis of a driver batch (dev, simulation only). Evaluator side: reads truth via each run's result.json.

Per run and pooled: issued-in-gate fraction, issued out-of-gate count (5 mm / 3 deg, evaluator truth, recomputed from the
frame rows), availability (issued / expected hold frames, floor 90%; also issued / recorded frames), palm rejects,
calibration QA failures, replay differing commands, failures. Every run with a run folder is re-checked from the folder
(config, order.json calibration hash, audit) for the calibrated wrist path with selection 4l; a violation raises.
FAILED runs and runs without hold frames enter the pooled availability with 0 issued.

Usage: python -B validation/december/heldout611/analyze.py BATCH_DIR [--out FILE]
"""
import argparse, hashlib, json, sys
from pathlib import Path

GATE_MM, GATE_DEG = 5., 3.
EXPECTED_HOLD_FRAMES = 70      # 'hold for visual check' lasts 7.0 s (motion.py) and is sampled every 100 ticks (engine.py)
FLOOR = 0.90


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def calibrated_path(run, cal_json):
    cfg = json.loads((run / 'config.json').read_text())
    order = json.loads((run / 'order.json').read_text())
    want = sha(cal_json)
    checks = dict(inhand_wrist=cfg.get('inhand_wrist') is True, inhand_select_4l=cfg.get('inhand_select') == '4l',
                  wrist_cam=cfg.get('in_hand_cam') == 'wrist_cam', solver_stick=cfg.get('solver') == 'stick',
                  run_calibration_matches=sha(run / 'inhand_calibration.json') == want,
                  order_calibration_sha_matches=order.get('inhand_wrist', {}).get('calibration_sha') == want)
    if not all(checks.values()):
        raise AssertionError(f'{run.name} did not use the calibrated wrist path with 4l: {checks}')
    return checks, cfg.get('revision')


def frames_stats(run):
    res = json.loads((run / 'result.json').read_text())
    rows = res['frames']
    issued = [r for r in rows if r['issued']]
    for r in issued:
        if r['issued_err_mm'] is None or r['issued_err_deg'] is None:
            raise AssertionError(f'{run.name} k={r["k"]}: issued frame without an evaluator error')
    oog = [r for r in issued if r['issued_err_mm'] > GATE_MM or r['issued_err_deg'] > GATE_DEG]
    raw_acc = [r for r in rows if r['raw_ok']]
    raw_oog = [r for r in raw_acc if r['raw_err_mm'] is not None and (r['raw_err_mm'] > GATE_MM or r['raw_err_deg'] > GATE_DEG)]
    reasons = {}
    for r in rows:
        if not r['raw_ok']:
            reasons[r['raw_reason']] = reasons.get(r['raw_reason'], 0) + 1
    return dict(recorded_frames=len(rows), issued=len(issued), issued_out_of_gate=len(oog),
                issued_in_gate_fraction=(len(issued) - len(oog)) / len(issued) if issued else None,
                issued_err_mm_max=max((r['issued_err_mm'] for r in issued), default=None),
                issued_err_deg_max=max((r['issued_err_deg'] for r in issued), default=None),
                raw_accepted=len(raw_acc), raw_out_of_gate=len(raw_oog), raw_refused_by_reason=reasons)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('batch'); ap.add_argument('--out')
    a = ap.parse_args()
    batch = Path(a.batch)
    recs = [json.loads(p.read_text()) for p in sorted((batch / 'records').glob('*.json'))]
    plans = sorted(batch.glob('plan-*.json'))
    planned = [(r['slot'], r['seed']) for p in plans for r in json.loads(p.read_text())['runs']]
    if len(set(planned)) != len(planned):
        raise AssertionError('a (slot, seed) is planned more than once in this batch; analyse each attempt set separately')
    keys = [(r['slot'], r['seed']) for r in recs]
    if len(set(keys)) != len(keys):
        raise AssertionError('more than one record for a (slot, seed); no run is re-run for a better outcome')
    unplanned = [k for k in keys if k not in planned]
    if unplanned:
        raise AssertionError(f'records not in any plan: {unplanned}')
    runs, pooled = [], dict(runs=0, ok=0, failed=0, expected_frames=0, recorded_frames=0, issued=0, issued_out_of_gate=0,
                            palm_rejects=0, calibration_failures=0, palm_errors=0, replay_differing_commands=0, replay_not_exact=0)
    seen = set()
    for r in recs:
        seen.add((r['slot'], r['seed']))
        row = dict(slot=r['slot'], seed=r['seed'], run_id=r.get('run_id'), status=r['status'], failures=r.get('failures', [r.get('failure')]),
                   draws_tried=[t['draw'] for t in r['draws_tried']], accepted_draw=r.get('accepted_draw'),
                   palm_beta_hat_mm=[t.get('palm', {}).get('beta_hat_mm') for t in r['draws_tried']],
                   palm_rejects=r['palm_rejects'], calibration_failures=r['calibration_failures'])
        pooled['runs'] += 1; pooled['expected_frames'] += EXPECTED_HOLD_FRAMES
        pooled['palm_rejects'] += r['palm_rejects']; pooled['calibration_failures'] += r['calibration_failures']
        pooled['palm_errors'] += r.get('palm_errors', 0)
        run = Path(r['run_dir']) if r.get('run_dir') else None
        if run is not None and (run / 'config.json').exists() and (run / 'order.json').exists():
            checks, rev = calibrated_path(run, r['calibration_json'])
            row.update(calibrated_path=checks, revision=rev)
            ev = Path(r['calibration_json']).parent / 'calibration_eval.json'
            if ev.exists():
                e = json.loads(ev.read_text()); row['calibration_truth_err'] = dict(t_mm=e.get('err_t_mm'), r_deg=e.get('err_r_deg'))
            pe = Path(r['calibration_json']).parent / 'palm_screen_eval.json'
            if pe.exists():
                row['palm_beta_true_mm'] = json.loads(pe.read_text())['beta_true_mm']
        if run is not None and (run / 'result.json').exists():
            st = frames_stats(run)
        else:
            st = dict(recorded_frames=0, issued=0, issued_out_of_gate=0, issued_in_gate_fraction=None)
        st['availability'] = st['issued'] / EXPECTED_HOLD_FRAMES
        st['availability_of_recorded'] = st['issued'] / st['recorded_frames'] if st['recorded_frames'] else None
        st['availability_floor_met'] = st['availability'] >= FLOOR
        row.update(st)
        rp = r.get('replay', {})
        row['replay'] = dict(exact=rp.get('exact'), different_commands=rp.get('different_commands'), hold_exact=rp.get('hold_exact'))
        pooled['ok'] += r['status'] == 'OK'; pooled['failed'] += r['status'] != 'OK'
        pooled['recorded_frames'] += st['recorded_frames']; pooled['issued'] += st['issued']
        pooled['issued_out_of_gate'] += st['issued_out_of_gate']
        pooled['replay_differing_commands'] += rp.get('different_commands') or 0
        pooled['replay_not_exact'] += bool(r.get('run_id')) and not rp.get('exact')
        runs.append(row)
    missing = [p for p in planned if p not in seen]
    pooled['planned_without_record'] = [dict(slot=s, seed=n) for s, n in missing]
    pooled['expected_frames'] += EXPECTED_HOLD_FRAMES * len(missing)     # a planned run with no record counts as 0 issued
    pooled['runs'] += len(missing); pooled['failed'] += len(missing)
    pooled['availability'] = pooled['issued'] / pooled['expected_frames'] if pooled['expected_frames'] else None
    pooled['availability_floor_met'] = pooled['availability'] is not None and pooled['availability'] >= FLOOR
    pooled['issued_in_gate_fraction'] = (pooled['issued'] - pooled['issued_out_of_gate']) / pooled['issued'] if pooled['issued'] else None
    pooled['all_runs_calibrated_path'] = all('calibrated_path' in r for r in runs if r['run_id']) and not missing
    out = dict(scope='Dev analysis, simulation only. Evaluator truth from result.json. No pass decision.',
               gate_mm=GATE_MM, gate_deg=GATE_DEG, expected_hold_frames=EXPECTED_HOLD_FRAMES, floor=FLOOR,
               batch=str(batch), runs=runs, pooled=pooled)
    txt = json.dumps(out, indent=1, default=float)
    if a.out:
        with open(a.out, 'x') as f:
            f.write(txt + '\n')
    print(txt)


if __name__ == '__main__':
    main()
