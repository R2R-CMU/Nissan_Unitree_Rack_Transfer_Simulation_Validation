# Amendment 4f evaluator: scores the saved per-frame estimates against truth (evaluator only), runs the
# pre-registered causal filter (trimstack/inhand_filter.py, unchanged by this script) and writes per-draw rows.
# Also checks that the re-run reproduces the 4e per-frame err_mm and ok exactly for S13 (before any filter result).
import sys, json
import numpy as np
from pathlib import Path
from scipy.spatial.transform import Rotation
sys.path.insert(0, '/home/r2r/nissan-dec-wt-inhand-fix')
from trimstack.inhand_filter import filter_sequence
D = Path('/home/r2r/nissan-dev-jyYGkFqE/diag')
RUN = {s: Path(f'/home/r2r/nissan-dev-jyYGkFqE/fix-D-{s}-s0') for s in ('S13', 'S19', 'S24')}
GATE_T, GATE_R = 5.0, 3.0
def truth_of(slot):
    return {x['k']: x for x in json.load(open(RUN[slot] / 'in_hand_truth.json'))}
def err(T, tt):
    e = (np.asarray(T)[:3, 3] - np.asarray(tt['truth_t_m'])) * 1000.
    er = np.degrees(np.linalg.norm(Rotation.from_matrix(np.asarray(T)[:3, :3].T @ np.asarray(tt['truth_R'])).as_rotvec()))
    return float(np.linalg.norm(e)), float(er)
def run_one(slot, dump_path, repro_path=None):
    rows = json.load(open(dump_path))
    tr = truth_of(slot)
    rows = sorted(rows, key=lambda r: r['k'])
    times = [r['t'] for r in rows]
    ests = [np.asarray(r['T']) if r['ok'] else None for r in rows]
    out = {'raw_accepted': sum(r['ok'] for r in rows), 'raw_out_gate': 0, 'raw_err_mm': []}
    raw_err = []
    for r in rows:
        if r['ok']:
            et, er = err(r['T'], tr[r['k']])
            raw_err.append((r['k'], et, er))
            out['raw_out_gate'] += int(et > GATE_T or er > GATE_R)
    out['raw_frames'] = len(rows)
    if repro_path is not None:
        ref = {x['k']: x for x in json.load(open(repro_path))}
        mism = 0; maxd = 0.
        for r in rows:
            x = ref[r['k']]
            if bool(x.get('ok')) != r['ok']:
                mism += 1
            elif r['ok'] and 'err_mm' in x:
                et, _ = err(r['T'], tr[r['k']])
                maxd = max(maxd, abs(et - x['err_mm']))
        out['repro_ok_mismatch'] = mism
        out['repro_max_err_diff_mm'] = maxd
    outs = filter_sequence(times, ests)
    issued = [(r['k'], o) for r, o in zip(rows, outs) if o is not None]
    fe = []
    for k, o in issued:
        fe.append(err(o['T'], tr[k]) + (k,))
    t0 = min(times)
    out['issued'] = len(issued)
    out['issued_out_gate'] = sum(int(et > GATE_T or er > GATE_R) for et, er, _ in fe)
    out['availability'] = len(issued) / len(rows)
    out['latency_s'] = (min(o['t'] for _, o in issued) - t0) if issued else None
    out['median_err_mm'] = float(np.median([et for et, _, _ in fe])) if fe else None
    out['worst_err_mm'] = float(max(et for et, _, _ in fe)) if fe else None
    out['worst_err_deg'] = float(max(er for _, er, _ in fe)) if fe else None
    out['verdict'] = 'PASS' if (issued and out['issued_out_gate'] == 0) else 'FAIL'
    # evaluator-only motion diagnostic (reporting only, not a parameter)
    P = np.array([tr[k]['truth_t_m'] for k in sorted(tr)]) * 1000.
    out['truth_max_step_mm'] = float(np.max(np.linalg.norm(np.diff(P, axis=0), axis=1)))
    out['raw_worst_err_mm'] = max((et for _, et, _ in raw_err), default=None)
    return out
if __name__ == '__main__':
    res = {}
    mode = sys.argv[1]
    if mode == 'repro':
        for k in range(5000, 5010):
            res[f'S13_cal{k}'] = run_one('S13', D / f'4f_dump_S13_cal{k}.json', D / f'4e_fixD_S13_0_cal{k}.json')
            print('repro', k, {x: res[f'S13_cal{k}'][x] for x in ('raw_accepted', 'raw_out_gate', 'repro_ok_mismatch', 'repro_max_err_diff_mm')}, flush=True)
    else:
        for slot in ('S13', 'S19', 'S24'):
            for cond in ('cal', 'ext'):
                if slot == 'S13' and cond == 'ext':
                    continue
                for k in range(5000, 5010):
                    p = D / f'4f_dump_{slot}_{cond}{k}.json'
                    res[f'{slot}_{cond}{k}'] = run_one(slot, p)
    json.dump(res, open(D / f'4f_eval_{mode}.json', 'w'), indent=1)
    print('written', mode, len(res))
