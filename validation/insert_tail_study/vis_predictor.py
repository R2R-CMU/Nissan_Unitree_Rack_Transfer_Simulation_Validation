"""Visual-check in-hand predictor (analysis only, never imported by the policy).

Usage: VIS_RUNS_ROOT=<run store> [VIS_PREDICTOR_OUT=<json>] python vis_predictor.py RUN [RUN ...]
Loss label = audit carry.lost_part (engine truth, the outcome; never a feature). Features are the policy-side
in-hand estimate against the grasp-plan pose (library T_part_hand), and finger closure and grip gap from the
per-step bus log. AUCs are rank-based with a stratified bootstrap 95% CI.
"""
import json, os, sys
import numpy as np
# Run store root (a directory of run folders), from the environment. No path is written into this file.
ST = os.environ.get('VIS_RUNS_ROOT', '')

def rot_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))

def feats(run):
    d = f'{ST}/{run}'
    a = json.load(open(d + '/audit.json'))
    lost = bool((a.get('carry') or {}).get('lost_part'))
    rec = dict(run=run, lost=lost)
    ihp = d + '/in_hand.json'
    ih = json.load(open(ihp)) if os.path.exists(ihp) else []
    rec['n_in_hand'] = len(ih)
    lib = json.load(open(d + '/library.json'))
    ob = json.load(open(d + '/observation.json'))
    cid = ob.get('candidate')
    if cid is None:   # observation.json can be overwritten by a dock-stage payload; state.json keeps the pick
        cid = json.load(open(d + '/state.json')).get('candidate', None)
    if cid is None:
        raise ValueError('no candidate id for ' + run)
    cand = [c for c in lib['candidates'] if c['id'] == cid][0]
    Tplan_w = np.linalg.inv(np.asarray(cand['T_part_hand'], float))   # grasp-plan wrist-to-part pose
    if ih and ih[0]['in_hand']['ok']:
        Tw = np.asarray(ih[0]['in_hand']['T_wrist_part'], float)
        rec['ih_ok'] = True
        rec['drift_trans_mm'] = float(np.linalg.norm(Tw[:3, 3] - Tplan_w[:3, 3]) * 1000)
        rec['drift_rot_deg'] = rot_deg(Tw[:3, :3].T @ Tplan_w[:3, :3])
    else:
        rec['ih_ok'] = False
    jo = json.load(open(d + '/order.json'))['joint_order']
    assert jo[0] == 'floating_base_joint' and all(n.startswith('part') for n in jo[44:]) and len(jo[1:44]) == 43
    order = jo[1:44]   # the 43 actuated joints, in sensor and control column order
    hand = [i for i, n in enumerate(order) if 'hand' in n]
    assert len(hand) == 14, len(hand)
    if not os.path.exists(d + '/phase_truth.json'):
        return rec   # no phase record (run without TRIM_TRUTH_PHASES): finger features are left out
    b = np.load(d + '/bus.npz')
    cs = [p for p in json.load(open(d + '/phase_truth.json')) if p.get('label') == 'carry_start'][0]['k']
    q = b['sensors'][:, :43][:, hand]
    u = b['ctrl'][:, hand]
    w0 = max(0, cs - 1000)
    rec['finger_closure_cs'] = float(np.mean(q[cs]))
    rec['grip_gap_1s'] = float(np.mean(np.abs(u[w0:cs] - q[w0:cs])))
    rec['effort_ctrl_1s'] = float(np.mean(np.abs(u[w0:cs])))
    return rec

def auc(x, y):
    x = np.asarray(x, float); y = np.asarray(y, bool)
    p, n = x[y], x[~y]
    return float(np.mean((p[:, None] > n[None, :]) + 0.5 * (p[:, None] == n[None, :])))

def boot(x, y, B=2000, seed=0):
    rng = np.random.default_rng(seed)
    x = np.asarray(x, float); y = np.asarray(y, bool)
    pos, neg = np.where(y)[0], np.where(~y)[0]
    out = []
    for _ in range(B):
        i = np.concatenate([rng.choice(pos, len(pos)), rng.choice(neg, len(neg))])
        out.append(auc(x[i], y[i]))
    return [float(np.percentile(out, 2.5)), float(np.percentile(out, 97.5))]

if __name__ == '__main__':
    runs = sys.argv[1:]
    if not ST:
        raise SystemExit('set VIS_RUNS_ROOT to the run store directory')
    R, skipped = [], []
    for r in runs:
        try:
            R.append(feats(r))
        except (FileNotFoundError, IndexError) as e:   # no carry-start phase: the run never reached the carry
            skipped.append(r)
    keep = [r for r in R if r.get('ih_ok')]
    res = dict(skipped_no_carry=skipped, n_runs=len(R), n_lost=sum(r['lost'] for r in R), n_with_estimate=len(keep),
               lost_with_estimate=sum(r['lost'] for r in keep), runs=R, auc={})
    for k in ('drift_trans_mm', 'drift_rot_deg', 'finger_closure_cs', 'grip_gap_1s', 'effort_ctrl_1s'):
        sub = [r for r in R if k in r]
        if len(sub) >= 4 and len({r['lost'] for r in sub}) == 2:
            x = [r[k] for r in sub]; y = [r['lost'] for r in sub]
            res['auc'][k] = dict(auc=auc(x, y), ci95=boot(x, y), n=len(sub), n_lost=int(sum(y)))
    out = os.environ.get('VIS_PREDICTOR_OUT')
    if out:
        json.dump(res, open(out, 'w'), indent=1)
    print(json.dumps({k: v for k, v in res.items() if k != 'runs'}, indent=1))
