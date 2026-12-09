"""Summarise the v5 calibration evidence (read-only over out/*_v5*.jsonl and out/thresholds_v5.json).

Pass/fail for a run at the frozen turn-end limits (out/thresholds_v5.json): not dropped AND turn-end drift <= limit in mm
AND <= limit in deg. Lane and replay are scored with the same rule and the same run set. Runs with an error, or with no
lane truth, are counted and excluded from that family's rows (never counted as "no drop").
Usage: python -I calibration_summary.py"""
import json, os
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(HERE, 'out')


def load(name):
    return {json.loads(l)['run']: json.loads(l) for l in open(os.path.join(OUT, name)) if l.strip()}


truth = load('lane_truth_v5_genlib.jsonl'); truth.update(load('lane_truth_v5_gh_all.jsonl'))
full = load('replay_full_v5.jsonl'); held = load('replay_held_v5.jsonl')
TH = json.load(open(os.path.join(OUT, 'thresholds_v5.json')))['thresholds']
FAM = [('stock-genlib-pil1', 'pillar generated (pil1)', 'pillar'),
       ('stock-genlib-ha-s8', 'pillar control (ha-s8)', 'pillar'),
       ('stock-posture3-gh-a6-s11', 'pillar control (a6-s11, gh)', 'pillar'),
       ('stock-genlib-bd1', 'back door generated (bd1)', 'back_door'),
       ('stock-genlib-ha-s7', 'back door control (ha-s7)', 'back_door')]


def lane_pass(t, th):
    if t.get('error') or t.get('drop') or not t.get('drift_end_orient_mm_deg'):
        return False
    mm, deg = t['drift_end_orient_mm_deg']
    return mm <= th['turn_mm'] and deg <= th['turn_deg']


def rep_pass(r, th):
    if r.get('error') or r.get('drop') or not r.get('end_turn_mm_deg'):
        return False
    mm, deg = r['end_turn_mm_deg']
    return mm <= th['turn_mm'] and deg <= th['turn_deg']


print('lane truth (drop = part > 100 mm from grasp_center, or floor contact; accepted per onboard-score)')
for p, lab, th in FAM:
    rs = [r for k, r in truth.items() if k.startswith(p)]
    print(f'  {lab:32s} n={len(rs):2d} accepted={sum(1 for r in rs if r.get("score_accepted") is True):2d} '
          f'drops={sum(1 for r in rs if r.get("drop")):2d} errors={sum(1 for r in rs if r.get("error"))}')

print('\nreplay, full from reach_pre (pipeline commands, own scene): drop agreement with lane truth, same runs')
for p, lab, th in FAM:
    keys = [k for k in full if k.startswith(p)]
    usable = [k for k in keys if not full[k].get('error') and k in truth and not truth[k].get('error')]
    err = len(keys) - len(usable)
    rd = sum(1 for k in usable if full[k].get('drop'))
    ld = sum(1 for k in usable if truth[k].get('drop'))
    ag = sum(1 for k in usable if bool(full[k].get('drop')) == bool(truth[k].get('drop')))
    print(f'  {lab:32s} usable={len(usable):2d} (excluded {err}) replay_drops={rd:2d} lane_drops={ld:2d} agree={ag:2d}')

print('\nheld replay (reset to recorded close end, through orient_payload): frozen turn-end pass/fail, same runs')
for p, lab, th in FAM:
    t = TH[th]
    keys = [k for k in held if k.startswith(p)]
    usable = [k for k in keys if not held[k].get('error') and k in truth and not truth[k].get('error')]
    excl = len(keys) - len(usable)
    lp = sum(1 for k in usable if lane_pass(truth[k], t))
    rp = sum(1 for k in usable if rep_pass(held[k], t))
    ag = sum(1 for k in usable if lane_pass(truth[k], t) == rep_pass(held[k], t))
    # medians over runs neither dropped in lane nor in replay
    both = [k for k in usable if not truth[k].get('drop') and not held[k].get('drop') and truth[k].get('drift_end_orient_mm_deg') and held[k].get('end_turn_mm_deg')]
    lmm = np.median([truth[k]['drift_end_orient_mm_deg'][0] for k in both]) if both else float('nan')
    rmm = np.median([held[k]['end_turn_mm_deg'][0] for k in both]) if both else float('nan')
    print(f'  {lab:32s} usable={len(usable):2d} (excl {excl}) lane pass={lp:2d} replay pass={rp:2d} '
          f'per-run agree={ag:2d} | turn mm median (both ok, n={len(both)}) lane {lmm:.1f} replay {rmm:.1f} '
          f'| limit {t["turn_mm"]} mm / {t["turn_deg"]} deg')
