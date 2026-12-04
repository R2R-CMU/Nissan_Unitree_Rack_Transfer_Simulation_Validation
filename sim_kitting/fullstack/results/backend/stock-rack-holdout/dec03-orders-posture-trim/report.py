"""Build results.json and a results table for a protocol directory from scored runs (read-only on run folders).

Usage (inside any cohort tree venv): PYTHONPATH=<tree> python report.py <study-dir>
Physical diagnosis is scorer-side (saved plant trajectory); nothing here is available to the controller.
"""
import json, math, statistics, subprocess, sys, os
from pathlib import Path

study = Path(sys.argv[1]).resolve()
plan = json.loads((study/'protocol.json').read_text())
R = Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
FAM = {'lh_upper_b_pillar': 'B-pillar', 'upper_hatch_finisher': 'Hatch', 'back_door_finisher': 'Back door'}
ROW = {0: 'top', 1: 'middle', 2: 'bottom'}


def interval(k, n, level=.95):
    """Clopper-Pearson interval by bisection on the binomial tail."""
    if n == 0: return (0., 1.)
    def tail(p, lo): # P(X>=k) if lo else P(X<=k)
        return sum(math.comb(n, i)*p**i*(1-p)**(n-i) for i in (range(k, n+1) if lo else range(0, k+1)))
    a = (1-level)/2
    def solve(f):
        lo, hi = 0., 1.
        for _ in range(60):
            mid = (lo+hi)/2
            lo, hi = (mid, hi) if f(mid) else (lo, mid)
        return (lo+hi)/2
    low = 0. if k == 0 else solve(lambda p: tail(p, True) < a)
    high = 1. if k == n else solve(lambda p: tail(p, False) > a)
    return (round(low, 3), round(high, 3))


def folder(cohort, c):
    tag = 'shipment' if c.get('source') is None else 's%02d' % c['source']
    by_arm = plan.get('profiles', {})
    profile = next((by_arm[k] for k, v in plan['arms'].items() if v == cohort and k in by_arm), plan['profile'])
    return R/f"{cohort}-{c['seed']}-{profile}-{tag}"


def diagnosis(f):
    cache = study/'diagnosis'/(f.name+'.json'); cache.parent.mkdir(exist_ok=True)
    if not cache.exists() or not cache.read_text().strip():
        out = subprocess.run([sys.executable, str(study/'diagnose.py'), str(f)], capture_output=True, text=True, env=os.environ)
        cache.write_text(out.stdout)
    return {r['order']: r for r in map(json.loads, cache.read_text().splitlines())}


result = dict(study=study.name, arms={}, rows=[])
for arm, cohort in plan['arms'].items():
    t = dict(cohort=cohort, runs=0, missing=0, requested=0, attempted=0, seated=0, unaided=0, drops=0, help_requests=0, seated_but_help_requested=0,
             held_at_help_request=0, unaided_cycle_s=[], final_state={}, stops={}, sim_seconds=0., wall_seconds=0., replay_passed=0, by_family={}, by_row={})
    for c in plan['cases']:
        f = folder(cohort, c)
        if not (f/'onboard-score.json').exists():
            t['missing'] += 1; continue
        s = json.loads((f/'onboard-score.json').read_text()); d = diagnosis(f)
        t['runs'] += 1; t['requested'] += s['requested']; t['sim_seconds'] += s['sim_seconds']; t['wall_seconds'] += s['wall_seconds']
        rp = f/'sensor-replay.json'
        t['replay_passed'] += bool(rp.exists() and json.loads(rp.read_text()).get('passed') and json.loads(rp.read_text()).get('max_command_delta') == 0)
        for k, o in enumerate(s['by_order']):
            if not o['attempted']: continue
            dg = d.get(k, {}); unaided = bool(o['accepted'] and not o['operator_intervention'])
            t['attempted'] += 1; t['seated'] += o['accepted']; t['unaided'] += unaided; t['drops'] += o['drop']; t['help_requests'] += o.get('robot_requested_help', o['operator_intervention'])
            t['seated_but_help_requested'] += bool(o['accepted'] and o['operator_intervention'])
            t['held_at_help_request'] += bool(dg.get('final_state') == 'held' and not o['accepted'])
            if unaided: t['unaided_cycle_s'].append(o['cycle_seconds'])
            state = 'seated' if o['accepted'] else dg.get('final_state', 'unknown')
            t['final_state'][state] = t['final_state'].get(state, 0)+1; t['stops'][o['stop']] = t['stops'].get(o['stop'], 0)+1
            for key, name in (('by_family', FAM[o['family']]), ('by_row', 'dest '+ROW[(o['destination']-1)//5])):
                b = t[key].setdefault(name, dict(attempted=0, seated=0, unaided=0, drops=0)); b['attempted'] += 1; b['seated'] += o['accepted']; b['unaided'] += unaided; b['drops'] += o['drop']
            result['rows'].append(dict(arm=arm, run=f.name, seed=c['seed'], kind=s['kind'], order=k+1, source=o['source'], destination=o['destination'], family=FAM[o['family']],
                                       seated=bool(o['accepted']), unaided=unaided, drop=bool(o['drop']), stop=o['stop'], cycle_s=o['cycle_seconds'],
                                       position_error_mm=o.get('position_error_mm'), angular_error_deg=o.get('angular_error_deg'), final_state=state,
                                       grip_lost_phase=dg.get('last_opposed_phase'), grip_fraction=dg.get('opposed_fraction_between')))
    n = t['attempted']
    t['ci95'] = dict(seated=interval(t['seated'], n), unaided=interval(t['unaided'], n), drops=interval(t['drops'], n))
    cyc = t.pop('unaided_cycle_s')
    t['unaided_cycle_s'] = dict(n=len(cyc), median=round(statistics.median(cyc), 2) if cyc else None, min=min(cyc) if cyc else None, max=max(cyc) if cyc else None)
    t['real_time_factor_under_shared_load'] = round(t['sim_seconds']/t['wall_seconds'], 3) if t['wall_seconds'] else None
    t['verified_parts_per_sim_hour_including_failures'] = round(3600*t['unaided']/t['sim_seconds'], 1) if t['sim_seconds'] else None
    result['arms'][arm] = t
(study/'results.json').write_text(json.dumps(result, indent=2)+'\n')
lines = ['| Arm | Cohort | Attempted | Seated (95% CI) | Unaided (95% CI) | Drops (95% CI) | Help requests | Seated but help requested | Still held at help request | Unaided cycle, sim s (median, range, n) |', '|---|---|---|---|---|---|---|---|---|---|']
for arm, t in result['arms'].items():
    n = t['attempted']; c = t['unaided_cycle_s']
    lines.append(f"| {arm} | `{t['cohort']}` | {n} | {t['seated']}/{n} {t['ci95']['seated']} | {t['unaided']}/{n} {t['ci95']['unaided']} | {t['drops']}/{n} {t['ci95']['drops']} | {t['help_requests']}/{n} | {t['seated_but_help_requested']} | {t['held_at_help_request']} | {c['median']} ({c['min']}–{c['max']}, n={c['n']}) |")
lines += ['', '| Arm | ' + ' | '.join(sorted({k for t in result['arms'].values() for k in list(t['by_family'])+list(t['by_row'])})) + ' |']
keys = sorted({k for t in result['arms'].values() for k in list(t['by_family'])+list(t['by_row'])}); lines.append('|---|'+'---|'*len(keys))
for arm, t in result['arms'].items():
    cell = lambda b: f"{b['seated']}/{b['attempted']} seated, {b['unaided']} unaided, {b['drops']} drops" if b else '–'
    lines.append(f'| {arm} | ' + ' | '.join(cell({**t['by_family'], **t['by_row']}.get(k)) for k in keys) + ' |')
lines += ['', '| Arm | Run | Cell | Family | Seated | Unaided | Drop | Stop | Cycle s | Pos err mm | Ang err ° | Final state | Grip lost in |', '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
for r in sorted(result['rows'], key=lambda r: (r['source'], r['seed'], r['arm'], r['order'])):
    lines.append(f"| {r['arm']} | `{r['run']}` | S{r['source']:02d}→D{r['destination']:02d} | {r['family']} | {'yes' if r['seated'] else 'no'} | {'yes' if r['unaided'] else 'no'} | {'yes' if r['drop'] else 'no'} | {r['stop']} | {r['cycle_s']} | {r['position_error_mm']} | {r['angular_error_deg']} | {r['final_state']} | {r['grip_lost_phase']} |")
(study/'results-table.md').write_text('\n'.join(lines)+'\n')
print(json.dumps({a: {k: t[k] for k in ('runs', 'missing', 'attempted', 'seated', 'unaided', 'drops', 'help_requests', 'final_state')} for a, t in result['arms'].items()}))
