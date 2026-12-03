"""Registered readouts on matched positions (seed x position attempted in both arms), scorer-side.
Uses the scorer's score files, the recorded trajectories, and the per-sighting replay logs in mechanism/fixq-<arm>/.
Usage: python paired.py   (run from this folder with any venv that has numpy)"""
import json, collections, statistics
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
R = Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
p = json.loads((HERE/'protocol.json').read_text())
ARMS = p['arms']
unaided = lambda o: bool(o['accepted'] and not o.get('robot_requested_help') and not o.get('operator_intervention'))

def run_dir(arm, seed): return R/f"{ARMS[arm]}-{seed}-head-wrist-rgbd-shipment"

def open_errors(arm, seed):
    """order index -> (planar estimate error in mm at the first tick of 'open', share of head frames with >=2 signs in the 2 s before)"""
    f = HERE/'mechanism'/f'fixq-{arm}'/(run_dir(arm, seed).name+'.json')
    log = json.loads(f.read_text())['log']
    t = np.load(run_dir(arm, seed)/'trajectory.npz', allow_pickle=True); tm, q = t['time'], t['qpos']
    out = {}
    for n in sorted({e['order'] for e in log}):
        L = [e for e in log if e['order'] == n]; op = [e for e in L if e['phase'] == 'open']
        if not op: continue
        e = op[0]; j = int(np.argmin(np.abs(tm - e['t'])))
        err = float(np.linalg.norm(np.array(e['est'][:2]) - q[j, :2])*1000)
        pre = [x for x in L if e['t']-2 <= x['t'] < e['t'] and x['ids'] is not None]
        out[n] = (err, (sum(len(x['ids']) >= 2 for x in pre)/len(pre)) if pre else None)
    return out

rows = []
for c in p['cases']:
    sc = {a: json.loads((run_dir(a, c['seed'])/'onboard-score.json').read_text()) for a in ARMS}
    oe = {a: open_errors(a, c['seed']) for a in ARMS}
    for n in range(15):
        rows.append(dict(seed=c['seed'], n=n, **{a: dict(o=sc[a]['by_order'][n], open=oe[a].get(n)) for a in ARMS}))
    print(c['seed'], ' | '.join('%s %d/%d unaided, stop %s, sim %.0f s' % (a, sum(unaided(o) for o in sc[a]['by_order']), sc[a]['attempted'], sc[a]['stop'], sc[a]['sim_seconds']) for a in ARMS))

both = [r for r in rows if all(r[a]['o']['attempted'] for a in ARMS)]
print('\nPositions attempted in both arms: %d' % len(both))
fam = lambda r: r['control']['o']['family']
for f in sorted({fam(r) for r in both}):
    rs = [r for r in both if fam(r) == f]
    print('  %-22s n=%2d unaided %s  drops %s' % (f, len(rs), ' v '.join(str(sum(unaided(r[a]['o']) for r in rs)) for a in ARMS), ' v '.join(str(sum(bool(r[a]['o']['drop']) for r in rs)) for a in ARMS)))
print('  all                    n=%2d unaided %s' % (len(both), ' v '.join(str(sum(unaided(r[a]['o']) for r in both)) for a in ARMS)))

print('\nError at the first head-camera fix after hand-open, ALL positions with a logged hand-open (registered primary)')
for f in sorted({r['control']['o']['family'] for r in rows}):
    for a in ARMS:
        e = np.array([r[a]['open'][0] for r in rows if r[a]['o']['family'] == f and r[a]['open']])
        print('  %-22s %-9s n=%2d median %4.1f mm  p90 %4.1f  within 8 mm %2d' % (f, a, len(e), np.median(e), np.percentile(e, 90), (e <= 8).sum()))
print('\nSame readout, positions with a hand-open in both arms (post-hoc secondary)')
opened = [r for r in both if all(r[a]['open'] for a in ARMS)]
for f in sorted({fam(r) for r in opened}):
    rs = [r for r in opened if fam(r) == f]
    for a in ARMS:
        e = np.array([r[a]['open'][0] for r in rs]); s = [r[a]['open'][1] for r in rs if r[a]['open'][1] is not None]
        print('  %-22s %-9s n=%2d median %4.1f mm  p90 %4.1f  within 8 mm %2d  >=2 signs %.0f%%' % (f, a, len(rs), np.median(e), np.percentile(e, 90), (e <= 8).sum(), 100*np.mean(s)))
    w = sum((r['candidate']['open'][0] <= 8) and not (r['control']['open'][0] <= 8) for r in rs); l = sum((r['control']['open'][0] <= 8) and not (r['candidate']['open'][0] <= 8) for r in rs)
    print('  %-22s paired: within 8 mm only with signs %d, only without %d' % ('', w, l))

print('\nBack doors seated, of those that reached hand-open (all positions, not matched)')
for a in ARMS:
    bd = [r[a] for r in rows if r[a]['o']['family'] == 'back_door_finisher' and r[a]['open']]
    wi = [x for x in bd if x['open'][0] <= 8]; be = [x for x in bd if x['open'][0] > 8]
    print('  %-9s %d of %d (within 8 mm %d/%d, beyond %d/%d); of physically released %d of %d' % (a, sum(x['o']['accepted'] for x in bd), len(bd), sum(x['o']['accepted'] for x in wi), len(wi), sum(x['o']['accepted'] for x in be), len(be),
          sum(r[a]['o']['accepted'] for r in rows if r[a]['o']['family'] == 'back_door_finisher' and r[a]['o'].get('physically_released')), sum(1 for r in rows if r[a]['o']['family'] == 'back_door_finisher' and r[a]['o'].get('physically_released'))))

print('\nCycle time of unaided placements (s): ' + ' v '.join('%s median %.1f n=%d' % (a, statistics.median([r[a]['o']['cycle_seconds'] for r in rows if unaided(r[a]['o'])]), sum(unaided(r[a]['o']) for r in rows)) for a in ARMS))
print('Cycle time, positions unaided in both arms: ' + ' v '.join('%.1f' % statistics.median([r[a]['o']['cycle_seconds'] for r in both if all(unaided(r[b]['o']) for b in ARMS)]) for a in ARMS))
