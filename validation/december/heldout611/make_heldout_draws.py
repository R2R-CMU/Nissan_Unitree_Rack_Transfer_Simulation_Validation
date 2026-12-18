"""Build and verify a frozen held-out calibration draw list. Dev tooling, simulation only.

Lists (--list, default heldout611):
  heldout611  validation/december/heldout611/heldout_draws.json (SPENT; frozen 2026-12-17, never rewritten):
              80000 + 10k (k = 0..99) and 90000 + 10k (k = 0..79).
  heldout_v2  validation/december/heldout_v2/heldout_draws.json (frozen 2026-12-18):
              85000 + 10k (k = 0..99) and 95000 + 10k (k = 0..79).
180 draws each, used in list order.
Derived calibration seeds of a draw d: d + 1000 r and d + 1000 r + 7 for r = 0..2 (inhand_calibration.produce,
handeye_sim.simulate_board). Palm frame seed: 3,000,000 + 2 d, and its bootstrap seed 3,000,000 + 2 d + 1.
Checks: no duplicate among all derived seeds of the listed draws; no intersection with the derived seeds of draws used
before (the list's PRIOR ranges, which for heldout_v2 include the spent heldout611 list) or with their palm seeds (both
frame-seed rules, 3,000,000 + 2 d and the older 3,000,000 + d). With --used FILE (a scan of the run stores: JSON with a
'draws' object keyed by draw) every scanned draw must lie inside a PRIOR range and its seeds must miss the list's seeds.
Refuses to overwrite an existing file.

Usage: python -B validation/december/heldout611/make_heldout_draws.py [--list NAME] [--check] [--used SCAN.json]
"""
import hashlib, json, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
FRAME_SEED_BASE = 3_000_000
PRIOR = {  # calibration draw ranges used before the heldout611 list was frozen (inclusive); unchanged since 2026-12-17
    '4a/4b extrinsic draws 5000-5009': (5000, 5009), '4g2 natural 8101-8106': (8101, 8106), '4g2 offset 8131-8132': (8131, 8132),
    '4g2b 8201-8208': (8201, 8208), 'combined dev 9201-9209': (9201, 9209), 'dev 40000-40299': (40000, 40299),
    'heldout611 dev 70000-70199': (70000, 70199)}
PRIOR_V2 = dict(PRIOR, **{  # everything used or reserved before heldout_v2 was frozen (store scan 2026-12-18 included)
    'heldout611 dev incl. kill tests 70000-70999': (70000, 70999), 'dev 75000-75999': (75000, 75999),
    'dev 76000-76999': (76000, 76999), 'heldout611 frozen list (spent) 80000-80990': (80000, 80990),
    'heldout611 frozen list (spent) 90000-90790': (90000, 90790), 'gate-1 dev pass 60000-60260': (60000, 60260)})
LISTS = {
    'heldout611': dict(out=HERE / 'heldout_draws.json', prior=PRIOR, frozen='2026-12-17', schema='heldout611_draws/1',
                       starts=(80000, 90000),
                       rule='80000+10k (k=0..99) then 90000+10k (k=0..79), used in list order; never used for development'),
    'heldout_v2': dict(out=HERE.parent / 'heldout_v2' / 'heldout_draws.json', prior=PRIOR_V2, frozen='2026-12-18',
                       schema='heldout_draws/2', starts=(85000, 95000),
                       rule='85000+10k (k=0..99) then 95000+10k (k=0..79), used in list order; never used for development'),
}


def derived(d):
    return [d + 1000 * r + k for r in range(3) for k in (0, 7)]


def palm(d):
    return [FRAME_SEED_BASE + 2 * d, FRAME_SEED_BASE + 2 * d + 1]


def build(name='heldout611'):
    a, b = LISTS[name]['starts']
    return [a + 10 * k for k in range(100)] + [b + 10 * k for k in range(80)]


def verify(draws, prior=PRIOR, used=()):
    seeds = [s for d in draws for s in derived(d)]
    assert len(draws) >= 180 and len(set(draws)) == len(draws)
    assert len(set(seeds)) == len(seeds), 'derived seeds collide within the held-out list'
    ps = [s for d in draws for s in palm(d)]
    assert len(set(ps)) == len(ps), 'palm seeds collide'
    prior_draws = {d for a, b in prior.values() for d in range(a, b + 1)}
    prior_seeds = {s for d in prior_draws for s in derived(d)}
    prior_palm = {s for d in prior_draws for s in palm(d) + [FRAME_SEED_BASE + d, FRAME_SEED_BASE + d + 1]}
    assert not set(seeds) & prior_seeds, 'held-out derived seeds intersect previously used draws'
    assert not set(ps) & prior_palm, 'held-out palm seeds intersect dev palm seeds'
    assert not set(seeds) & set(ps)
    info = dict(n_draws=len(draws), n_derived_seeds=len(seeds), n_palm_seeds=len(ps), prior_ranges=prior)
    if used:
        uncovered = sorted(d for d in used if d not in prior_draws)
        assert not uncovered, f'scanned draws outside every PRIOR range: {uncovered[:10]}'
        assert not set(seeds) & {s for d in used for s in derived(d)}, 'derived seeds intersect scanned draws'
        assert not set(ps) & {s for d in used for s in palm(d) + [FRAME_SEED_BASE + d, FRAME_SEED_BASE + d + 1]}
        info['scanned_draws_checked'] = len(used)
    return info


def main(argv):
    name = argv[argv.index('--list') + 1] if '--list' in argv else 'heldout611'
    spec = LISTS[name]
    used = sorted(int(k) for k in json.loads(Path(argv[argv.index('--used') + 1]).read_text())['draws']) if '--used' in argv else ()
    draws = build(name)
    info = verify(draws, spec['prior'], used)
    if '--check' in argv:
        d = json.loads(spec['out'].read_text())
        assert d['draws'] == draws
        verify(d['draws'], spec['prior'], used)
        print('ok', name, hashlib.sha256(spec['out'].read_bytes()).hexdigest(), json.dumps({k: v for k, v in info.items() if k != 'prior_ranges'}))
    else:
        if used:
            info.pop('scanned_draws_checked')                 # the frozen file does not depend on the scan file
        rec = dict(schema=spec['schema'], frozen=spec['frozen'], simulation_only=True, rule=spec['rule'],
                   derived_seed_rule='d+1000r and d+1000r+7, r=0..2', palm_frame_seed_rule=f'{FRAME_SEED_BASE}+2d (bootstrap +1)',
                   verification=info, draws=draws)
        if name == 'heldout611':
            rec['schema'] = 'heldout611_draws/1'
        with spec['out'].open('x') as f:
            f.write(json.dumps(rec, indent=1) + '\n')
        print('wrote', spec['out'], hashlib.sha256(spec['out'].read_bytes()).hexdigest())


if __name__ == '__main__':
    main(sys.argv[1:])
