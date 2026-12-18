"""Build and verify the frozen held-out calibration draw list (heldout_draws.json). Dev tooling, simulation only.

Draws: 80000 + 10k (k = 0..99) and 90000 + 10k (k = 0..79), 180 in all, used in list order.
Derived calibration seeds of a draw d: d + 1000 r and d + 1000 r + 7 for r = 0..2 (inhand_calibration.produce,
handeye_sim.simulate_board). Palm frame seed: 3,000,000 + 2 d, and its bootstrap seed 3,000,000 + 2 d + 1.
Checks: no duplicate among all derived seeds of the listed draws; no intersection with the derived seeds of draws used
before (listed in PRIOR) or with the palm seeds of dev draws. Refuses to overwrite an existing file.

Usage: python -B validation/december/heldout611/make_heldout_draws.py [--check]
"""
import hashlib, json, sys
from pathlib import Path

OUT = Path(__file__).with_name('heldout_draws.json')
FRAME_SEED_BASE = 3_000_000
PRIOR = {  # calibration draw ranges used before this list was frozen (inclusive)
    '4a/4b extrinsic draws 5000-5009': (5000, 5009), '4g2 natural 8101-8106': (8101, 8106), '4g2 offset 8131-8132': (8131, 8132),
    '4g2b 8201-8208': (8201, 8208), 'combined dev 9201-9209': (9201, 9209), 'dev 40000-40299': (40000, 40299),
    'heldout611 dev 70000-70199': (70000, 70199)}


def derived(d):
    return [d + 1000 * r + k for r in range(3) for k in (0, 7)]


def palm(d):
    return [FRAME_SEED_BASE + 2 * d, FRAME_SEED_BASE + 2 * d + 1]


def build():
    return [80000 + 10 * k for k in range(100)] + [90000 + 10 * k for k in range(80)]


def verify(draws):
    seeds = [s for d in draws for s in derived(d)]
    assert len(draws) >= 180 and len(set(draws)) == len(draws)
    assert len(set(seeds)) == len(seeds), 'derived seeds collide within the held-out list'
    ps = [s for d in draws for s in palm(d)]
    assert len(set(ps)) == len(ps), 'palm seeds collide'
    prior = {s for a, b in PRIOR.values() for d in range(a, b + 1) for s in derived(d)}
    prior_palm = {s for a, b in PRIOR.values() for d in range(a, b + 1) for s in palm(d) + [FRAME_SEED_BASE + d, FRAME_SEED_BASE + d + 1]}
    assert not set(seeds) & prior, 'held-out derived seeds intersect previously used draws'
    assert not set(ps) & prior_palm, 'held-out palm seeds intersect dev palm seeds'
    assert not set(seeds) & set(ps)
    return dict(n_draws=len(draws), n_derived_seeds=len(seeds), n_palm_seeds=len(ps), prior_ranges=PRIOR)


if __name__ == '__main__':
    draws = build()
    info = verify(draws)
    if '--check' in sys.argv:
        d = json.loads(OUT.read_text())
        assert d['draws'] == draws
        verify(d['draws'])
        print('ok', hashlib.sha256(OUT.read_bytes()).hexdigest())
    else:
        rec = dict(schema='heldout611_draws/1', frozen='2026-12-17', simulation_only=True,
                   rule='80000+10k (k=0..99) then 90000+10k (k=0..79), used in list order; never used for development',
                   derived_seed_rule='d+1000r and d+1000r+7, r=0..2', palm_frame_seed_rule=f'{FRAME_SEED_BASE}+2d (bootstrap +1)',
                   verification=info, draws=draws)
        with OUT.open('x') as f:
            f.write(json.dumps(rec, indent=1) + '\n')
        print('wrote', OUT, hashlib.sha256(OUT.read_bytes()).hexdigest())
