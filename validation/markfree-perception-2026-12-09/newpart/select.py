"""Step 5: pick N diverse candidates from generator output (hard-pass survivors only).

Usage:  /home/r2r/.local/share/r2r-grasp-lib/venv/bin/python -I -B select.py --family pillar --n 6 [--family-spec PATH]
Writes  newpart/out/select_<family>.json. Families come from families.json (see np_common.load_families).

Survivor rule (stage B, the CPU hold filter): lifted AND extracted AND not dropped in >= --min-rate of the B trials
(default 0.9). Entries whose values break part_library.set_override limits are dropped (pick offset bound from the
registry, 0.06 for the built-in families); thumb_1 is clamped to -1.047 first (what the rig and the screen forks evaluated).

Only the generator's top 15 carry B trials, so the pool is the top-15 by rig rank, not all candidates.

Diversity: no rig score or rank orders the survivors. Round-robin over postures (the posture with the fewest picks so
far, ties broken by name), then within the posture the candidate that is farthest (min distance, pick offset in part
frame) from everything chosen so far. The first pick is the survivor of the first posture (alphabetical) nearest the centroid of all survivor pick
offsets. The generator rank is kept in the output for traceability only.
"""
import argparse, os, sys
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from np_common import FAMILIES, OUT, add_family_spec_arg, check_entry, clamp_entry, gen_file, load_json, write_json, log


def hard_rate(B):
    if not B:
        return 0.0
    return sum(1 for b in B if b['lifted'] and b['extracted'] and not b['dropped']) / len(B)


def load_pool(family, min_rate):
    spec = FAMILIES[family]
    g = load_json(gen_file(family))
    if g.get('family') != spec['generator_family']:
        raise SystemExit(f'{spec["gen"]} is for generator family {g.get("family")!r}, not {spec["generator_family"]!r}')
    pool, rejected = [], []
    for t in g['top']:
        raw = t['entry']
        e, clamped = clamp_entry({'pick_offset': raw['pick_offset_part_m'], 'wrist': raw['wrist_part'],
                                  'hand_shut': raw['hand_shut'], 'finger_gain': raw['finger_gain']})
        rate = hard_rate(t.get('B_trials', []))
        why = []
        if rate < min_rate:
            why.append(f'hard-pass {rate:.3f} < {min_rate}')
        why += check_entry(e, spec['pick_max'])
        rec = dict(gen_rank=t['rank'], posture=raw['posture'], hard_rate=round(rate, 4), thumb_clamped=clamped)
        if why:
            rejected.append(dict(rec, reasons=why))
        else:
            pool.append(dict(rec, entry=e))
    return g, pool, rejected


def select_diverse(pool, n):
    if not pool:
        return []
    picks = np.array([c['entry']['pick_offset'] for c in pool], float)
    centre = picks.mean(axis=0)
    postures = sorted({c['posture'] for c in pool})
    chosen = []                                   # indices into pool
    remaining = set(range(len(pool)))
    while remaining and len(chosen) < n:
        counts = {p: sum(1 for i in chosen if pool[i]['posture'] == p) for p in postures}
        avail = [p for p in postures if any(pool[i]['posture'] == p for i in remaining)]
        posture = min(avail, key=lambda p: (counts[p], p))
        cand = [i for i in remaining if pool[i]['posture'] == posture]
        if not chosen:
            pick = min(cand, key=lambda i: (np.linalg.norm(picks[i] - centre), tuple(picks[i])))
        else:
            cs = picks[chosen]
            pick = max(cand, key=lambda i: (np.min(np.linalg.norm(cs - picks[i], axis=1)), tuple(-picks[i])))
        chosen.append(pick)
        remaining.discard(pick)
    return [pool[i] for i in chosen]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--family', required=True, choices=sorted(FAMILIES))
    ap.add_argument('--n', type=int, default=6)
    ap.add_argument('--min-rate', type=float, default=0.9)
    ap.add_argument('--out', default=None)
    add_family_spec_arg(ap)
    a = ap.parse_args()
    letter = FAMILIES[a.family]['letter']
    g, pool, rejected = load_pool(a.family, a.min_rate)
    log(f'{a.family}: {len(g["top"])} entries with B trials, {len(pool)} survivors, {len(rejected)} rejected')
    for r in rejected:
        log(f'  rejected gen rank {r["gen_rank"]:2d} ({r["posture"]}): ' + '; '.join(r['reasons']))
    chosen = select_diverse(pool, a.n)
    cands = []
    for c in chosen:
        cands.append(dict(name=f'{letter}{c["gen_rank"]}', family=a.family, gen_rank=c['gen_rank'], posture=c['posture'],
                          hard_rate=c['hard_rate'], thumb_clamped=c['thumb_clamped'], entry=c['entry']))
    for c in cands:
        p = np.array(c['entry']['pick_offset']) * 1000
        log(f'  {c["name"]:5s} {c["posture"]:11s} pick mm ({p[0]:6.1f},{p[1]:6.1f},{p[2]:6.1f}) '
            f'hard {c["hard_rate"]:.3f} clamped {c["thumb_clamped"]}')
    out = dict(family=a.family, n=a.n, min_rate=a.min_rate, pool_size=len(pool),
               rejected=rejected, candidates=cands,
               note='pool = generator top-15 (B trials) only; gen_rank is for traceability, not ordering')
    path = a.out or os.path.join(OUT, f'select_{a.family}.json')
    write_json(path, out)
    log(f'wrote {path}')


if __name__ == '__main__':
    main()
