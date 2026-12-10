"""Step 5: pick N diverse candidates from generator output (hard-pass survivors only).

Usage:  /home/r2r/.local/share/r2r-grasp-lib/venv/bin/python -I -B select.py --family pillar --n 6 [--family-spec PATH]
        ... select.py --family trim --gen gen_trim_v1_chord5mm.json --screen-anyway 6   (lane screen, see below)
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
from np_common import (FAMILIES, OUT, RIG_RULE_UNSCREENED, HARD_PASS_MIN, add_family_spec_arg, check_entry, clamp_entry,
                       gen_path, sha256_file, load_json, write_json, log)


def hard_rate(B):
    if not B:
        return 0.0
    return sum(1 for b in B if b['lifted'] and b['extracted'] and not b['dropped']) / len(B)


def rig_label(rate, min_rate):
    """rig_rule of a --screen-anyway candidate: the rule was not applied, and the label says whether it would have passed."""
    op = '>=' if rate >= min_rate else '<'
    return f'{RIG_RULE_UNSCREENED}: hard-pass {rate:.3f} {op} {min_rate} (rule not applied)'


def load_rows(family, gen_p):
    """Every generator top entry with its hard-pass rate and its pick-bound violations (no rule applied yet)."""
    spec = FAMILIES[family]
    g = load_json(gen_p)
    if g.get('family') != spec['generator_family']:
        raise SystemExit(f'{gen_p} is for generator family {g.get("family")!r}, not {spec["generator_family"]!r}')
    rows = []
    for t in g['top']:
        raw = t['entry']
        e, clamped = clamp_entry({'pick_offset': raw['pick_offset_part_m'], 'wrist': raw['wrist_part'],
                                  'hand_shut': raw['hand_shut'], 'finger_gain': raw['finger_gain']})
        rate = hard_rate(t.get('B_trials', []))
        rows.append(dict(gen_rank=t['rank'], posture=raw['posture'], hard_rate=round(rate, 4), thumb_clamped=clamped,
                         entry=e, rate=rate, bound=check_entry(e, spec['pick_max'])))
    return g, rows


def split_pool(rows, min_rate):
    """The hard-pass rule (lifted, extracted, not dropped in >= min_rate of the B trials) and the pick bound."""
    pool, rejected = [], []
    for r in rows:
        why = []
        if r['rate'] < min_rate:
            why.append(f'hard-pass {r["rate"]:.3f} < {min_rate}')
        why += r['bound']
        rec = dict(gen_rank=r['gen_rank'], posture=r['posture'], hard_rate=r['hard_rate'], thumb_clamped=r['thumb_clamped'])
        if why:
            rejected.append(dict(rec, reasons=why))
        else:
            pool.append(dict(rec, entry=r['entry']))
    return pool, rejected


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
    ap.add_argument('--n', type=int, default=None, help='candidates to pick (default 6); not used with --screen-anyway')
    ap.add_argument('--min-rate', type=float, default=HARD_PASS_MIN,
                    help='hard-pass threshold (default %s). Below it, a candidate is a screen selection: make_screen.py marks it rig_rule.' % HARD_PASS_MIN)
    ap.add_argument('--gen', default=None, metavar='FILE',
                    help='generator output to read instead of the registry gen file (a path, or a name under generator/out); '
                         'its path and sha256 are written to the output')
    ap.add_argument('--screen-anyway', type=int, default=None, metavar='N',
                    help='lane screen only: take the N best entries by generator rank that pass the pick bound, WITHOUT the '
                         'hard-pass rule. Each is marked rig_rule "%s" in the output. The rig is not a valid ranker '
                         '(generator/README.md v5), so the rule only discards; this option is explicit and recorded.' % RIG_RULE_UNSCREENED)
    ap.add_argument('--out', default=None)
    add_family_spec_arg(ap)
    a = ap.parse_args()
    if a.screen_anyway is not None and a.n is not None:
        log(f'WARNING: --n {a.n} is ignored with --screen-anyway; the N is {a.screen_anyway}')
    if a.n is None:
        a.n = 6
    letter = FAMILIES[a.family]['letter']
    gen_p = gen_path(a.family, a.gen)
    g, rows = load_rows(a.family, gen_p)
    pool, rejected = split_pool(rows, a.min_rate)
    log(f'{a.family}: {len(g["top"])} entries with B trials, {len(pool)} survivors, {len(rejected)} rejected')
    for r in rejected:
        log(f'  rejected gen rank {r["gen_rank"]:2d} ({r["posture"]}): ' + '; '.join(r['reasons']))
    extra = {}
    if a.gen is not None:
        extra['gen_file'] = gen_p
        extra['gen_sha256'] = sha256_file(gen_p)
    if a.screen_anyway is None:
        chosen = select_diverse(pool, a.n)
        cands = []
        for c in chosen:
            cands.append(dict(name=f'{letter}{c["gen_rank"]}', family=a.family, gen_rank=c['gen_rank'], posture=c['posture'],
                              hard_rate=c['hard_rate'], thumb_clamped=c['thumb_clamped'], entry=c['entry']))
        n_out = a.n
        note = 'pool = generator top-15 (B trials) only; gen_rank is for traceability, not ordering'
    else:
        if a.screen_anyway < 1:
            raise SystemExit('--screen-anyway needs N >= 1')
        valid = sorted((r for r in rows if not r['bound']), key=lambda r: r['gen_rank'])
        if len(valid) < a.screen_anyway:
            raise SystemExit(f'--screen-anyway {a.screen_anyway}: only {len(valid)} entries pass the pick bound')
        cands = []
        for r in valid[:a.screen_anyway]:
            cands.append(dict(name=f'{letter}{r["gen_rank"]}', family=a.family, gen_rank=r['gen_rank'], posture=r['posture'],
                              hard_rate=r['hard_rate'], thumb_clamped=r['thumb_clamped'], entry=r['entry'],
                              rig_rule=rig_label(r['rate'], a.min_rate), hard_pass=r['rate'] >= a.min_rate))
        n_out = len(cands)
        extra['screen_anyway'] = a.screen_anyway
        note = ('LANE SCREEN, NOT A RIG SELECTION: top N by generator rank that pass the pick bound; the hard-pass rule '
                'was not applied to them (rig_rule). Lane results decide.')
        log(f'  --screen-anyway {a.screen_anyway}: taken by generator rank, rig rule not applied')
    for c in cands:
        p = np.array(c['entry']['pick_offset']) * 1000
        log(f'  {c["name"]:5s} {c["posture"]:11s} pick mm ({p[0]:6.1f},{p[1]:6.1f},{p[2]:6.1f}) '
            f'hard {c["hard_rate"]:.3f} clamped {c["thumb_clamped"]}'
            + (f' [{c["rig_rule"]}]' if 'rig_rule' in c else ''))
    out = dict(family=a.family, n=n_out, min_rate=a.min_rate, pool_size=len(pool),
               rejected=rejected, candidates=cands, note=note, **extra)
    path = a.out or os.path.join(OUT, f'select_{a.family}.json')
    if a.screen_anyway is not None and os.path.exists(path):
        # a screen selection over an earlier one: say so (the hash identifies the replaced file)
        log(f'WARNING: replacing existing {path} (sha256 {sha256_file(path)[:16]}...)')
    write_json(path, out)
    log(f'wrote {path}')


if __name__ == '__main__':
    main()
