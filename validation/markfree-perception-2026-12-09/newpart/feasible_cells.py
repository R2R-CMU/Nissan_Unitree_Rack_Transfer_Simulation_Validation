"""Step 4: per-candidate, per-source-cell walk-in feasibility with a clearance margin.

Wraps generator/feasibility/feasibility.py (F.evaluate_cell, the walk-in verdict used for validation). Inputs are either
a select.py output or screen forks already created (their onboard-settings.json entry is read):

  python -I -B feasible_cells.py --family pillar --selection out/select_pillar.json
  python -I -B feasible_cells.py --family back_door --forks b3-scr bd1-hc
  python -I -B feasible_cells.py --family trim --selection out/select_trim.json   (no model: every cell unknown)

Margin (--margin, default 0.03 m): the part seat is displaced by up to +-margin in x and y (Latin-hypercube samples,
--n-pert of them) with yaw +-12 deg, and the walk-in must still pass for >= 90% of samples. The 3 cm default is the
resolution floor: feasibility cannot resolve clearances below about 3 cm (arm sag, from the brief), so a smaller margin
would be a claim the check cannot make. Also reported: the walk-in fraction at the seat tolerance the validation used
(F.perturbations(), +-10 mm, nominal), so a cell that only passes at the nominal seat is visible.

Cells: only cells with a measured dock (feasibility.CONTROL_RUNS) are evaluated. Others are reported as
'unknown (no dock)' and are never counted as feasible. A family whose registry feasibility is 'none' (hatch: the
feasibility code does not cover the flange grasp; trim: the model is box-only) has no model: every cell is written as
'unknown (no feasibility model)'. Its cells come from --cells or the registry (hatch has none, so it needs --cells).

Output: newpart/out/feasible_<family>.json
"""
import argparse, os, sys, time
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from np_common import FAMILIES, GEN, OUT, add_family_spec_arg, clamp_entry, load_json, write_json, log, fork_entries, \
    check_name
FEAS = os.path.join(GEN, 'feasibility')
sys.path.append(FEAS)


def margin_perturbations(margin, n, seed=20261210):
    import feasibility as F
    rng = np.random.default_rng(seed)
    u = np.stack([(rng.permutation(n) + rng.random(n)) / n for _ in range(3)], 1)
    v = 2 * u - 1
    return [dict(dx=margin * v[i, 0], dy=margin * v[i, 1], dyaw=F.PERT_YAW * v[i, 2]) for i in range(n)]


def candidates_from_selection(path):
    sel = load_json(path)
    return [dict(name=c['name'], entry=c['entry']) for c in sel['candidates']]


def candidates_from_forks(family, names):
    from np_common import FAMILIES as FM
    key = FM[family]['key']
    out = []
    for name in names:
        ents = fork_entries(name, key)
        if len(ents) != 1:
            raise SystemExit(f'fork {name}: expected exactly one {key} entry, found {len(ents)}')
        e = ents[0]
        e2, _ = clamp_entry(dict(pick_offset=e['pick_offset'], wrist=e['wrist'], hand_shut=e['hand_shut'],
                                 finger_gain=e.get('finger_gain')))
        out.append(dict(name=name, entry=e2))
    return out


def evaluate(cands, family, cells, margin, n_pert, nominal=True):
    import feasibility as F
    model = F.Model()
    perts_m = margin_perturbations(margin, n_pert)
    results = {}
    for c in cands:
        per_cell = {}
        for n in cells:
            if n not in F.CONTROL_RUNS:
                per_cell[str(n)] = dict(status='unknown (no dock)')
                continue
            t0 = time.time()
            r = F.evaluate_cell(model, c['entry'], 'generated', n, None, perts=perts_m)
            rec = dict(dock=r['dock'], walk_frac_margin=r['walk_frac'], status_margin=r['verdict'],
                       walk_limiting=r['walk_limiting'][:2], seconds=round(time.time() - t0, 1))
            rec['status'] = r['verdict']
            if nominal:
                rn = F.evaluate_cell(model, c['entry'], 'generated', n, None, perts=None)
                rec['walk_frac_nominal'] = rn['walk_frac']
                rec['status_nominal'] = rn['verdict']
            per_cell[str(n)] = rec
            log(f'  {c["name"]:8s} cell {n:2d} dock {r["dock"]:8s} margin {r["walk_frac"]:.3f} -> {r["verdict"]}'
                + (f'  (nominal {rec["walk_frac_nominal"]:.3f})' if nominal else '') + f'  [{rec["seconds"]} s]')
        results[c['name']] = dict(entry=c['entry'], cells=per_cell)
    return results


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--family', required=True, choices=sorted(FAMILIES))
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--selection')
    src.add_argument('--forks', nargs='+')
    ap.add_argument('--margin', type=float, default=0.03)
    ap.add_argument('--n-pert', type=int, default=16)
    ap.add_argument('--cells', type=int, nargs='+', default=None)
    ap.add_argument('--no-nominal', action='store_true')
    ap.add_argument('--out', default=None)
    add_family_spec_arg(ap)
    a = ap.parse_args()
    spec = FAMILIES[a.family]
    if a.selection:
        sel_family = load_json(a.selection)['family']
        if sel_family != a.family:
            raise SystemExit(f'selection is for {sel_family}, not {a.family}')
    for n in (a.forks or []):
        check_name(n)
    cands = candidates_from_selection(a.selection) if a.selection else candidates_from_forks(a.family, a.forks)
    if not spec['feas']:
        # No feasibility model (hatch, trim): nothing is evaluated; every cell is marked unknown.
        cells = a.cells or spec['cells']
        if not cells:
            raise SystemExit(f'{a.family}: no feasibility model; pass --cells (the lane source cells) to mark')
        if spec['cells'] is not None and not set(cells) <= set(spec['cells']):
            raise SystemExit(f'{a.family}: cells {sorted(set(cells) - set(spec["cells"]))} are not this family\'s cells {spec["cells"]}')
        log(f'{a.family}: no feasibility model; marking {len(cands)} candidates x cells {cells} unknown')
        results = {c['name']: dict(entry=c['entry'], cells={str(n): dict(status='unknown (no feasibility model)')
                                                             for n in cells}) for c in cands}
        rule = 'no feasibility model for this family: every cell is unknown (no feasibility model)'
    else:
        cells = a.cells or spec['cells']
        bad = [n for n in cells if n not in spec['cells']]
        if bad:
            raise SystemExit(f'{a.family}: cells {bad} are not this family\'s cells {spec["cells"]}')
        log(f'{a.family}: {len(cands)} candidates x cells {cells}, margin {a.margin} m, {a.n_pert} samples')
        results = evaluate(cands, a.family, cells, a.margin, a.n_pert, nominal=not a.no_nominal)
        rule = 'feasible = walk-in >= 0.9 of margin samples at a measured dock; unknown (no dock) otherwise'
    out = dict(family=a.family, margin_m=a.margin, n_pert=a.n_pert, cells=cells,
               dock_cells=spec['dock_cells'], results=results, rule=rule)
    path = a.out or os.path.join(OUT, f'feasible_{a.family}.json')
    write_json(path, out)
    log(f'wrote {path}')


if __name__ == '__main__':
    main()
