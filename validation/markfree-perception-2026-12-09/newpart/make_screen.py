"""Step 6: create one screen fork per selected candidate, and print the lane commands for the screen.

Generalises genlib/make_forks.py (which was hardwired to pillar/back door pick lists, base genlib-ha and hatch-hj):
family and base come from the family registry, and nothing is overwritten.

  python -I -B make_screen.py --family pillar --source 8                  # plan only: prints names and commands
  python -I -B make_screen.py --family pillar --source 8 --create         # creates the forks (never overwrites)
  python -I -B make_screen.py --family pillar --source 8 --create --tag np-dry-   # dry run, names contain np-dry
  python -I -B make_screen.py --family trim --source 2 --create --allow-no-seat   # new family: see README

Each screen fork = copy of the base fork (registry base_fork; hatch-hj for the built-in families) with
library_override = {<pipeline key>: [entry]} (thumb_1 clamped, set_override validated in the pipeline venv).
Screen forks carry no 'cells', so the entry covers every source slot. A new family's screen forks carry the same
recipe as its library fork (no shipped entry, pick bound, seat, mesh folder), see np_common.family_recipe.

Created fork directories are listed in out/created_forks.json. Remove dry-run forks with
  python -I -B np_common.py cleanup

Lane commands are printed, not run. They use run.sh (interleaved control ha and generated fork, same seeds).
Screen convention from RESULT.md: 3 seeds (621-623) per candidate at one source cell; the top ones then get 10 more.
"""
import argparse, os, sys
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from np_common import (FAMILIES, GENLIB, OUT, SETTINGS_REL, SCREEN_SEEDS, clamp_entry, load_json, log, base_for,
                       base_root, override_check, check_name, family_recipe, create_fork, add_family_spec_arg, fork_root)


def build_screen_forks(family, selection, tag):
    forks = []
    for c in selection['candidates']:
        e, clamped = clamp_entry(c['entry'])
        forks.append(dict(name=f'{tag}{c["name"]}-scr', candidate=c['name'], posture=c['posture'],
                          gen_rank=c['gen_rank'], thumb_clamped=clamped,
                          entry=dict(pick_offset=e['pick_offset'], wrist=e['wrist'], hand_shut=e['hand_shut'],
                                     finger_gain=e['finger_gain'])))
    return forks


def check_base(base):
    src = base_root(base)
    if not os.path.isdir(src):
        raise SystemExit(f'base fork missing: {src}')
    if 'library_override' in load_json(os.path.join(src, SETTINGS_REL)):
        raise SystemExit(f'base {base} settings already carry library_override')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--family', required=True, choices=sorted(FAMILIES))
    ap.add_argument('--selection', default=None)
    ap.add_argument('--source', type=int, required=True, help='1-based source cell the screen runs at')
    ap.add_argument('--base', default=None, help='default: the registry base (hatch-hj, or newpart-ib for a new family)')
    ap.add_argument('--tag', default='', help='name prefix, e.g. np-dry- for a dry run')
    ap.add_argument('--seeds', type=int, nargs='+', default=list(SCREEN_SEEDS))
    ap.add_argument('--create', action='store_true')
    ap.add_argument('--allow-no-seat', action='store_true',
                    help='new family only: create without a seat (the box placement rule would apply to the mesh part)')
    ap.add_argument('--lease', default='<lease>')
    add_family_spec_arg(ap)
    a = ap.parse_args()
    spec = FAMILIES[a.family]
    base = base_for(a.family, a.base)
    sel_path = a.selection or os.path.join(OUT, f'select_{a.family}.json')
    sel = load_json(sel_path)
    if sel['family'] != a.family:
        raise SystemExit(f'selection {sel_path} is for {sel["family"]}, not {a.family}')
    if spec['cells'] is not None and a.source not in spec['cells']:
        raise SystemExit(f'source {a.source} is not a {a.family} cell {spec["cells"]}')
    if not 1 <= a.source <= 15:
        raise SystemExit('source must be 1-15')
    forks = build_screen_forks(a.family, sel, a.tag)
    check_name(a.tag + 'x')
    check_name(base)
    for f in forks:
        check_name(f['name'])
        if a.create and os.path.lexists(fork_root(f['name'])):
            raise SystemExit(f'refusing to overwrite existing {fork_root(f["name"])} (nothing created)')
    key = spec['key']
    recipes = {}
    for f in forks:
        # recipe raises on a new family without a seat (unless --allow-no-seat): checked before anything is copied
        recipes[f['name']] = family_recipe(a.family, {key: [f['entry']]}, a.allow_no_seat)
    if a.create:
        check_base(base)
        for f in forks:
            lib, fo, _ = recipes[f['name']]
            override_check(lib, base_root(base), fo)   # set_override before any copy
    log(f'{a.family} screen at source {a.source}: {len(forks)} forks from {sel_path}')
    if spec['new_family']:
        log(f'  base {base}')
    for f in forks:
        p = [round(1000 * x, 1) for x in f['entry']['pick_offset']]
        log(f'  {f["name"]:22s} {f["posture"]:11s} pick mm {p} gain {f["entry"]["finger_gain"]} '
            f'thumb_clamped {f["thumb_clamped"]}  exists={os.path.lexists(fork_root(f["name"]))}')
    if spec['new_family']:
        log(f'  new family: family_options {recipes[forks[0]["name"]][1]}, mesh_part_override {recipes[forks[0]["name"]][2]}')
    if a.create:
        for f in forks:
            lib, fo, mesh = recipes[f['name']]
            mesh_arg = dict(source=spec['mesh_source_fork'], dir=spec['mesh_dir']) if (fo and spec['mesh_dir']) else None
            dst = create_fork(base, f['name'], lib, fo, mesh_arg, created_by='make_screen.py')
            log(f'created {dst}')
    else:
        log('plan only (no --create): nothing written')
    seeds = ' '.join(str(s) for s in a.seeds)
    log('\nLane commands (run them yourself; each runs the generated fork and the ha control on the same seeds):')
    log(f'cd {GENLIB}/lanes')
    for f in forks:
        log(f'./run.sh {a.lease} {f["name"]} {a.source} {seeds}')
    log('# run.sh takes the fork suffix after genlib- (e.g. p13-scr for onboard-frozen-stock-genlib-p13-scr)')
    if spec['new_family']:
        log('# NOTE: run.sh also runs the ha control arm, which is the shipped pillar grasp for this key. A new family\'s '
            'summary (summarize.py --new-family) does not read it; the control runs are not evidence for this part.')


if __name__ == '__main__':
    main()
