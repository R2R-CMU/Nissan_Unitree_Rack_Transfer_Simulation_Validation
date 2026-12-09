"""Step 6: create one screen fork per selected candidate, and print the lane commands for the screen.

Generalises genlib/make_forks.py (which was hardwired to pillar/back door pick lists, base genlib-ha and hatch-hj):
family and base are parameters, and nothing is overwritten.

  python -I -B make_screen.py --family pillar --source 8                  # plan only: prints names and commands
  python -I -B make_screen.py --family pillar --source 8 --create         # creates the forks (never overwrites)
  python -I -B make_screen.py --family pillar --source 8 --create --tag np-dry-   # dry run, names contain np-dry

Each screen fork = copy of the base fork (default onboard-frozen-stock-genlib-hatch-hj) with
library_override = {<pipeline key>: [entry]} (thumb_1 clamped, set_override validated in the pipeline venv).
Screen forks carry no 'cells', so the entry applies to whatever source is run.

Created fork directories are appended to out/created_forks.json. Remove dry-run forks with
  python -I -B np_common.py cleanup

Lane commands are printed, not run. They use run.sh (interleaved control ha and generated fork, same seeds).
Screen convention from RESULT.md: 3 seeds (621-623) per candidate at one source cell; the top ones then get 10 more.
"""
import argparse, os, shutil, sys
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from np_common import (FAMILIES, GENLIB, OUT, BASE_DEFAULT, SETTINGS_REL, SCREEN_SEEDS, clamp_entry,
                       load_json, write_json, log, fork_root, base_root, override_check, verify_fork, manifest_add,
                       check_name)


def build_screen_forks(family, selection, tag):
    key = FAMILIES[family]['key']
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


def create_fork(base, name, snippet):
    dst = fork_root(name)
    if os.path.lexists(dst):
        raise SystemExit(f'refusing to overwrite existing {dst}')
    manifest_add(dst, created_by='make_screen.py')    # listed before the copy, so a partial copy can be cleaned up
    shutil.copytree(base_root(base), dst, symlinks=True, ignore=shutil.ignore_patterns('__pycache__'))
    settings_path = os.path.join(dst, SETTINGS_REL)
    s = load_json(settings_path)
    s['library_override'] = snippet
    write_json(settings_path, s)
    v = verify_fork(dst)                    # the new fork's own part_library.set_override, read from disk
    log(f'  verified from disk: {v["override_keys"]}')
    return dst


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--family', required=True, choices=sorted(FAMILIES))
    ap.add_argument('--selection', default=None)
    ap.add_argument('--source', type=int, required=True, help='1-based source cell the screen runs at')
    ap.add_argument('--base', default=BASE_DEFAULT)
    ap.add_argument('--tag', default='', help='name prefix, e.g. np-dry- for a dry run')
    ap.add_argument('--seeds', type=int, nargs='+', default=list(SCREEN_SEEDS))
    ap.add_argument('--create', action='store_true')
    ap.add_argument('--lease', default='<lease>')
    a = ap.parse_args()
    sel_path = a.selection or os.path.join(OUT, f'select_{a.family}.json')
    sel = load_json(sel_path)
    if sel['family'] != a.family:
        raise SystemExit(f'selection {sel_path} is for {sel["family"]}, not {a.family}')
    if FAMILIES[a.family]['cells'] is not None and a.source not in FAMILIES[a.family]['cells']:
        raise SystemExit(f'source {a.source} is not a {a.family} cell {FAMILIES[a.family]["cells"]}')
    if not 1 <= a.source <= 15:
        raise SystemExit('source must be 1-15')
    forks = build_screen_forks(a.family, sel, a.tag)
    check_name(a.tag + 'x')
    for f in forks:
        check_name(f['name'])
        if a.create and os.path.lexists(fork_root(f['name'])):
            raise SystemExit(f'refusing to overwrite existing {fork_root(f["name"])} (nothing created)')
    check_name(a.base)
    if a.create:
        check_base(a.base)
        for f in forks:
            override_check({FAMILIES[a.family]['key']: [f['entry']]}, base_root(a.base))   # set_override before any copy
    key = FAMILIES[a.family]['key']
    log(f'{a.family} screen at source {a.source}: {len(forks)} forks from {sel_path}')
    for f in forks:
        p = [round(1000 * x, 1) for x in f['entry']['pick_offset']]
        log(f'  {f["name"]:22s} {f["posture"]:11s} pick mm {p} gain {f["entry"]["finger_gain"]} '
            f'thumb_clamped {f["thumb_clamped"]}  exists={os.path.lexists(fork_root(f["name"]))}')
    if a.create:
        for f in forks:
            snippet = {key: [f['entry']]}
            dst = create_fork(a.base, f['name'], snippet)
            log(f'created {dst}')
    else:
        log('plan only (no --create): nothing written')
    seeds = ' '.join(str(s) for s in a.seeds)
    log('\nLane commands (run them yourself; each runs the generated fork and the ha control on the same seeds):')
    log(f'cd {GENLIB}/lanes')
    for f in forks:
        log(f'./run.sh {a.lease} {f["name"]} {a.source} {seeds}')
    log('# run.sh takes the fork suffix after genlib- (e.g. p13-scr for onboard-frozen-stock-genlib-p13-scr)')


if __name__ == '__main__':
    main()
