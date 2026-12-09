"""Step 10: one fork carrying the combined library_override for one or more families.

  python -I -B build_library_fork.py --name np-dry-lib-pillar-bd \
      --library out/library_pillar.json --library out/library_back_door.json            # plan + validate, no write
  python -I -B build_library_fork.py --name np-dry-lib-pillar-bd --library ... --create  # create the fork

Reads the 'settings_snippet' of each library_<family>.json (from summarize.py), merges them (same family twice is an
error), validates the merged snippet with the real part_library.set_override of the base fork, then copies the base
(default onboard-frozen-stock-genlib-hatch-hj) and writes library_override into its onboard-settings.json. The new fork
is validated again from its own directory. Nothing is run. Created forks are listed in out/created_forks.json; remove
np-dry forks with: np_common.py cleanup.

Lanes for the final fork are run by you, with run.sh (fork suffix after genlib-, e.g. the --name value without
the onboard-frozen-stock-genlib- prefix), once per source cell in the library's cells.
"""
import argparse, json, os, shutil, sys
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from np_common import (BASE_DEFAULT, SETTINGS_REL, FORK_PREFIX, GENLIB, load_json, write_json, log, fork_root,
                       base_root, override_check, verify_fork, manifest_add, check_name)


def merge(paths):
    merged, sources = {}, []
    for p in paths:
        lib = load_json(p)
        if 'exclude_seeds' not in lib:
            raise SystemExit(f'{p}: no exclude_seeds key (made before screen-seed exclusion); rerun summarize.py '
                             f'with --exclude-seeds')
        if not lib['entries']:
            raise SystemExit(f'{p}: no entries for {lib["family"]}; nothing to merge (rerun summarize)')
        sources.append(dict(file=p, family=lib['family'], entries=len(lib['entries'])))
        for key, entries in lib['settings_snippet']['library_override'].items():
            if key in merged:
                raise SystemExit(f'{key} appears in more than one library file')
            merged[key] = entries
    return merged, sources


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--name', required=True, help='fork suffix: directory onboard-frozen-stock-genlib-<name>')
    ap.add_argument('--library', action='append', required=True)
    ap.add_argument('--base', default=BASE_DEFAULT)
    ap.add_argument('--create', action='store_true')
    a = ap.parse_args()
    check_name(a.name)
    check_name(a.base)
    dst = fork_root(a.name)
    if os.path.lexists(dst):
        raise SystemExit(f'refusing to overwrite existing {dst}')
    merged, sources = merge(a.library)
    for s_ in sources:
        log(f'library {s_["file"]}: family {s_["family"]}, {s_["entries"]} entries')
    log('validating merged snippet with the base fork set_override: ' + override_check(merged, base_root(a.base)))
    for key, ents in merged.items():
        for e in ents:
            log(f'  {key}: cells {e.get("cells")} entry pick mm '
                f'{[round(1000 * x, 1) for x in e["pick_offset"]]} gain {e.get("finger_gain")}')
    if not a.create:
        log('plan only (no --create): nothing written')
        return
    src = base_root(a.base)
    if 'library_override' in load_json(os.path.join(src, SETTINGS_REL)):
        raise SystemExit(f'base {a.base} settings already carry library_override')
    manifest_add(dst, created_by='build_library_fork.py')    # listed before the copy, so a partial copy can be cleaned up
    shutil.copytree(src, dst, symlinks=True, ignore=shutil.ignore_patterns('__pycache__'))
    sp = os.path.join(dst, SETTINGS_REL)
    s = load_json(sp)
    s['library_override'] = merged
    write_json(sp, s)
    v = verify_fork(dst)
    log('new fork verified from disk (its own set_override): ' + json.dumps(v['override_keys']))
    log(f'created {dst}')
    log(f'lane suffix for run.sh: {a.name}   (cd {GENLIB}/lanes && ./run.sh <lease> {a.name} <cell> <seeds...>)')


if __name__ == '__main__':
    main()
