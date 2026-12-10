"""Step 10: one fork carrying the combined library_override for one or more families.

  python -I -B build_library_fork.py --name np-dry-lib-pillar-bd \
      --library out/library_pillar.json --library out/library_back_door.json            # plan + validate, no write
  python -I -B build_library_fork.py --name np-dry-lib-pillar-bd --library ... --create  # create the fork
  python -I -B build_library_fork.py --name t-lib --library out/library_trim.json --create --allow-no-seat  # new family, no seat

Reads the 'settings_snippet' of each library_<family>.json (from summarize.py), merges them (same family twice is an
error), validates the merged snippet with the real part_library.set_override of the base fork, then copies the base and
writes library_override into its onboard-settings.json. The new fork is validated again from its own directory.

Built-in families (pillar, back door, hatch): base hatch-hj, library_override only (unchanged behaviour).
A new family (registry new_family true, e.g. trim): the base is its registry base_fork, its mesh folder is
copied from mesh_source_fork, and the settings carry mesh_part_override and family_options {key: {no_shipped: true,
pick_offset_max_m, seat}} (np_common.family_recipe). no_shipped needs a generated entry for every source slot 1-15
(part_library.set_override checks it). Rule used here: a cell counts as validated only if its evidence in the summary
starts with 'lane-validated'. Each of the family's own cells must be validated, else the build stops. Screen-only cells
are dropped from the entries (recorded). The other slots (1-15 minus the family's cells) get one copy of the best-ordered
entry with cells set to exactly those slots (the catch-all). The family never occupies those slots, so the copy is never
used by the family; the stock-layout assumption is recorded in out/build_<name>.json, and verify marks the catch-all.
The library must have been summarised with the registry seat: its 'seat' must equal the registry seat, else the build
refuses (a seat change means a new summary).
Created forks are listed in out/created_forks.json; remove np-dry forks with: np_common.py cleanup.

Lanes for the final fork are run by you, with run.sh (fork suffix after genlib-, e.g. the --name value without
the onboard-frozen-stock-genlib- prefix), once per source cell in the library's cells.
"""
import argparse, copy, os, sys
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from np_common import (FAMILIES, OUT, GENLIB, SETTINGS_REL, load_json, write_json, log, fork_root, base_root, base_for, override_check,
                       check_name, family_recipe, create_fork, add_family_spec_arg, registry_seat, seat_matches, mesh_check_for)

SLOTS = list(range(1, 16))
STOCK_ASSUMPTION = ('the new key is stocked only at its registry cells (batch_physics.py: back_door, pillar and hatch each '
                    'carry five cells, *5); the catch-all slots are never ordered for this family')


def validated_cells(meta):
    """Cells of one summary entry whose evidence starts with 'lane-validated'. Screen-only, feasible-only and vetoed
    cells do not count."""
    return sorted(int(c) for c in meta['cells'] if str(meta['evidence'][str(c)]).startswith('lane-validated'))


def merge(paths):
    """Merged library_override, the sources, the families, and for each key the summary entries (same order as the
    snippet entries, so their evidence can be read). A registry new family needs an absolute-bar summary whose recorded
    seat is the registry seat."""
    merged, sources, fams, metas = {}, [], [], {}
    for p in paths:
        lib = load_json(p)
        if 'exclude_seeds' not in lib:
            raise SystemExit(f'{p}: no exclude_seeds key (made before screen-seed exclusion); rerun summarize.py '
                             f'with --exclude-seeds')
        # every screen seed of every screen record must be excluded in the summary (no override here: rerun summarize)
        excl = set(lib['exclude_seeds'])
        for n, r in sorted((lib.get('screen_records') or {}).items()):
            if r.get('screen_seeds') is None:
                raise SystemExit(f'{p}: the screen record of fork {n} names no screen_seeds; nothing merged')
            miss = sorted(set(r['screen_seeds']) - excl)
            if miss:
                raise SystemExit(f'{p}: fork {n}: its screen seeds {miss} are not in exclude_seeds {sorted(excl)}; nothing '
                                 f'merged (rerun summarize.py with them excluded)')
        if not lib['entries']:
            raise SystemExit(f'{p}: no entries for {lib["family"]}; nothing to merge (rerun summarize)')
        if lib['family'] not in FAMILIES:
            raise SystemExit(f'{p}: family {lib["family"]!r} is not in the registry')
        fam = lib['family']
        spec = FAMILIES[fam]
        if spec['new_family']:
            if lib.get('new_family') is not True or not lib.get('abs_bar'):
                raise SystemExit(f'{p}: {fam} is a registry new family: the summary needs new_family true and abs_bar '
                                 f'(absolute bar, no control). Rerun summarize.py.')
            if lib.get('pipeline_key') != spec['key']:
                raise SystemExit(f'{p}: pipeline_key {lib.get("pipeline_key")!r}, registry {spec["key"]!r}')
            if 'screen_records' not in lib:
                raise SystemExit(f'{p}: {fam} summary has no screen_records (made before screen records). Rerun summarize.py.')
            if 'seat' not in lib:
                raise SystemExit(f'{p}: no seat recorded for {fam} (summary made before seats were recorded). Rerun summarize.py.')
            want = registry_seat(fam)
            if not seat_matches(lib['seat'], want):
                raise SystemExit(f'{p}: summary seat {lib["seat"] if lib["seat"] == "none" else "(set)"} differs from the registry '
                                 f'seat of {fam} ({"none" if want is None else "set"}). Rerun summarize.py with the registry seat.')
        fams.append(fam)
        sources.append(dict(file=p, family=fam, entries=len(lib['entries'])))
        for key, entries in lib['settings_snippet']['library_override'].items():
            if key in merged:
                raise SystemExit(f'{key} appears in more than one library file')
            if len(entries) != len(lib['entries']):
                raise SystemExit(f'{p}: snippet and entries differ in length for {key}')
            merged[key] = entries
            metas[key] = lib['entries']
    return merged, sources, sorted(set(fams)), metas


def cover_slots(family, entries, metas):
    """Entries for a no_shipped family. Only lane-validated cells count (evidence 'lane-validated...'). The family's own
    cells must all be validated; a validated cell outside the registry cells is refused (the stock assumption).
    The other slots 1-15 get one copy of the best-ordered entry with cells set to exactly those slots.
    Returns (entries, catch_all_slots, dropped_unvalidated_cells, validated_cells)."""
    spec = FAMILIES[family]
    kept, dropped = [], set()
    for e, meta in zip(entries, metas):
        good = validated_cells(meta)
        dropped |= set(e['cells']) - set(good)
        if good:
            e2 = copy.deepcopy(e)
            e2['cells'] = good
            kept.append(e2)
    covered = sorted({c for e in kept for c in e['cells']})
    outside = [c for c in covered if c not in spec['cells']]
    if outside:
        raise SystemExit(f'{family}: validated cells {outside} are not registry cells {spec["cells"]}. Either the registry '
                         f'cells are wrong or these cells must not be in the library.')
    missing = [c for c in spec['cells'] if c not in covered]
    if missing:
        raise SystemExit(f'{family}: no validated entry for its own cells {missing}. With no shipped entry, a cell with '
                         f'no validated grasp has nothing to run; the fork is not built. Run the lanes for those cells '
                         f'(or drop the cells from the registry) first.')
    extra = [s for s in SLOTS if s not in covered]
    out = copy.deepcopy(kept)
    if extra:
        first = copy.deepcopy(kept[0])
        first['cells'] = extra
        out.append(first)
    return out, extra, sorted(dropped - set(covered)), covered


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter, allow_abbrev=False)
    ap.add_argument('--name', required=True, help='fork suffix: directory onboard-frozen-stock-genlib-<name>')
    ap.add_argument('--library', action='append', required=True)
    ap.add_argument('--base', default=None, help='default: the family registry base (hatch-hj; base_fork for a new family)')
    ap.add_argument('--create', action='store_true')
    ap.add_argument('--allow-no-seat', action='store_true',
                    help='new family only: build without a seat (the box placement rule would apply to the mesh part)')
    add_family_spec_arg(ap)
    a = ap.parse_args()
    check_name(a.name)
    dst = fork_root(a.name)
    if os.path.lexists(dst):
        raise SystemExit(f'refusing to overwrite existing {dst}')
    merged, sources, fams, metas = merge(a.library)
    if len(fams) > 1 and any(FAMILIES[f]['new_family'] for f in fams):
        raise SystemExit(f'a new family cannot share a fork with other families: {fams}')
    if len(fams) > 1 and len({FAMILIES[f]['key'] for f in fams}) < len(fams):
        raise SystemExit(f'families {fams} share a pipeline key; one fork cannot carry both')
    family = fams[0]
    spec = FAMILIES[family]
    base = base_for(family, a.base)
    check_name(base)
    for s_ in sources:
        log(f'library {s_["file"]}: family {s_["family"]}, {s_["entries"]} entries')
    key = spec['key']
    catch_all, dropped, validated = [], [], []
    if spec['new_family']:
        merged[key], catch_all, dropped, validated = cover_slots(family, merged[key], metas[key])
        log(f'new family {family} (no shipped entry): validated cells {validated}; screen-only cells dropped {dropped}')
        log(f'  CATCH-ALL copy (not validated for {family}) for slots {catch_all}: {STOCK_ASSUMPTION}')
    # entries whose screen record says the rig rule was not applied are carried into the build json and log
    screen_marks = []
    if spec['new_family']:
        screen_marks = [dict(fork=m['fork'], cells=sorted(validated_cells(m)), rig_rule=m['rig_rule'], hard_rate=m.get('hard_rate'),
                             hard_pass=m.get('hard_pass'), gen_file=m.get('gen_file'), gen_sha256=m.get('gen_sha256'))
                        for m in metas[key] if m.get('rig_rule') is not None and validated_cells(m)]
        for sm in screen_marks:
            log(f'  RIG RULE NOT APPLIED {sm["fork"]} cells {sm["cells"]}: {sm["rig_rule"]}; gen {sm["gen_file"]}')
    lib_override, fo, mesh = family_recipe(family, merged, a.allow_no_seat) if spec['new_family'] else (merged, None, None)
    log('validating merged snippet with the base fork set_override: '
        + override_check(lib_override, base_root(base), fo, mesh_check_for(family) if spec['new_family'] else None))
    for k, ents in lib_override.items():
        for e in ents:
            log(f'  {k}: cells {e.get("cells")} entry pick mm '
                f'{[round(1000 * x, 1) for x in e["pick_offset"]]} gain {e.get("finger_gain")}')
    if fo is not None:
        log(f'  family_options {fo}')
        log(f'  mesh_part_override {mesh}')
    if not a.create:
        log('plan only (no --create): nothing written')
        return
    src = base_root(base)
    if 'library_override' in load_json(os.path.join(src, SETTINGS_REL)):
        raise SystemExit(f'base {base} settings already carry library_override')
    mesh_arg = dict(source=spec['mesh_source_fork'], dir=spec['mesh_dir']) if (fo and spec['mesh_dir']) else None
    create_fork(base, a.name, lib_override, fo, mesh_arg, created_by='build_library_fork.py')
    log(f'created {dst}')
    if spec['new_family']:
        rs = registry_seat(family)
        write_json(os.path.join(OUT, f'build_{a.name}.json'), dict(
            name=a.name, family=family, base=base, validated_cells=validated, catch_all_slots=catch_all,
            pipeline_key=spec['key'], dropped_unvalidated_cells=dropped, family_options=fo, mesh_part_override=mesh,
            seat='none' if rs is None else rs, stock_layout_assumption=STOCK_ASSUMPTION, screen_marks=screen_marks,
            note=('catch-all slots are never ordered for this family (it occupies its own cells); verify marks the '
                  'catch-all entries (catch_all true) and lists these slots')))
        log(f'wrote {os.path.join(OUT, "build_" + a.name + ".json")}')
    log(f'lane suffix for run.sh: {a.name}   (cd {GENLIB}/lanes && ./run.sh <lease> {a.name} <cell> <seeds...>)')


if __name__ == '__main__':
    main()
