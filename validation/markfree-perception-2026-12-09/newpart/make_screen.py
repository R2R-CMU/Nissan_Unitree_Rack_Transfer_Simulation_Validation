"""Step 6: create one screen fork per selected candidate, and print the lane commands for the screen.

Generalises genlib/make_forks.py (which was hardwired to pillar/back door pick lists, base genlib-ha and hatch-hj):
family and base come from the family registry, and nothing is overwritten.

  python -I -B make_screen.py --family pillar --source 8                  # plan only: prints names and commands
  python -I -B make_screen.py --family pillar --source 8 --create         # creates the forks (never overwrites)
  python -I -B make_screen.py --family pillar --source 8 --create --tag np-dry-   # dry run, names contain np-dry
                                                                                  # (each dry run needs a new tag: names and
                                                                                  #  records are never reused; retired, not deleted)
  python -I -B make_screen.py --family trim --source 2 --create --seeds 821 822 823 --allow-no-seat   # new family: see README

Each screen fork = copy of the base fork (registry base_fork; hatch-hj for the built-in families) with
library_override = {<pipeline key>: [entry]} (thumb_1 clamped, set_override validated in the pipeline venv).
Screen forks carry no 'cells', so the entry covers every source slot. A new family's screen forks carry the same
recipe as its library fork (no shipped entry, pick bound, seat, mesh folder), see np_common.family_recipe.

Created fork directories are listed in out/created_forks.json. Remove dry-run forks with
  python -I -B np_common.py cleanup

Lane commands are printed, not run. They use run.sh (interleaved control ha and generated fork, same seeds).
Screen convention from RESULT.md: 3 seeds (621-623) per candidate at one source cell for the built-in families; a new family
gives its screen seeds with --seeds (plan mode prints a placeholder until then). The top ones then get 10 more.
"""
import argparse, os, sys, time
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from np_common import (FAMILIES, GENLIB, OUT, SETTINGS_REL, SCREEN_SEEDS, RIG_RULE_UNSCREENED, HARD_PASS_MIN, clamp_entry,
                       load_json, log, base_for, base_root, override_check, check_name, family_recipe, create_fork,
                       add_family_spec_arg, fork_root, mesh_check_for, write_json, gen_path, gen_file, sha256_file,
                       screen_record_forks)

SEED_NOTE = 'planned at creation: the seeds to run. summarize.py checks the run directories at the screen cell'


def build_screen_forks(family, selection, tag):
    """One fork per selected candidate, with the rig-rule fields the screen record keeps. The hard-pass flag is computed
    here from hard_rate (not taken from the selection). The rig rule counts as applied only when the selection's min_rate
    is at least HARD_PASS_MIN, the candidate passes it, and the candidate was not a --screen-anyway pick; otherwise
    rig_rule holds the reason and rig_rule_applied is False."""
    sel_min = selection.get('min_rate')
    forks = []
    for c in selection['candidates']:
        e, clamped = clamp_entry(c['entry'])
        rate = c.get('hard_rate')
        hard_pass = rate is not None and rate >= HARD_PASS_MIN
        f = dict(name=f'{tag}{c["name"]}-scr', candidate=c['name'], posture=c['posture'],
                 gen_rank=c['gen_rank'], thumb_clamped=clamped,
                 entry=dict(pick_offset=e['pick_offset'], wrist=e['wrist'], hand_shut=e['hand_shut'],
                            finger_gain=e['finger_gain']))
        # what the screen record keeps per fork (summarize.py reads it back)
        f['rank'] = c['gen_rank']
        f['hard_rate'] = rate
        f['hard_pass'] = hard_pass
        f['min_rate'] = sel_min
        if c.get('rig_rule'):
            f['rig_rule'] = c['rig_rule']                    # a --screen-anyway candidate: its label, kept as written
        elif hard_pass and sel_min is not None and sel_min >= HARD_PASS_MIN:
            f['rig_rule'] = None                             # the rule was applied
        else:
            why = []
            if rate is None:
                why.append('hard_rate not recorded')
            elif not hard_pass:
                why.append(f'hard-pass {rate} < {HARD_PASS_MIN}')
            if sel_min is None:
                why.append('selection min_rate not recorded')
            elif sel_min < HARD_PASS_MIN:
                why.append(f'selection min_rate {sel_min} < {HARD_PASS_MIN}')
            f['rig_rule'] = f'{RIG_RULE_UNSCREENED}: ' + '; '.join(why) + ' (rule not applied)'
        f['rig_rule_applied'] = f['rig_rule'] is None
        forks.append(f)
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
    ap.add_argument('--base', default=None, help='default: the registry base (hatch-hj; base_fork for a new family)')
    ap.add_argument('--tag', default='', help='name prefix, e.g. np-dry- for a dry run')
    ap.add_argument('--seeds', type=int, nargs='+', default=None,
                    help='screen seeds (default 621 622 623 for the built-in families; REQUIRED with --create for a new family, '
                         'and plan mode then prints a <SEEDS> placeholder). Recorded per fork in the screen record as planned; '
                         'summarize.py checks the run directories.')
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
    if a.seeds is None:
        if spec['new_family']:
            if a.create:
                raise SystemExit('a new family --create needs --seeds (the screen seeds, e.g. --seeds 821 822 823)')
            seeds = None                                     # plan only: a new family's seeds are not 621-623 by default
        else:
            seeds = list(SCREEN_SEEDS)
    else:
        seeds = [int(x) for x in a.seeds]
        if len(set(seeds)) != len(seeds):
            raise SystemExit(f'--seeds has repeats: {seeds}')
    if spec['cells'] is not None and a.source not in spec['cells']:
        raise SystemExit(f'source {a.source} is not a {a.family} cell {spec["cells"]}')
    if not 1 <= a.source <= 15:
        raise SystemExit('source must be 1-15')
    forks = build_screen_forks(a.family, sel, a.tag)
    check_name(a.tag + 'x')
    check_name(base)
    named = screen_record_forks()
    for f in forks:
        check_name(f['name'])
        if f['name'] in named:
            msg = f'fork name {f["name"]} is already named in a screen record {named[f["name"]]}: use another --tag'
            if a.create:
                raise SystemExit(msg + ' (nothing created)')
            log('WARNING: ' + msg + ' (--create would refuse)')
        if a.create and os.path.lexists(fork_root(f['name'])):
            raise SystemExit(f'refusing to overwrite existing {fork_root(f["name"])} (nothing created)')
    key = spec['key']
    recipes = {}
    for f in forks:
        # recipe raises on a new family without a seat (unless --allow-no-seat): checked before anything is copied
        recipes[f['name']] = family_recipe(a.family, {key: [f['entry']]}, a.allow_no_seat)
    sel_stamp = time.strftime('%Y%m%d-%H%M%S')
    if a.create:
        check_base(base)
        for f in forks:
            lib, fo, _ = recipes[f['name']]
            override_check(lib, base_root(base), fo, mesh_check_for(a.family) if spec['new_family'] else None)  # before any copy
    log(f'{a.family} screen at source {a.source}: {len(forks)} forks from {sel_path}')
    if spec['new_family']:
        log(f'  base {base}')
    for f in forks:
        p = [round(1000 * x, 1) for x in f['entry']['pick_offset']]
        log(f'  {f["name"]:22s} {f["posture"]:11s} pick mm {p} gain {f["entry"]["finger_gain"]} '
            f'thumb_clamped {f["thumb_clamped"]}  exists={os.path.lexists(fork_root(f["name"]))}'
            + (f' [{f["rig_rule"]}]' if f.get('rig_rule') else ''))
    if spec['new_family']:
        log(f'  new family: family_options {recipes[forks[0]["name"]][1]}, mesh_part_override {recipes[forks[0]["name"]][2]}')
    if a.create:
        # the generator file and its hash are fixed before any fork is created
        if 'gen_sha256' in sel:
            gp, gsha, gnote = sel['gen_file'], sel['gen_sha256'], None
        else:
            gp = gen_file(a.family)
            gsha, gnote = sha256_file(gp), 'selection made without --gen: registry file hashed at screen time'
        suffix = f'_{a.tag.strip("-")}' if a.tag.strip('-') else ''
        rec_path = os.path.join(OUT, f'screen_{a.family}_src{a.source}{suffix}_{sel_stamp}.json')
        created = []
        try:
            for f in forks:
                lib, fo, mesh = recipes[f['name']]
                mesh_arg = dict(source=spec['mesh_source_fork'], dir=spec['mesh_dir']) if (fo and spec['mesh_dir']) else None
                dst = create_fork(base, f['name'], lib, fo, mesh_arg, created_by='make_screen.py')
                created.append(f)
                log(f'created {dst}')
        finally:
            # the record lists the forks that exist, even when a later create failed (so they are not left unrecorded)
            if created:
                recs = []
                for f in created:
                    recs.append(dict(name=f['name'], candidate=f['candidate'], rank=f['rank'], posture=f['posture'], base=base,
                                     source=a.source, screen_seeds=seeds, screen_seeds_note=SEED_NOTE, rig_rule=f['rig_rule'],
                                     rig_rule_applied=f['rig_rule_applied'], hard_rate=f['hard_rate'], hard_pass=f['hard_pass'],
                                     min_rate=f['min_rate'], gen_file=gp, gen_sha256=gsha, entry=f['entry']))
                write_json(rec_path, dict(family=a.family, source=a.source, base=base, selection=os.path.abspath(sel_path),
                                          screen_seeds=seeds, screen_seeds_note=SEED_NOTE, min_rate=sel.get('min_rate'),
                                          gen_file=gp, gen_sha256=gsha,
                                          rig_rule_unscreened=RIG_RULE_UNSCREENED,
                                          **({'gen_note': gnote} if gnote else {}), forks=recs,
                                          complete=len(created) == len(forks)))
                log(f'record {rec_path} ({len(created)} of {len(forks)} forks)')
    else:
        log('plan only (no --create): nothing written')
    seeds_txt = ' '.join(str(s) for s in seeds) if seeds else '<SEEDS e.g. 821 822 823>'
    log('\nLane commands (run them yourself; each runs the generated fork and the ha control on the same seeds):')
    log(f'cd {GENLIB}/lanes')
    for f in forks:
        log(f'./run.sh {a.lease} {f["name"]} {a.source} {seeds_txt}')
    log('# run.sh takes the fork suffix after genlib- (e.g. p13-scr for onboard-frozen-stock-genlib-p13-scr)')
    if seeds is None:
        log('# plan only: the screen seeds of a new family are not known until --seeds is given (--create needs it)')
    if spec['new_family']:
        log('# NOTE: run.sh also runs the ha control arm, which is the shipped pillar grasp for this key. A new family\'s '
            'summary (summarize.py, implied by the registry) does not read it; the control runs are not evidence for this part.')


if __name__ == '__main__':
    main()
