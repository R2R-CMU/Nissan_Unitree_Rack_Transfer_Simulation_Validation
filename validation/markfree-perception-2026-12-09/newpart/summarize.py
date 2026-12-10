"""Step 9: tabulate screen and validation lanes against the control on the same seeds, and emit library_<family>.json.

  python -I -B summarize.py --family back_door --forks bd1-hc@1 --feasible out/feasible_back_door_forks.json --exclude-seeds 621-623 691-693
  python -I -B summarize.py --family hatch --forks h7-scr@7 --exclude-seeds 621-623 691-693
  python -I -B summarize.py --family hatch --forks h7-scr@7 --exclude-seeds none   (no seed was used to select the fork)
  python -I -B summarize.py --family trim --forks id-t3-scr@3                 (registry new family: no control; NAME@RANK required;
                                                                               the screen record gives the seeds and the generator file)

Fork spec: NAME or NAME@RANK. NAME is the fork suffix (onboard-frozen-stock-genlib-NAME). With @RANK the fork's entry
is checked numerically against generator top[RANK] (thumb_1 clamped and finger_gain included), so a fork cannot drift
from the generator output. A fork of a registry new family must be given as NAME@RANK.
For a registry new family, every scored run of a fork must carry the registry recipe in provenance.policy_options
(family_options[key]: no_shipped true, pick_offset_max_m, seat; mesh_part_override[key] = mesh_dir), and the fork's own
onboard-settings.json must carry it too; otherwise the run (or fork) is named in an error and nothing is summarised. The
registry seat is recorded in the library JSON as 'seat' ({rotation, origin_height}, or 'none').
--feasible takes feasible_<family>.json files from feasible_cells.py. All of them must share one margin, and that margin
must be at least FEAS_MARGIN_FLOOR (0.03 m). A fork's feasibility record is found by fork name (with -scr stripped as a
fallback) and its stored entry must equal the fork's entry, else the run stops.

Pairing: for each fork and source cell, the score runs of the fork (stock-genlib-NAME-s<cell>lane-<seed>) are paired
with the shipped control (stock-genlib-ha-s<cell>lane-<seed>) on the seeds both have an onboard-score.json for. A registry
new family has no control arm: its runs stand alone (the ha control runs the shipped pillar grasp). --new-family on a
built-in family keeps its old meaning: control pairing with the absolute bar.
Each run must have by_order[0] with source == cell and family == the pipeline key. Run directories without a score
file are counted and listed, never as failures. A generated run in which the walk-in fell back to the shipped entry
(grasp_entry_fallback with blocked_entry == 0) is counted as NOT accepted for the generated grasp, and the count is
reported per cell.

Screen records. A fork made by make_screen.py --create has a screen record (out/screen_<family>_*.json) that names its
generator file (with sha256), its rank, its screen seeds (planned at creation, not proof that they were run) and its rig rule
mark. summarize finds it by fork name (or takes --screen-record PATH). For a registry new family every fork needs one, and
NAME@RANK is checked against the record's generator file (sha256 verified); the entries and report rows carry the record's
rig_rule, hard_rate, hard_pass, gen_file and gen_sha256, and a candidate whose rig rule was not applied gets '; rig rule not
applied' in its evidence.

Screen seeds. --exclude-seeds is REQUIRED for the built-in families. A screen record is then only checked against it: every
recorded screen seed must be excluded, else the summary stops unless --allow-screen-seeds REASON is given, and the override
is written into the library JSON ('screen_seed_override'). For a new family, without --exclude-seeds, the record gives the
seeds (the union over the forks, applied to every fork in this summary) after a check of the runs at the record's source cell:
a recorded seed with no run is a WARNING, and a run at that cell on a seed outside the record stops the summary (it may be a
screen run). Pass --exclude-seeds to decide. Every run at the screen cell of a record fork is listed with its seed.

--exclude-seeds: the seeds used to choose the candidates (the screen seeds): ints and/or ranges (691-693, 701). They are
removed from the pairs before any decision, so the screen that picked a candidate is not counted again in its own pass/fail.
Use "none" alone only if no seed was used for selection. Each report row prints the decision-seed counts and the all-seed
counts (including excluded seeds), and the excluded seeds are written to the library JSON as 'exclude_seeds'.

Stale runs. A run counts for a fork only if its provenance.policy_options.library_override[key] is the fork's current entry
(same_entry). A run that differs (or has no such record) is skipped and listed under 'stale_runs' in the library JSON, so
old runs of a recreated fork with the same name cannot count. For a new family, a run with the right entry whose registry
recipe (family_options, mesh_part_override) differs from the fork's own recipe is skipped the same way (the fork was
recreated); a run with the fork's recipe that fails the registry check still stops the summary.

Per (fork, cell), using by_order[0] of each run, on the decision seeds (paired seeds minus --exclude-seeds):
  Shipped-entry families (pillar, back_door, hatch; the default):
  lane_ok  = pairs >= max(1, --min-pairs) AND gen_acc >= ctl_acc - --margin (default 0) AND gen_drops <= ctl_drops
  (a tie goes in: equal acceptance and no more drops than control).
  Brand-new family (--new-family, no shipped entry): absolute bar, lane_ok = runs >= --abs-runs (10) AND
  acceptance >= --abs-acc (0.7) AND drops <= --abs-drops (1). Screen-only feasible cells with no lane runs are allowed
  only for a new family, flagged 'feasible, not lane-validated'.
Decision (lane evidence outranks the geometric check):
  - lane_ok cell: INCLUDED whatever the feasibility verdict. A verdict other than 'feasible' is recorded in
    'disagreements' (JSON and printout).
  - cell with pairs but not lane_ok, where the screen is bad (acceptance gap beyond --margin, or more drops than
    control): EXCLUDED, screen-only or not.
  - cell with pairs < --min-pairs and the screen not bad: INCLUDED only if feasible at the margin, marked
    'feasible, not lane-validated'.
  - cell with lane runs that failed validation (pairs >= min): EXCLUDED.
  - infeasible or marginal cell without lane validation: EXCLUDED. Never include an infeasible cell without lanes.
Hatch has no feasibility model: a lane_ok hatch cell is INCLUDED with feasibility 'unknown (no feasibility model)' and
lane_only = true. A hatch cell without lane validation is EXCLUDED.
Candidate cells are the cells with any run directory of this fork, plus cells the feasibility record marks feasible.

Order of entries: lane-validated cells first (the runtime takes the first entry covering a cell), then the number of
included cells, then validated acceptance. Overlapping cells between forks are warned about.

Output: newpart/out/library_<family>.json with 'entries' (one per fork with >= 1 included cell; each has 'cells',
'evidence' per cell, 'lane_only'), 'settings_snippet' (the four set_override fields plus 'cells' only), 'report' (one row
per candidate fork x cell), 'disagreements' and 'missing'. If no entry is included, nothing is written and the exit
status is 2.
"""
import argparse, glob, json, os, re, sys
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from np_common import (FAMILIES, RESULTS, OUT, LANE_TAG, SETTINGS_REL, clamp_entry, load_json, write_json, log,
                       fork_entries, fork_root, base_root, base_for, override_check, check_name, add_family_spec_arg, gen_file, mesh_check_for,
                       recipe_problems, registry_seat, find_screen_record, same_entry, sha256_file)

CONTROL = 'ha'
FEAS_MARGIN_FLOOR = 0.03
NO_MODEL = 'unknown (no feasibility model)'


def fallback_to_shipped(obj):
    """True if the run's record contains a grasp_entry_fallback event that backed out of the generated entry (index 0)."""
    if isinstance(obj, dict):
        if obj.get('event') == 'grasp_entry_fallback' and obj.get('blocked_entry') == 0:
            return True
        return any(fallback_to_shipped(v) for v in obj.values())
    if isinstance(obj, list):
        return any(fallback_to_shipped(v) for v in obj)
    return False


def cell_run_dirs(fork, cell):
    """seed -> run directory, for every run directory of this fork at this source cell (any seed, scored or not)."""
    pat = re.compile(r'^stock-genlib-' + re.escape(fork) + r'-s' + str(cell) + r'lane-(\d+)-' + re.escape(LANE_TAG) + r'$')
    dirs = {}
    for d in glob.glob(os.path.join(RESULTS, f'stock-genlib-{fork}-s{cell}lane-*-{LANE_TAG}')):
        m = pat.match(os.path.basename(d))
        if m:
            dirs[int(m.group(1))] = d
    return dirs


def screen_cell_runs(fork, cell):
    """seed -> True if it has a score file, for every run directory of this fork at this source cell (any seed)."""
    return {s: os.path.exists(os.path.join(d, 'onboard-score.json')) for s, d in cell_run_dirs(fork, cell).items()}


def run_dirs(fork, cell, key, family=None, entry=None, fork_recipe=None):
    """seed -> dict(accepted, drop, fallback) for runs with a score; plus the seeds that have no score file, and the
    stale runs (name, reason): runs whose provenance library_override[key] is not the fork's current entry (entry).
    family: a registry new family. Then every scored run's provenance.policy_options must carry that family's registry
    recipe (no_shipped, pick bound, seat, mesh folder), else the run stops the summary. Exception: a run that records a
    complete recipe (family_options[key] and mesh_part_override[key]) that differs from the fork's own recipe
    (fork_recipe = (family_options[key], mesh_part_override[key]) of the fork on disk) is stale (the fork was recreated)
    and is skipped. A run with a missing recipe entry stops the summary."""
    out, missing, stale = {}, [], []
    for seed, d in sorted(cell_run_dirs(fork, cell).items()):
        f = os.path.join(d, 'onboard-score.json')
        if not os.path.exists(f):
            missing.append(seed); continue
        s = load_json(f)
        if entry is not None:
            pol0 = (s.get('provenance') or {}).get('policy_options') or {}
            v = (pol0.get('library_override') or {}).get(key)
            v = [] if v is None else (v if isinstance(v, list) else [v])
            if len(v) != 1 or not isinstance(v[0], dict) or not same_entry(v[0], entry):
                stale.append((os.path.basename(d), f'library_override[{key}] of the run is not this fork entry'
                              if v else f'no library_override[{key}] in the run provenance'))
                continue
        if family is not None:
            pol = (s.get('provenance') or {}).get('policy_options')
            if pol is None:
                raise SystemExit(f'{d}: no provenance.policy_options, so it cannot be checked against the {family} recipe')
            run_recipe = ((pol.get('family_options') or {}).get(key), (pol.get('mesh_part_override') or {}).get(key))
            prob = recipe_problems(run_recipe[0], run_recipe[1], family)
            if prob:
                complete = isinstance(run_recipe[0], dict) and bool(run_recipe[0]) and bool(run_recipe[1])
                if fork_recipe is not None and complete and run_recipe != tuple(fork_recipe):
                    stale.append((os.path.basename(d), 'recipe of the run differs from the fork\'s registry recipe ('
                                  + '; '.join(prob) + ')'))
                    continue
                raise SystemExit(f'{d}: run recipe is not the {family} registry recipe: ' + '; '.join(prob))
        b = s['by_order'][0]
        if b.get('source') != cell:
            raise SystemExit(f'{d}: by_order[0].source is {b.get("source")}, expected {cell}')
        if b.get('family') != key:
            raise SystemExit(f'{d}: by_order[0].family is {b.get("family")}, expected {key}')
        fb = fallback_to_shipped(s)
        out[seed] = dict(accepted=bool(b['accepted']) and not fb, drop=bool(b['drop']), fallback=fb)
    return out, sorted(missing), sorted(stale)


def parse_seeds(tokens):
    """['691-693', '701'] -> sorted list of ints. ['none'] -> []. Anything else is refused."""
    if tokens == ['none']:
        return []
    out = set()
    for t in tokens:
        m = re.fullmatch(r'(\d+)(?:-(\d+))?', t)
        if not m:
            raise SystemExit(f'--exclude-seeds: {t!r} is not a seed (N) or a range (N-M); use "none" alone for no seeds')
        lo, hi = int(m.group(1)), int(m.group(2) or m.group(1))
        if hi < lo:
            raise SystemExit(f'--exclude-seeds: range {t} is reversed')
        out.update(range(lo, hi + 1))
    return sorted(out)


def tally(gen, ctl, seeds):
    """Counts over the given seeds for the generated arm and, when there is one (ctl not None), the control arm."""
    ga = sum(gen[s]['accepted'] for s in seeds)
    if ctl is None:
        return dict(n=len(seeds), gen_acc_n=ga, ctl_acc_n=None, gen_counts=f'{ga}/{len(seeds)}', ctl_counts=None,
                    gen_drops=sum(gen[s]['drop'] for s in seeds), ctl_drops=None)
    ca = sum(ctl[s]['accepted'] for s in seeds)
    return dict(n=len(seeds), gen_acc_n=ga, ctl_acc_n=ca, gen_counts=f'{ga}/{len(seeds)}', ctl_counts=f'{ca}/{len(seeds)}',
                gen_drops=sum(gen[s]['drop'] for s in seeds), ctl_drops=sum(ctl[s]['drop'] for s in seeds))


def gen_top_entry(path, rank):
    """Entry of generator top[rank] in the generator output at path (the one the fork was selected from)."""
    g = load_json(path)
    t = [x for x in g['top'] if x['rank'] == rank]
    if not t:
        raise SystemExit(f'generator top has no rank {rank}')
    r = t[0]['entry']
    e, _ = clamp_entry({'pick_offset': r['pick_offset_part_m'], 'wrist': r['wrist_part'], 'hand_shut': r['hand_shut'],
                        'finger_gain': r['finger_gain']})
    return e


def load_feasibility(paths, family):
    """Read feasible_<family>.json files. Returns (records by name, margin, files). One margin for all files."""
    records, margins, sources = {}, set(), []
    for p in paths:
        f = load_json(p)
        if f['family'] != family:
            raise SystemExit(f'feasibility file {p} is for {f["family"]}')
        if f.get('margin_m') is None:
            raise SystemExit(f'feasibility file {p} has no margin_m')
        margins.add(float(f['margin_m']))
        sources.append(p)
        for name, r in f['results'].items():
            if name in records:
                raise SystemExit(f'{name} appears in more than one feasibility file')
            records[name] = r
    if len(margins) > 1:
        raise SystemExit(f'feasibility files disagree on margin: {sorted(margins)}')
    margin = margins.pop() if margins else None
    if margin is not None and margin < FEAS_MARGIN_FLOOR - 1e-9:
        raise SystemExit(f'feasibility margin {margin} m is below the {FEAS_MARGIN_FLOOR} m floor; rerun with the default')
    return records, margin, sources


def resolve_feas(records, name, entry, family):
    """The feasibility record of this fork, checked against the fork's own entry. None if there is none."""
    if not FAMILIES[family]['feas']:
        return None
    for n in (name, re.sub(r'-scr$', '', name)):
        if n in records:
            rec = records[n]
            if not same_entry(rec['entry'], entry):
                raise SystemExit(f'feasibility record {n} has a different entry from fork {name}; rerun feasible_cells')
            return rec
    return None


def feas_status(rec, cell, family):
    if not FAMILIES[family]['feas']:
        return NO_MODEL
    if rec is None:
        return 'not checked'
    fc = rec.get('cells', {}).get(str(cell))
    return fc['status'] if fc else 'not checked'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter, allow_abbrev=False)
    ap.add_argument('--family', required=True, choices=sorted(FAMILIES))
    ap.add_argument('--forks', nargs='+', required=True)
    ap.add_argument('--feasible', nargs='*', default=[], help='feasible_<family>.json file(s) from feasible_cells.py')
    ap.add_argument('--margin', type=float, default=0.0,
                    help='shipped-entry families: allowed acceptance gap to control (fraction); 0 = acceptance >= control')
    ap.add_argument('--exclude-seeds', nargs='+', default=None, metavar='SEED',
                    help='Seeds used to choose the candidates (screen seeds), as ints and/or ranges (691-693 701). Removed '
                         'from every decision; "none" alone if no seed was used for selection. REQUIRED for the built-in '
                         'families; for a new family the default is the screen seeds of the screen records (checked). Must '
                         'include every recorded screen seed, else refused.')
    ap.add_argument('--allow-screen-seeds', default=None, metavar='REASON',
                    help='override the check that --exclude-seeds includes every recorded screen seed; REASON is written '
                         'into the library JSON (screen_seed_override). build_library_fork.py refuses such a JSON.')
    ap.add_argument('--screen-record', default=None, metavar='PATH',
                    help='screen record (out/screen_<family>_*.json) of the forks; default: found by fork name')
    ap.add_argument('--veto', nargs='*', action='extend', default=[], metavar='FORK@CELL=REASON',
                    help='recorded exclusion of a (fork, cell) on evidence this script cannot see, e.g. runs of a '
                         'library fork: h5-scr@15="lib3-hl 711-730: 10/20, 6 drops v 14/20, 2"; written into the JSON')
    ap.add_argument('--min-pairs', type=int, default=8)
    ap.add_argument('--new-family', action='store_true',
                    help='brand-new family with no shipped entry: absolute bar instead of the control comparison')
    ap.add_argument('--abs-acc', type=float, default=0.7, help='new family: minimum acceptance')
    ap.add_argument('--abs-runs', type=int, default=10, help='new family: minimum lane runs (pairs)')
    ap.add_argument('--abs-drops', type=int, default=1, help='new family: maximum drops over the runs')
    ap.add_argument('--base', default=None, help='default: the registry base (hatch-hj; base_fork for a new family)')
    ap.add_argument('--out', default=None)
    add_family_spec_arg(ap)
    a = ap.parse_args()
    reg_new = FAMILIES[a.family]['new_family']
    if reg_new:
        a.new_family = True          # a registered new family has no shipped control entry: never pair with ha
    # the screen record of every fork (refused for a new family without one)
    recs = {}
    for spec in a.forks:
        nm = spec.partition('@')[0]
        check_name(nm)
        hit = find_screen_record(nm, a.family, a.screen_record)
        if hit is None and reg_new:
            raise SystemExit(f'fork {nm}: no screen record for this new-family fork (make_screen.py --create writes '
                             f'out/screen_{a.family}_*.json); nothing summarised')
        if hit is not None:
            recs[nm] = hit
    rec_seeds = sorted({x for _, _, fr in recs.values() for x in (fr.get('screen_seeds') or [])})
    screen_override = None
    if a.allow_screen_seeds is not None and not a.allow_screen_seeds.strip():
        raise SystemExit('--allow-screen-seeds needs a REASON (non-empty text)')
    if a.exclude_seeds is None:
        if a.allow_screen_seeds is not None:
            log('--allow-screen-seeds not used: no --exclude-seeds given (the record seeds are the default)')
        no_rec = [spec.partition('@')[0] for spec in a.forks if spec.partition('@')[0] not in recs]
        if not reg_new:
            raise SystemExit('--exclude-seeds is REQUIRED for the built-in families (the screen seeds of the forks; a screen '
                             'record is only checked against it). Nothing summarised.')
        if no_rec or not recs:
            raise SystemExit(f'--exclude-seeds is required: no screen record gives the screen seeds of {no_rec or a.forks}')
        lacking = [n for n, (_, _, fr) in recs.items() if fr.get('screen_seeds') is None]
        if lacking:
            raise SystemExit(f'--exclude-seeds is required: the screen record of {lacking} has no screen_seeds')
        excl, excl_src = rec_seeds, 'screen record'
    else:
        excl = parse_seeds(a.exclude_seeds)
        excl_src = 'explicit'
        problems = []
        for n, (rpath, _, rfr) in sorted(recs.items()):
            if rfr.get('screen_seeds') is None:
                problems.append(f'{n}: its screen record {rpath} names no screen_seeds')
                continue
            miss = sorted(set(rfr['screen_seeds']) - set(excl))
            if miss:
                problems.append(f'{n}: screen seeds {miss} of {rpath} are not excluded')
        if problems:
            if a.allow_screen_seeds is None:
                raise SystemExit('--exclude-seeds does not include the screen seeds of the screen record(s): '
                                 + '; '.join(problems) + '. Add them, or give --allow-screen-seeds REASON to record an '
                                 'override. Nothing summarised.')
            screen_override = dict(reason=a.allow_screen_seeds.strip(), problems=problems)
            log('OVERRIDE (--allow-screen-seeds ' + repr(screen_override['reason']) + '): ' + '; '.join(problems))
        elif a.allow_screen_seeds is not None:
            log('--allow-screen-seeds not used: --exclude-seeds already includes every recorded screen seed')
    excl_set = set(excl)
    if recs:
        log(f'exclude seeds ({excl_src}): {excl or "none"}')
        for n, (rpath, rtop, rfr) in sorted(recs.items()):
            cell = rfr.get('source', rtop.get('source'))
            if cell is None:
                raise SystemExit(f'fork {n}: its screen record {rpath} names no source cell; nothing summarised')
            rseeds = sorted(rfr.get('screen_seeds') or [])
            runs = screen_cell_runs(n, cell)
            log(f'{n}: runs at its screen cell s{cell} (recorded screen seeds {rseeds}): '
                + (', '.join(f'seed {s}{"" if runs[s] else " (no score)"}{" [record]" if s in rseeds else " [not in record]"}'
                             for s in sorted(runs)) or 'none'))
            miss = [s for s in rseeds if s not in runs]
            extra = [s for s in sorted(runs) if s not in rseeds]
            if miss:
                log(f'WARNING {n}: recorded screen seeds {miss} have no run at s{cell}: the record is planned, not actual')
            if extra and excl_src == 'screen record':
                raise SystemExit(f'{n}: runs at s{cell} on seeds {extra} are not the screen seeds {rseeds} of the record {rpath}. '
                                 f'They may be screen runs made after the record. Decide with --exclude-seeds: the screen seeds '
                                 f'(plus any seeds to leave out), or exactly {rseeds} to count these runs. Nothing summarised.')
    rec_gens = {fr['gen_file'] for _, _, fr in recs.values() if 'gen_file' in fr}
    if len(rec_gens) > 1:
        raise SystemExit(f'the forks come from different generator outputs {sorted(rec_gens)}: summarise them separately')
    vetoes, vetoes_used = {}, set()
    for v in a.veto:
        fc, eq, why = v.partition('=')
        vf, at_, vc = fc.partition('@')
        vf, vc = vf.strip(), vc.strip()
        if not (eq and at_ and vf and why.strip() and re.fullmatch(r'[0-9]+', vc)):
            raise SystemExit(f'--veto {v!r}: expected FORK@CELL=REASON (CELL is the source cell, not the rank)')
        if (vf, int(vc)) in vetoes:
            raise SystemExit(f'--veto {vf}@{vc} given twice')
        vetoes[(vf, int(vc))] = why.strip()
    key = FAMILIES[a.family]['key']
    has_model = FAMILIES[a.family]['feas']
    need = max(1, a.min_pairs)
    if a.new_family:
        need = max(1, a.abs_runs)
    if has_model and not a.feasible:
        raise SystemExit(f'{a.family} has a feasibility model: pass --feasible')
    feas, feas_margin, feas_src = load_feasibility(a.feasible, a.family)
    entries, report, missing_all, disagreements, stale_all = [], [], {}, [], {}
    for spec in a.forks:
        name, at, rank = spec.partition('@')
        check_name(name)
        if at and not rank:
            raise SystemExit(f'fork spec {spec!r}: empty rank after @')
        if reg_new and not rank:
            raise SystemExit(f'fork spec {spec!r}: a fork of new family {a.family} needs NAME@RANK (its generator rank)')
        hit = recs.get(name)
        rec = None
        if hit is not None:
            rpath, _, rec = hit
            e0 = rec.get('entry')
            if not isinstance(e0, dict) or any(k not in e0 for k in ('pick_offset', 'wrist', 'hand_shut')):
                raise SystemExit(f'fork {name}: its screen record {rpath} has no usable entry (pick_offset, wrist, hand_shut); '
                                 f'nothing summarised')
            if rec.get('gen_sha256') is None or not rec.get('gen_file'):
                raise SystemExit(f'fork {name}: its screen record {rpath} names no generator file or sha256')
            if sha256_file(rec['gen_file']) != rec['gen_sha256']:
                raise SystemExit(f'fork {name}: generator file {rec["gen_file"]} changed since the screen (sha256 differs '
                                 f'from {rpath}); nothing summarised')
            if rank and int(rank) != rec.get('rank'):
                raise SystemExit(f'fork spec {spec!r}: the screen record of {name} has rank {rec.get("rank")}, not {rank}')
        fork_recipe = None
        if reg_new:
            # the fork's own settings on disk must carry the registry recipe (the runs are checked in run_dirs)
            fs = load_json(os.path.join(fork_root(name), SETTINGS_REL))
            fork_recipe = ((fs.get('family_options') or {}).get(key), (fs.get('mesh_part_override') or {}).get(key))
            prob = recipe_problems(fork_recipe[0], fork_recipe[1], a.family)
            if prob:
                raise SystemExit(f'fork {name} (its onboard-settings.json on disk) is not the {a.family} registry recipe: '
                                 + '; '.join(prob))
        ents = fork_entries(name, key)
        if len(ents) != 1:
            raise SystemExit(f'fork {name}: expected exactly one {key} entry in settings, found {len(ents)}')
        e = ents[0]
        if e.get('cells') is not None:
            raise SystemExit(f'fork {name}: its own {key} entry carries cells; summarize needs a fork entry without cells')
        ent = dict(pick_offset=e['pick_offset'], wrist=e['wrist'], hand_shut=e['hand_shut'],
                   finger_gain=e.get('finger_gain'))
        if rec is not None and not same_entry(dict(ent), rec['entry']):
            raise SystemExit(f'fork {name}: its entry differs from the entry its screen record ({hit[0]}) made; the fork was '
                             f'changed after the screen. Nothing summarised.')
        if rank:
            ref = gen_top_entry(rec['gen_file'] if rec is not None else gen_file(a.family), int(rank))
            if not same_entry(dict(ent), ref):
                raise SystemExit(f'fork {name} entry differs from generator top rank {rank}')
            log(f'{name}: entry matches generator top rank {rank} (thumb_1 clamped, finger_gain)')
        frec = resolve_feas(feas, name, ent, a.family)
        feas_cells = sorted(int(c) for c, r in (frec or {}).get('cells', {}).items() if r.get('status') == 'feasible')
        lane_cells = _cells_seen(name)
        cells = sorted(set(lane_cells) | set(feas_cells))
        inc, val = [], {}
        for cell in cells:
            gen, gmiss, gstale = run_dirs(name, cell, key, a.family if reg_new else None, entry=ent, fork_recipe=fork_recipe)
            if gstale:
                stale_all[f'{name} s{cell}'] = gstale
            if reg_new:
                # no control arm for a registry new family (the ha control runs the shipped pillar grasp): runs stand alone
                ctl, cmiss = None, []
                all_pairs = sorted(gen)
            else:
                ctl, cmiss, _ = run_dirs(CONTROL, cell, key)
                all_pairs = sorted(set(gen) & set(ctl))
            if gmiss or cmiss:
                missing_all[f'{name} s{cell}'] = dict(fork_missing=gmiss, control_missing=cmiss)
            pairs = [s for s in all_pairs if s not in excl_set]
            n = len(pairs)
            at = tally(gen, ctl, all_pairs)
            row = dict(fork=name, cell=cell, pairs=n, gen_acc=None, ctl_acc=None, gen_drops=None, ctl_drops=None,
                       fallbacks=sum(gen[s]['fallback'] for s in pairs) if n else 0,
                       all_pairs=len(all_pairs), excluded_seeds=[s for s in all_pairs if s in excl_set],
                       all_gen_counts=at['gen_counts'] if all_pairs else None,
                       all_ctl_counts=at['ctl_counts'] if all_pairs else None,
                       all_gen_drops=at['gen_drops'] if all_pairs else None,
                       all_ctl_drops=at['ctl_drops'] if all_pairs else None)
            if n:
                t = tally(gen, ctl, pairs)
                row.update(gen_acc=t['gen_acc_n'] / n, ctl_acc=(t['ctl_acc_n'] / n if ctl is not None else None),
                           gen_drops=t['gen_drops'],
                           ctl_drops=t['ctl_drops'], gen_counts=t['gen_counts'], ctl_counts=t['ctl_counts'])
            if a.new_family:
                lane_ok = (n >= need and row['gen_acc'] >= a.abs_acc - 1e-9 and row['gen_drops'] <= a.abs_drops)
                screen_bad = bool(n) and (row['gen_acc'] < a.abs_acc - 1e-9 or row['gen_drops'] > a.abs_drops)
            else:
                # shipped hand-made entry is the fallback and the better-tested one: the generated entry must be at
                # least as good as the control on the same seeds (acceptance >= control - margin, drops <= control drops)
                lane_ok = (n >= need and row['gen_acc'] >= row['ctl_acc'] - a.margin - 1e-9
                           and row['gen_drops'] <= row['ctl_drops'])
                screen_bad = bool(n) and (row['gen_acc'] < row['ctl_acc'] - a.margin - 1e-9 or row['gen_drops'] > row['ctl_drops'])
            if all_pairs:
                # Excluded seeds may veto (a bad screen on them still keeps a cell out) but never support: lane_ok above
                # uses the decision seeds only.
                if a.new_family:
                    excl_screen_bad = at['gen_acc_n'] / at['n'] < a.abs_acc - 1e-9 or at['gen_drops'] > a.abs_drops
                else:
                    excl_screen_bad = (at['gen_acc_n'] / at['n'] < at['ctl_acc_n'] / at['n'] - a.margin - 1e-9
                            or at['gen_drops'] > at['ctl_drops'])
                screen_bad = screen_bad or excl_screen_bad
            row['feasibility'] = feas_status(frec, cell, a.family)
            row['feasible_at_margin'] = row['feasibility'] == 'feasible'
            if rec is not None:
                row.update(rig_rule=rec.get('rig_rule'), hard_rate=rec.get('hard_rate'), hard_pass=rec.get('hard_pass'),
                           gen_file=rec['gen_file'], gen_sha256=rec['gen_sha256'])
            if (name, cell) in vetoes:
                vetoes_used.add((name, cell))
                row['vetoed'] = vetoes[(name, cell)]
                row['lanes'] = ('lane-validated' if lane_ok else 'failed validation' if n >= need
                                else f'screen only ({n} pairs < {need})' if n else 'no decision pairs') + ' (vetoed)'
                row['decision'] = f'excluded (veto: {vetoes[(name, cell)]})'
            elif lane_ok:
                row['lanes'] = 'lane-validated'
                if not has_model:
                    row['decision'] = 'included (lane-only: no feasibility model for this family)'
                elif row['feasible_at_margin']:
                    row['decision'] = 'included (lane-validated, feasible)'
                else:
                    row['decision'] = f'included (lane-validated; feasibility {row["feasibility"]})'
                    disagreements.append(dict(fork=name, cell=cell, pairs=n, gen_counts=row['gen_counts'],
                                              ctl_counts=row['ctl_counts'], feasibility=row['feasibility'],
                                              walk_frac_margin=(frec or {}).get('cells', {}).get(str(cell), {}).get('walk_frac_margin')))
                inc.append(cell)
            elif n >= need:
                row['lanes'] = 'failed validation'
                row['decision'] = 'excluded (lanes: acceptance gap or drops)'
            elif screen_bad:
                row['lanes'] = f'screen only ({n} pairs < {need}), screen bad'
                row['decision'] = 'excluded (screen-only and the screen went badly)'
            else:
                row['lanes'] = (f'screen only ({n} pairs < {need})' if n
                                else ('all paired seeds excluded' if all_pairs else 'no lane runs'))
                if has_model and row['feasible_at_margin'] and (n >= 1 or a.new_family):
                    row['decision'] = 'included (feasible, not lane-validated)' if n else 'included (feasible, no lane runs; new family)'
                    row['not_lane_validated'] = True
                    inc.append(cell)
                elif has_model:
                    row['decision'] = f'excluded (not lane-validated; feasibility {row["feasibility"]})'
                else:
                    row['decision'] = 'excluded (no feasibility model and not lane-validated)'
            val[str(cell)] = row
            report.append(row)
        if inc:
            lane_n = sum(1 for c in inc if val[str(c)]['lanes'] == 'lane-validated')
            accs = [val[str(c)]['gen_acc'] for c in inc if val[str(c)]['lanes'] == 'lane-validated']
            # a screen-anyway fork skipped the rig hold rule: its evidence says so (the record's mark)
            not_applied = '; rig rule not applied (see rig_rule)' if (rec is not None and rec.get('rig_rule')) else ''
            entries.append(dict(fork=name, cells=sorted(inc), lane_cells=lane_n, lane_only=not has_model,
                                entry=dict(ent, cells=sorted(inc)),
                                evidence={str(c): val[str(c)]['lanes'] + '; feasibility ' + val[str(c)]['feasibility'] + not_applied
                                          for c in sorted(inc)},
                                validated_acc=float(np.mean(accs)) if accs else None,
                                **({'rig_rule': rec.get('rig_rule'), 'hard_rate': rec.get('hard_rate'),
                                    'hard_pass': rec.get('hard_pass'), 'gen_file': rec['gen_file'],
                                    'gen_sha256': rec['gen_sha256'], 'screen_record': hit[0]} if rec is not None else {})))
    if set(vetoes) - vetoes_used:
        raise SystemExit(f'--veto names no evaluated (fork, cell): {sorted(set(vetoes) - vetoes_used)}')
    if not entries:
        path = a.out or os.path.join(OUT, f'library_{a.family}.json')
        if os.path.exists(path):
            os.remove(path)
            log(f'removed stale {path}')
        log(f'NO ENTRIES for {a.family}: nothing included, nothing written (exit 2). Rows:')
        for r in report:
            log(f'  {r["fork"]} cell {r["cell"]}: {r["pairs"]} pairs  {r["decision"]}')
        if stale_all:
            log('stale runs (not counted):')
            for k, v in stale_all.items():
                log(f'  {k}: {v}')
        sys.exit(2)
    # Per cell, the runtime takes the first entry covering it: a cell that is lane-validated for one fork must not be
    # shadowed by another fork's feasibility-only claim. Drop such cells from the other entries.
    lane_owner = {}
    for x in entries:
        for c in x['cells']:
            if val_lane(report, x['fork'], c):
                lane_owner.setdefault(c, x['fork'])
    for x in entries:
        dropped = [c for c in x['cells'] if c in lane_owner and lane_owner[c] != x['fork'] and not val_lane(report, x['fork'], c)]
        if dropped:
            log(f'{x["fork"]}: cells {dropped} dropped (lane-validated for {[lane_owner[c] for c in dropped]})')
            x['cells'] = [c for c in x['cells'] if c not in dropped]
            x['entry']['cells'] = list(x['cells'])
            x['evidence'] = {k: v for k, v in x['evidence'].items() if int(k) not in dropped}
            x['lane_cells'] = sum(1 for c in x['cells'] if val_lane(report, x['fork'], c))
    entries = [x for x in entries if x['cells']]
    if not entries:
        raise SystemExit('no entries left after per-cell ownership; nothing written')
    entries.sort(key=lambda x: (-(x['lane_cells'] > 0), -x['lane_cells'], -len(x['cells']),
                                -(x['validated_acc'] if x['validated_acc'] is not None else -1), x['fork']))
    owner = {}
    for x in entries:
        for c in x['cells']:
            if c in owner:
                log(f'WARNING cell {c} is included for both {owner[c]} and {x["fork"]}; the first in order is used')
            owner.setdefault(c, x['fork'])
    snippet = {'library_override': {key: [dict(pick_offset=x['entry']['pick_offset'], wrist=x['entry']['wrist'],
                                                hand_shut=x['entry']['hand_shut'],
                                                **({'finger_gain': x['entry']['finger_gain']} if x['entry']['finger_gain'] is not None else {}),
                                                cells=x['entry']['cells']) for x in entries]}}
    base = base_for(a.family, a.base)
    fo = {key: {'pick_offset_max_m': FAMILIES[a.family]['pick_max']}} if FAMILIES[a.family]['new_family'] else None
    mesh = mesh_check_for(a.family) if FAMILIES[a.family]['new_family'] else None
    log('override check: ' + override_check(snippet['library_override'], base_root(base), fo, mesh))
    log(f'\nDecision seeds = paired seeds minus --exclude-seeds ({len(excl)} excluded: {",".join(map(str, excl)) or "none"}).'
        f' Left block = decision seeds (used for lane_ok); right block = all paired seeds, excluded ones included.')
    log(f'{"fork":12s} {"cell":>4s} {"pairs":>5s} {"gen":>6s} {"ctl":>6s} {"gDrop":>5s} {"cDrop":>5s} {"fb":>3s}'
        f' | {"all":>5s} {"gen":>6s} {"ctl":>6s} {"excl":>4s}  [feasibility] decision')
    for r in report:
        if r['pairs']:
            left = (f'{r["pairs"]:5d} {r["gen_counts"]:>6s} {_cw(r["ctl_counts"], 6)} '
                    f'{r["gen_drops"]:5d} {_dw(r["ctl_drops"], 5)} {r["fallbacks"]:3d}')
        else:
            left = f'{0:5d} {"-":>6s} {"-":>6s} {"-":>5s} {"-":>5s} {"-":>3s}'
        if r['all_pairs']:
            right = f'{r["all_pairs"]:5d} {r["all_gen_counts"]:>6s} {_cw(r["all_ctl_counts"], 6)} {len(r["excluded_seeds"]):4d}'
        else:
            right = f'{0:5d} {"-":>6s} {"-":>6s} {0:4d}'
        log(f'{r["fork"]:12s} {r["cell"]:4d} {left} | {right}  [{r["feasibility"]}] {r["decision"]}')
    if disagreements:
        log('\nlane vs feasibility disagreements (lanes decide, recorded here):')
        for d in disagreements:
            log(f'  {d["fork"]} cell {d["cell"]}: lanes {d["gen_counts"]} vs control {d["ctl_counts"] or "no control arm"}, feasibility {d["feasibility"]}')
    if missing_all:
        log('\nrun dirs without onboard-score.json (not counted):')
        for k, v in missing_all.items():
            log(f'  {k}: {v}')
    out = dict(family=a.family, pipeline_key=key, margin=a.margin, min_pairs=a.min_pairs, new_family=a.new_family,
               exclude_seeds=excl, vetoes={f"{k[0]}@{k[1]}": w for k, w in vetoes.items()},
               abs_bar=dict(acc=a.abs_acc, runs=a.abs_runs, drops=a.abs_drops) if a.new_family else None,
               feasibility_margin_m=feas_margin,
               feasible_files=feas_src, entries=entries, settings_snippet=snippet, report=report,
               disagreements=disagreements, missing=missing_all,
               note=('rule: lane_ok cells included regardless of feasibility; screen-only cells included only if feasible '
                     'and the screen is not bad; hatch is lane-only. Entries ordered lane-validated cells first. '
                     'Decisions use paired seeds minus exclude_seeds (the screen seeds); report rows keep all-seed counts.'))
    if reg_new:
        rs = registry_seat(a.family)
        out['seat'] = 'none' if rs is None else rs     # build_library_fork refuses a library whose seat differs from the registry
    if recs:
        # only with screen records (built-in summaries keep their keys)
        out['exclude_seeds_source'] = excl_src
        if screen_override is not None:
            out['screen_seed_override'] = screen_override
        out['screen_records'] = {n: dict(record=h[0], rank=h[2].get('rank'), screen_seeds=h[2].get('screen_seeds'),
                                         rig_rule=h[2].get('rig_rule'), gen_file=h[2]['gen_file'],
                                         gen_sha256=h[2]['gen_sha256']) for n, h in sorted(recs.items())}
        if rec_gens:
            out['gen_file'] = next(iter(rec_gens))
            out['gen_sha256'] = next(iter(recs.values()))[2]['gen_sha256']
        for n, h in sorted(recs.items()):
            log(f'{n}: screen record {h[0]} (rank {h[2].get("rank")}, rig_rule {h[2].get("rig_rule")!r}, '
                f'gen {h[2]["gen_file"]})')
    if stale_all:
        out['stale_runs'] = stale_all
        log('\nstale runs (library_override[key] is not this fork entry; not counted):')
        for k, v in stale_all.items():
            log(f'  {k}: {v}')
    path = a.out or os.path.join(OUT, f'library_{a.family}.json')
    write_json(path, out)
    log(f'\nwrote {path}')
    log('settings snippet (onboard-settings.json "library_override"):')
    log(json.dumps(snippet, indent=1))


def _cw(v, w):
    """Control count column: '-' when the family has no control arm."""
    return f'{v:>{w}s}' if v is not None else f'{"-":>{w}s}'


def _dw(v, w):
    return f'{v:{w}d}' if v is not None else f'{"-":>{w}s}'


def val_lane(report, fork, cell):
    return any(r['fork'] == fork and r['cell'] == cell and r['lanes'] == 'lane-validated' for r in report)


def _cells_seen(name):
    """Source cells with any run directory of exactly this fork (not of NAME-scr or other suffixes)."""
    cells = set()
    pat = re.compile(r'^stock-genlib-' + re.escape(name) + r'-s(\d+)lane-\d+-' + re.escape(LANE_TAG) + r'$')
    for d in glob.glob(os.path.join(RESULTS, f'stock-genlib-{name}-s*lane-*-{LANE_TAG}')):
        m = pat.match(os.path.basename(d))
        if m:
            cells.add(int(m.group(1)))
    return sorted(cells)


if __name__ == '__main__':
    main()
