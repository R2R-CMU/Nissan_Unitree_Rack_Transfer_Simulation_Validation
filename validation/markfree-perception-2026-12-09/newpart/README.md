# newpart: new part to grasp library to pipeline

> **Status (2026-12-10), read first.** This workflow has so far only been run end to end on the three box-modelled
> Nissan parts (pillar, back door, hatch). A trial on a genuinely new part (the trim scan, see TRIM_TRIAL.md) stopped
> before candidate generation: the generator samples and tests candidates against box approximations (gen.py
> part_boxes), and the pipeline still lacks a no-shipped-entry option and a mesh-part destination seat. Those are being
> fixed (generator mesh mode; fork newpart-ib). Until then, "STL in -> grasp library out" is NOT demonstrated.

One documented workflow for a brand-new part family. Scripts live here; the reused pieces are in `generator/`
(candidate generation, CPU hold filter, feasibility), `genlib/` (fork makers, lane runners) and `meshpart/` (mesh path).
Every script runs as

    /home/r2r/.local/share/r2r-grasp-lib/venv/bin/python -I -B <script> ...

(`-I` keeps this folder off `sys.path`; `-B` writes no bytecode.) Outputs go to `newpart/out/`. CPU stages run under
`nice`. No script here starts a GPU lane run: `make_screen.py` and `summarize.py` print or read lane results, and you
run `genlib/lanes/run.sh` yourself.

## Scripts

| step | script | input | output |
|---|---|---|---|
| 2-3 | `generator/gen.py` (existing) | mesh/boxes, family | `generator/out/gen_<family>.json` (`top[].B_trials`) |
| 5 | `select.py --family F` (any family in the registry) | `gen_<family>.json` | `out/select_<family>.json` |
| 4 | `feasible_cells.py` | selection or fork entries | `out/feasible_<family>.json` |
| 6 | `make_screen.py --family F --source N [--create] [--tag np-dry-]` | selection | screen forks, printed `run.sh` lines |
| 7-8 | `genlib/lanes/run.sh <lease> <suffix> <cell> <seeds...>` (existing, you run it) | screen / top forks | `reel-to-real/.../results/onboard/` |
| 9 | `summarize.py --family F --forks NAME[@RANK] ... --feasible ... --exclude-seeds 621-623 691-693` | lane results + feasibility | `out/library_<family>.json` |
| 10 | `build_library_fork.py --name NAME --library ... [--create]` | `library_<family>.json` files | one fork with the combined `library_override` |
| - | `np_common.py cleanup` / `np_common.py verify <suffix>` | manifest / a fork on disk | removes np-dry forks / prints the fork's `entries(family, slot)` |

Families come from the registry `families.json` (read by `np_common.load_families()`, shown by
`np_common.py families`). The built-in three: `pillar` (pipeline key `lh_upper_b_pillar`, box feasibility, cells
2,5,8,11,14), `back_door` (`back_door_finisher`, box feasibility, cells 1,4,7,10,13), `hatch` (`upper_hatch_finisher`,
no feasibility model). `trim` is the first new part (see below). Every script accepts `--family-spec PATH` for an extra
registry file (same schema, top key `families`). Nothing else in the scripts names a family.

## Registering a new part (as data, no script edits)

A part is one entry in `families.json` (fields are documented in its `_doc`). A new part takes over an existing family's
slots and pipeline key (`replaces`), has `new_family: true`, and is built on the mesh fork `base_fork`
(the registry `base_fork`; for trim onboard-frozen-stock-newpart-id) with its mesh folder, `family_options` (`no_shipped: true`, `pick_offset_max_m`, and
the seat), and no shipped control entry. The `trim` entry is registered this way:

- `letter` t, `pipeline_key` lh_upper_b_pillar, `cells` [2,5,8,11,14], `gen` gen_trim.json, `generator_family` trim.
- `feasibility` none: the walk-in model is box-only, so no cell is scored; summarize marks them `unknown (no
  feasibility model)` and includes a cell by lane evidence alone (`lane_only`).
- `base_fork` onboard-frozen-stock-newpart-id (the ic and ib forks are history); `mesh_source_fork` onboard-frozen-stock-trim-ia; `mesh_dir`
  `mesh_parts/trim077t` (relative to `sim_kitting/fullstack`, the folder is `sim_kitting/fullstack/mesh_parts/trim077t` in
  the trim fork, not `mesh_parts/trim077t` at its root; it is also the value of `mesh_part_override`).
- `pick_offset_max_m` 0.10. **This is a choice, not a measurement**: the 0.06 default rejects most of the 0.356 m hull, and
  gen.py's own diagnostics count picks beyond 0.10 (`pick_offset_gt_100mm`). The ceiling is 0.10 (set_override limit).
  Confirm against the survivors in gen_trim.json before the lanes.
- `seat` null. **Not yet recorded.** A fork built without a seat places the mesh part by the box rule (the pillar's
  placement attitude), which the trim does not rest in (about 14 deg tilt). Both scripts refuse a new family without a seat
  unless `--allow-no-seat` is given, and that flag is for tests only. Once the seat is set, `summarize.py` records it in
  `library_trim.json` as `seat` (the rotation and origin height, or `none`), and `build_library_fork.py` refuses a library
  whose recorded seat differs from the registry seat (rerun summarize after any seat change).
- `feasibility` must be `none` for a new family with a `mesh_dir` (the box model would test the wrong geometry; refused).

What the lanes must cover: the trim's library needs a lane-validated entry for each of its cells 2,5,8,11,14. With
`no_shipped`, a cell without one has no grasp, so `build_library_fork.py` stops. The other slots (1-15 minus 2,5,8,11,14)
get one catch-all copy of the first entry, because `part_library.set_override` requires every slot to have an entry. The
trim never occupies those slots (its five cells are the pillar's), so the copy is never used; it is listed in
`out/build_<name>.json`.

The summary of a registry new family (`summarize.py`, implied by the registry; `--new-family` on a built-in family keeps
its control pairing) uses the fork's own runs only. Their
pairs are the fork's runs on the decision seeds, not runs paired with the ha control. Each fork must be given as
`NAME@RANK`, and each scored run's `provenance.policy_options` must carry the registry recipe (`family_options[key]`:
`no_shipped` true, `pick_offset_max_m`, the seat; `mesh_part_override[key]` = `mesh_dir`), and so must the fork's own
`onboard-settings.json`. A run or fork that does not match stops the summary and is named in the error.
The catch-all copy is not a validated grasp: `build_<name>.json` records the stock-layout assumption, and
`np_common.py verify <name>` marks the catch-all entries (`catch_all: true`) in its output. The absolute bar is `--abs-acc`
(0.7) with at least `--abs-runs` (10) runs and at most `--abs-drops` (1) drop. `run.sh` still runs the ha arm (the
pillar's shipped grasp) alongside each generated run; that arm is not used for a new family and is a cost to remove in
genlib/lanes (not changed here).

### Commands for the trim (in order; each step needs the one before it)
Paths are the ones on this machine. CPU steps are nice'd; lane steps need your GPU lease.

```
# 0. check the registry (trim listed, with its replaces and base)
/home/r2r/.local/share/r2r-grasp-lib/venv/bin/python -I -B /home/r2r/.local/share/r2r-grasp-lib/newpart/np_common.py families

# 1. seat (CPU only, once): settle the trim in pocket 8 (gen.py SEAT for trim), write the seat JSON
cd /home/r2r/.local/share/reel-to-real/onboard-frozen-stock-newpart-id && PYTHONPATH=$PWD OMP_NUM_THREADS=1 nice -n 10 \
  venv/bin/python -B -m sim_kitting.fullstack.mesh_parts.settle_seat --family lh_upper_b_pillar \
  --mesh /home/r2r/.local/share/reel-to-real/onboard-frozen-stock-trim-ia/sim_kitting/fullstack/mesh_parts/trim077t \
  --target-slot 8 --seconds 1.5 --out /home/r2r/.local/share/r2r-grasp-lib/newpart/out/seat_trim.json
#    then set "seat": "out/seat_trim.json" for trim in families.json (a data edit)

# 2. selection from the generator output (needs generator/out/gen_trim.json)
cd /home/r2r/.local/share/r2r-grasp-lib/newpart && PY=/home/r2r/.local/share/r2r-grasp-lib/venv/bin/python
nice -n 10 $PY -I -B select.py --family trim --n 6

# 3. screen forks (base = the registry base_fork, newpart-id; mesh folder, family_options; plan first, then create).
#    --seeds is required with --create for a new family (the plan prints <SEEDS> until then); the screen record
#    (out/screen_trim_src8_<tag>_*.json) keeps them as planned seeds.
nice -n 10 $PY -I -B make_screen.py --family trim --source 8 --tag id-
nice -n 10 $PY -I -B make_screen.py --family trim --source 8 --tag id- --create --seeds 821 822 823

# 4. lanes (yours, one lease): one source cell per screen; control arm is the pillar's, not evidence for the trim
cd /home/r2r/.local/share/r2r-grasp-lib/genlib/lanes && ./run.sh <lease> id-t<rank>-scr 8 821 822 823

# 5. summary per fork (no --feasible needed; NAME@RANK required). The screen seeds come from the screen record (821-823
#    here) only if the runs at source 8 agree: a run at source 8 on another seed stops the summary, and every run at that
#    cell is printed. Give --exclude-seeds to decide (it must include every recorded seed; --allow-screen-seeds REASON
#    overrides and is written to the JSON). The ic forks (t<rank>-scr) cannot be summarised (hand_relative_inspect).
cd /home/r2r/.local/share/r2r-grasp-lib/newpart && nice -n 10 $PY -I -B summarize.py --family trim \
  --forks id-t<rank>-scr@<rank> ...                                    # one entry per screened candidate

# 6. library fork (base = registry base_fork; stops unless every cell 2,5,8,11,14 has a validated entry)
nice -n 10 $PY -I -B build_library_fork.py --name trim-lib1 --library out/library_trim.json          # plan
nice -n 10 $PY -I -B build_library_fork.py --name trim-lib1 --library out/library_trim.json --create
# lanes on the library fork, once per cell in its library: ./run.sh <lease> trim-lib1 <cell> <seeds...>
```
Forks are named `t<rank>-scr` for the screen (rank = the generator top rank, `@rank` checks it against gen_trim.json).

## Steps

### 1. Inputs
- Mesh or STL of the part. Mesh path in `meshpart/` (`mesh_part_override`, default off). Boxes-only parts use the box path.
- Family name. It must exist in `part_library.LIBRARY` of the base fork, or `set_override` raises `KeyError`.
  Adding a family to `LIBRARY` is a **manual** step in the fork's `sim_kitting/fullstack/part_library.py`.
- Source cells (1-based slots of that family in the rack) and destination cells.
- A generation seat: the generator's recorded seat (`recorded_seat_pos`, `seat_order`) for the part, on the CPU rig.

### 2-3. Candidate generation, corridor and CPU hold filter (existing, `generator/gen.py`)
- 75 wrist rotations in a cone around identity x 3 postures (block wrap, flange wrap, pinch).
- Corridor filter (open hand, reach_pre to enter .175 m to reach). Strict and 5 mm calibrated.
- Stage A: 9 trials per survivor, capped at 60 per posture; 180 survivors kept. Stage B: 27 fresh trials for the top 15
  by stage A and for the hand-made reference.
- **Survivor rule (`select.py`)**: lifted and extracted and not dropped in at least 90% of the 27 B trials. Only the top 15
  carry B trials, so the pool is the top 15. Pillar generator rank 12 (24/27 = 0.889) is excluded by the rule.
- **The rig does not rank** (`generator/README.md` v5). Use stage A/B only to discard, never to order.

### 4. Per-cell feasibility (`feasible_cells.py`)
- Wraps `generator/feasibility/feasibility.py` (`evaluate_cell`, the walk-in verdict). Walk-in = no x-facing penetration
  over reach_pre + base displacement, with 16 seat perturbations.
- **Margin 3 cm (default, `--margin 0.03`)**: the part seat is displaced by up to +-3 cm in x and y with +-12 deg yaw,
  and the cell is `feasible` when the walk-in passes for at least 90% of the 16 samples. The nominal walk-in (+-10 mm, the
  validation's own tolerance) is also reported as `walk_frac_nominal`.
  - Why 3 cm: `generator/feasibility/README.md` puts arm sag at 1-2 cm, which the model does not include. A 3 cm
    displacement is above that sag, so a cell that survives it has room for sag. The margin is a stress test, not a
    measured clearance. The feasibility README reports about 94% per-run accuracy on 182 validation runs.
  - Check of the margin on the known miss: b3-scr at cell 7 (the back-door stall in the feasibility README) passes at
    3 cm (walk 1.000) and at 1 cm (0.938). **The 3 cm margin does not catch that miss.** The lanes are the net for it
    (b3 is not validated by lanes, so `summarize` excludes it when its screen is bad. With the screen seeds excluded, the bad screen is still a veto on the excluded seeds, so b3 stays out of shipped families; a new family may still include it with zero decision pairs, see step 9).
- **Docks**: only cells with a measured control run have a dock (`feasibility.CONTROL_RUNS`): pillar 5, 8, 14; back door
  4, 7, 13. Other cells are `unknown (no dock)` and are never counted as feasible. Cells outside the family are refused.
- **Hatch**: there is no feasibility model for the flange grasp. With `--cells`, every cell is written as
  `unknown (no feasibility model)`.
- Timing: about 21-26 s per cell evaluation (margin run) plus a nominal run of the same cost, so about 45-50 s per
  candidate-cell pair with the nominal check; `--no-nominal` halves that.

### 5. Selection of about 6 diverse candidates (`select.py`)
- Pool: step 3 survivors, with `set_override` checks after clamping `hand_shut[1]` (Dex3 thumb_1) to -1.047. Pinch entries
  carry -1.24 and are clamped; the rig and the screen forks evaluated the clamped closure.
- Diversity, not score: round-robin over postures, then farthest-point sampling on the pick offset in the part frame.
  The first pick is the survivor of the first posture nearest the centroid of all survivor pick offsets. Generator rank is
  written for traceability only.

### 6. Screen forks (`make_screen.py`)
- One fork per candidate: a copy of the base fork (default `onboard-frozen-stock-genlib-hatch-hj`, which supports all three
  families and multi-entry lists with `cells`), `library_override = {key: [entry]}`, no `cells`.
- Plan by default; `--create` writes. Never overwrites: all names are checked free before the first copy, and each fork is
  listed in `out/created_forks.json` before its copy. Names are checked (letters, digits, `._-`).
- Source must be a cell of the family (pillar/back door) and 1-15.
- Prints the `run.sh` lines for the screen at one source cell: built-in families 3 seeds (default 621-623); a new family
  needs `--seeds` (plan mode prints `<SEEDS>` until then). A fork name already in any screen record is refused with `--create` (plan mode warns).

### 7-8. Lanes (you run them)
    cd /home/r2r/.local/share/r2r-grasp-lib/genlib/lanes
    ./run.sh <lease> <fork-suffix> <source-cell> <seeds...>
`run.sh` runs the generated fork and the shipped control `genlib-ha` interleaved on the same seeds, one GPU lease each.
Screen: 3 seeds per candidate at one source cell (`genlib/lanes/screen.sh` seeds 621-623; `screen2.sh` seeds 691-693 for
weak cells). Validation: 10 further seeds per cell a candidate will serve.

### 9. Summary and library JSON (`summarize.py`)
    python -I -B summarize.py --family pillar --forks p13-scr@13 --feasible out/feasible_pillar.json out/feasible_pillar_forks.json --exclude-seeds 621-623 691-693
- **For the built-in families, pass the screen seeds with `--exclude-seeds`** (required; the run stops without it; a screen record
  is only checked against it). For a new family the record's seeds are the default, after the run check described below. The seeds that chose a
  candidate are removed from every pairing and decision, so the screen is not counted again in its own pass/fail
  (selection bias). Accepts ints and ranges (`691-693 701`). `--exclude-seeds none` is the explicit "no seed was used to
  select" and is only correct for a fork that was not chosen from a screen.
- Screen seeds used so far (derived from `genlib/lanes/screen.sh` (621 622 623), `genlib/lanes/screen2.sh` (691 692 693),
  and the screen sections of `genlib/lanes/RESULT.md`; the per-fork seed directories in `results/onboard` agree):
  - **621-623**: first screen, one source cell per candidate (`screen.sh`; the pipeline screen at 8, 9 and 7 of the
    p, h and b forks, RESULT.md "Pipeline screening" and "Screen at source 9").
  - **691-693**: per-cell screen at weak cells (`screen2.sh`; RESULT.md "Weak-cell per-cell screening": s11 p4, p15;
    s12 h2, h5; s15 h5, and the other 691-693 runs in `results/onboard`).
  - **801-803**: trim screen at source 8 (the ic forks `t1-scr` ... `t6-scr`, results present). Used by no built-in. These forks
    cannot be summarised under the current registry (hand_relative_inspect is required; summarize refuses them).
  - **821-823**: trim screen at source 8 for the id forks (`id-t1-scr` ... `id-t6-scr`); RUN at source 8: 0/18 accepted; one run
    (t4, 821) was placed in its pocket but flipped at release. See TRIM_TRIAL.md, "Screen 2".
  - **776-778**: screen seeds planned in the r3 records (`out/screen_pillar_src5_r3_*`, `screen_hatch_src3_r3_*`,
    `screen_back_door_src10_r3_*`; forks `r3-p10/p11-scr`, `r3-h4/h15-scr`, `r3-b7-scr`). Not all of them have runs at their cell.
    A built-in fork WITH such a record must exclude its recorded seeds too (e.g. `--exclude-seeds 621-623 691-693 776-778`);
    forks without a record are unaffected.
  - Pass both: `--exclude-seeds 621-623 691-693`. Add any new screen range here when a new screen is run.
  - For a new family the screen record gives its seeds (see below); the built-in families still pass them explicitly.
  - **Caveat for earlier numbers**: 621-623 were also used in validation batches 621-633 (h7 @9, h3 @9, p13 @8, p15 @8),
    so earlier validation counts for those cells included screen seeds. Re-summarize with the exclusion before using them.
  - Effect on the current candidates (hatch, pillar, back door, with `--exclude-seeds 621-623 691-693`): see the
    "Exclusion check" section below.
- `NAME@RANK` checks the fork's entry against `generator top[RANK]` (thumb_1 clamped, finger_gain included). For a fork
  with a screen record the generator file is the record's (sha256 verified), not the registry file.
  Without `--exclude-seeds` (new families only; built-in families require it), the forks use the UNION of their records' screen
  seeds, applied to every fork, after the run check (see below).
- Screen records (`out/screen_<family>_*.json`, from `make_screen.py --create`): per fork the rank, hard_rate, hard_pass (computed
  from hard_rate against 0.9), min_rate of the selection, rig_rule, gen_file, gen_sha256, base, entry and screen_seeds (planned).
  `rig_rule` is None when the rig rule was applied (selection min_rate >= 0.9 and the candidate passes). Otherwise it is a label
  such as `unscreened by rig rule: hard-pass 0.815 < 0.9; selection min_rate 0.0 < 0.9 (rule not applied)`. A `--screen-anyway`
  candidate keeps its own label. A new-family fork without a record is refused. Two records naming one fork are refused
  (`--screen-record PATH`). A fork changed after its screen (entry differs) is refused. A record without an `entry` is refused
  with a message. `np_common.py cleanup` moves records whose forks are all gone to `out/retired/`.
- Stale runs: a run counts only if its `provenance.policy_options.library_override[key]` is the fork's current entry. Others
  are skipped and listed under `stale_runs` in the library JSON (so runs of an old, recreated fork with the same name do not count).
  For a new family, a run with the right entry and a complete recipe (family_options and mesh_part_override recorded) that differs from the fork's own is skipped too; a run with a missing recipe entry stops the summary, and any other run that fails the registry check stops it. The stale list is printed even when there are no entries.
- Screen seeds for a new family (no `--exclude-seeds`): the record's seeds, after `runs at the screen cell` is printed for each
  record fork. A recorded seed with no run is a WARNING (the record is planned). A run at that cell on any other seed stops the
  summary, since it may be a screen run; pass `--exclude-seeds` (the screen seeds, or exactly the record's seeds to count the
  other runs). `--exclude-seeds` must include every recorded seed (else refused) unless `--allow-screen-seeds REASON` is given. Such a summary's JSON is refused by build_library_fork.py (it needs every recorded seed excluded), so the override only records a decision; it cannot build a library.
- Pairing: each fork run is paired with the control run of the same seed at the same cell. Runs without `onboard-score.json`
  are listed, not counted.
- **A generated run that fell back to the shipped entry** (`grasp_entry_fallback` with `blocked_entry == 0`, possible in
  hatch-hj) is counted as not accepted for the generated grasp, and the count is shown per cell (`fb`).
- Each run must have `by_order[0]` with `source == cell` and `family == pipeline key`, else the run stops.
- Rule, per (fork, cell). **Families with a shipped hand-made entry** (pillar, back door, hatch; the shipped entry is the
  last fallback and the better-tested one): `lane_ok = pairs >= max(1, min_pairs) and gen_acc >= ctl_acc - margin and
  gen_drops <= ctl_drops`, with `margin` defaulting to 0 (acceptance must be at least the control's). A tie goes in.
  **Brand-new family** (`--new-family`, no shipped entry): absolute bar, `runs >= --abs-runs` (10) and `acceptance >=
  --abs-acc` (0.7) and `drops <= --abs-drops` (1). Thresholds are parameters: `--margin`, `--min-pairs` (8), `--abs-acc`,
  `--abs-runs`, `--abs-drops`. The threshold values are written into each library JSON (`margin`, `min_pairs`, `abs_bar`).
  - Decision seeds = paired seeds minus `--exclude-seeds`. Each report row prints the decision counts and the all-seed
    counts (with the number of excluded paired seeds); the excluded seeds are written to the library JSON as `exclude_seeds`.
  - `lane_ok`: **included whatever the feasibility verdict.** A verdict other than `feasible` is recorded in
    `disagreements` (JSON and printout). Lane evidence outranks the geometric check.
  - Lanes with pairs but failed validation and a bad screen: excluded.
  - Fewer pairs than `min_pairs` (screen only) and the screen not bad: included only if feasible at the margin, marked
    `feasible, not lane-validated`.
  - Infeasible or marginal without lane validation: excluded. Infeasible never included without lanes.
  - Hatch (no model): `lane_ok` cells included with `lane_only: true` and feasibility `unknown (no feasibility model)`.
- Open point (not changed): a new family may include a feasible cell with zero decision pairs (docstring and the original spec allow it), while the README's earlier review note says at least one pair. The code follows the spec. Excluded seeds still veto a bad screen, so a cell whose screen went badly on the screen seeds stays out.
- Feasibility files must share one margin, at least 0.03 m. A fork's feasibility record must carry the same entry as the
  fork, else the run stops (`rerun feasible_cells`).
- Entries are ordered lane-validated cells first, then cell count, then validated acceptance. Overlapping cells between forks
  are warned about (the runtime takes the first entry covering a cell).
- If nothing is included, nothing is written and the exit status is 2.

### 10. Plug it in (`build_library_fork.py`)
    python -I -B build_library_fork.py --name np-dry-lib-all --library out/library_pillar.json --library out/library_back_door.json --library out/library_hatch.json --create
Merges the snippets (empty libraries are refused), validates the merged snippet with the base fork's `set_override`, copies
the base (default hatch-hj, which accepts all three families), writes `library_override`, and verifies the new fork from
its own settings on disk. Lanes for the final fork: `./run.sh <lease> <name> <cell> <seeds...>` per cell in each library.

## Exclusion check (CPU only, summarize re-run with and without `--exclude-seeds`)
Included cells, `--exclude-seeds none` vs `--exclude-seeds 621-623 691-693`:
- hatch (h7@7 h5@5 h2@2 h3@3 h1@1 h12@12): none = h7 [9], h5 [15]; excluded = h7 [9], h5 [15], **h3 [9]** (h3 @9 on
  decision seeds 624-633: 5/10 v 4/10, 2 drops each; all-seed 7/13 v 7/13 had failed on 3 v 2 drops). h3@9 is a
  10-run margin of one seed: weak evidence.
- pillar (p13@13 p4@4 p15@15 p3@3 p1@1 p12@12): none = p13 [8, 14]; excluded = p13 [8, 14] (p13@8 on decision seeds
  8/10 v 7/10, 0 v 1 drops; all-seed 11/13 v 10/13).
- back door (bd1-hc@1): none = bd1 [4, 13]; excluded = bd1 [4, 13].

## Timing (recorded on this machine)

| stage | per part / unit | recorded |
|---|---|---|
| generation (candidates) | per part | 24-29 s (`gen_run.log`: 24.2 s hatch and back door) |
| corridor filter | per part | 30-42 s (pillar 42.0 s, hatch 31.2 s, back door 30.2 s) |
| CPU hold filter (stage A + B) | per part | about 600-620 s (`runtime` 597-620 s; stage A 408-432 s, B about 130 s) |
| generation + corridor + hold filter | per part, total | about 10 min on 16 CPU workers |
| feasibility | per cell (margin run) | 21-26 s; with the nominal run about 45-50 s per pair |
| screen | 6 candidates x 3 seeds | about 20 min per GPU lease (RESULT.md) |
| one lane run | per seed | about 35-45 s wall (`wall_seconds` 35.2 for back door s4 611) |
| validation | 10 seeds per candidate per cell | one lease, about 10 lane runs per candidate-cell |

## Test section (CPU only, outputs from this session)

Run with the code as shipped (after the review fixes below). Outputs are trimmed.

**Selection.** `select.py --family pillar --n 6`: rejected gen rank 12 (hard-pass 0.889 < 0.9). Chosen: p14, p10, p9,
p15, p11, p13 (p13 = pinch, pick mm (-1.7, 8.3, 29.1), clamped, hard 1.000). Back door: 6 candidates b7, b13, b14, b1,
b2, b12; generator rank 15 (pinch) excluded (hard-pass 0.815). Hatch: 15 survivors, 0 rejected; `out/select_hatch.json`.

**Feasibility (3 cm margin, 16 samples).**
- back door forks `bd1-hc`: cell 4 feasible (1.000), cell 7 feasible (1.000), cell 13 marginal (0.812, nominal 0.938).
- back door selection (6 candidates, cells 4, 7, 13; `out/feasible_back_door.json`): cell 7 feasible for all six; cell 4
  feasible for b7, b13, b14, b1 and marginal for b2, b12; cell 13 marginal for b7, b13, b14, b1, b2 and feasible for b12.
- pillar fork `p13-scr`: cell 5 infeasible (0.062), cell 8 feasible (1.000), cell 14 feasible (1.000).
- b3-scr at cell 7: 3 cm walk 1.000 (feasible), 1 cm 0.938. Not caught at 3 cm (see step 4).
- hatch: no model; cells 3, 9, 12 `unknown (no feasibility model)`.

**Summarize (SUPERSEDED: these counts include the screen seeds and the hatch line predates the exclusion; see the Exclusion check section for current results).**
- back door `bd1-hc@1` (gen top rank 1 matched): cell 4 7/10 vs ctl 7/10, feasible: included. Cell 7 8/10 vs 9/10, excluded.
  Cell 13 8/10 vs 7/10 drops 0 vs 1, **feasibility marginal: included, recorded as a disagreement**.
  Result: cells [4, 13] (cell 7 is excluded under the shipped-control rule, acceptance 8/10 below control 9/10).
- pillar `p13-scr@13`: cell 8 11/13 vs 10/13 feasible: included; cell 14 8/10 vs 7/10 feasible: included; cell 5 4 pairs
  0/4 vs 3/4, infeasible: excluded; cells 2 and 11 screen only with a bad screen (2 pairs 0/2 vs 2/2; 4 pairs 0/4 vs 1/4
  with 4 drops): excluded. Result: cells [8, 14].
- hatch `h7-scr@7` (gen top rank 7 matched), lane-only, counts from the score files (seeds 671-680 for sources 6 and 15):
  - source 9 (seeds 621-633 and 661-675, 28 pairs): 23/28 vs 18/28, drops 3 vs 5: included (lane_only).
  - source 6 (seeds 671-680, 10 pairs): 8/10 vs 9/10, acceptance below control: excluded.
  - source 3 (10 seeds): 5/10 vs 7/10, acceptance below control: excluded.
  - source 12 (10 seeds): 4/10 vs 5/10, acceptance below control: excluded.
  - source 15 (seeds 671-680, 10 pairs): 4/10 vs 4/10, drops 4 vs 1: excluded.
  - Result: cells [9] (the shipped-control rule excludes 6 and 15 and 3 and 12).
  - Pillar source 2 and 11 lanes were stopped early (2 enter timeouts; 0/4 with 4 drops). They are screen-only and bad, so
    they are excluded, not in the library.

**Edge checks.**
- `summarize --family pillar ... --min-pairs 0`: no crash now; cells 2 and 11 are excluded by the screen rule.
- `--min-pairs 99` on back door: no crash (cells with no pairs never reach the comparison).
- 1 cm feasibility file: refused (below the 0.03 m floor).
- b3-scr with its 3 cm file: no entries, nothing written, exit 2.
- Name `../x-` for a fork: refused.

**Dry runs.**
- `make_screen.py --family pillar --source 8 --tag np-dry- --create`: created 6 forks (`np-dry-p14-scr` ... `np-dry-p13-scr`),
  each verified from disk.
- `build_library_fork.py --name np-dry-lib-all --library` pillar, back door and hatch libraries `--create`, base hatch-hj:
  `verified from disk (its own set_override): {"lh_upper_b_pillar": 1, "back_door_finisher": 1, "upper_hatch_finisher": 1}`.
- `np_common.py verify np-dry-lib-all`: entries printed for all families and slots 1-15. The validated entries sit at
  back_door_finisher 4, 7, 13 (`cells=[4,7,13]`), lh_upper_b_pillar 8, 14 (`cells=[8,14]`), upper_hatch_finisher 9 (`cells=[9]`).
  Every slot also ends with the shipped fallback entry.
- `np_common.py cleanup`: all 7 np-dry forks deleted; `out/created_forks.json` is `[]`; no `*np-dry*` dirs remain.

## Review findings applied
A second narrow review (after the fixes below) found: a feasibility-only cell could shadow another fork's lane-validated cell
(now dropped per cell, lane-validated entries first); a fork entry with its own `cells` (now refused); `make_screen` checked
set_override only after copying (now before any copy); a stale library file after an exit-2 run (now removed); `--base` and
`NAME@` checks (added). **Decision on the coordinator's rule:** a screen-only cell is included as feasible only if it has at
least one lane pair (the review asked which was meant; this reading matches 'screen-only'). Current results are unchanged by it.
An independent Opus review found 15 items. Applied: fallback-to-shipped runs no longer count as generated successes;
lane-validated entries ordered first and overlaps warned; feasibility margin floor and single-margin check; feasibility
records matched by entry; min-pairs 0 crash; empty libraries refused; screen-only cells with a bad screen excluded (decided
here, the rule was otherwise silent); family and cell checks (`by_order[0].family`, `--cells` and `--source` limited to
the family's cells); fork names sanitised; fork created and listed before its copy, names checked up front; `same_entry`
also compares finger_gain; cleanup restricted to `onboard-frozen-stock-genlib-np-dry-`; stale docs fixed.
Not changed: the control `ha` and the hatch-hj screens run on different code (hatch-hj adds the fallback and finger-gain
switch); the final fork runs hatch-hj code that its pillar and back-door evidence did not run on. This is recorded here and
in the library notes, and the final lanes should cover it.

## Limits and what is still manual
- **Manual**: adding the family to `part_library.LIBRARY`; the mesh-to-MJCF path (`meshpart/NOTES.md`); seat and dock
  measurements (`CONTROL_RUNS` needs a recorded control run per cell); all GPU lane runs (screen and validation); choosing
  source cells; the hatch-hj vs ha code difference above.
- **Feasibility**: docks only at the listed cells; other cells are unknown, not infeasible. Known miss not caught: b3 at 7.
  Hatch has no model.
- **CPU rig does not rank** (step 3). Lane results decide.
- **Top-15 pool**: only 15 generator candidates have B trials, so selection sees only those.
- **Mesh path**: `mesh_part_override` default `{}`, not exercised here.
- **Clamp**: only `hand_shut[1]` (thumb_1, -1.047) is clamped. Other Dex3 joint limits are not checked here.
- **Margin**: the 3 cm margin is a seat displacement stress test, not a measured clearance.

### Recorded vetoes (`--veto FORK@CELL=REASON`)

Excludes one (fork, source cell) on evidence summarize.py cannot see, e.g. runs of a built library fork. CELL is the
source cell (1-15), not the generator rank used in `--forks NAME@RANK`. The reason is written into the row decision and
into the library JSON `vetoes`; the row keeps its lane status with " (vetoed)" appended. A veto that matches no
evaluated (fork, cell), a duplicate, or a malformed one stops the run. A veto is per fork: another fork may still own
the cell. (Different from the "excluded seeds may veto" rule above, which keeps a cell out on a bad screen.)
Used so far (hatch): `--veto "h5-scr@15=library fork lib3-hl (h5 at 15) on fresh seeds 711-730: 10/20 placed, 6 drops
v control 14/20, 2" "h3-scr@9=one-seed margin (5/10 v 4/10) and shadowed by h7 at 9; not validated as a fallback"`.
