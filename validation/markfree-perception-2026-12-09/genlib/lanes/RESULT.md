# Generated grasp entries in the full pipeline (interleaved lanes, 2026-12-09)
Forks: control `onboard-frozen-stock-genlib-ha` (shipped library; replay gate delta 0.0 on 1373938591 and 4091639023)
vs `genlib-pil1-hb` / `genlib-bd1-hc` (settings `library_override` = generator/out/top_entries.json [0], snapshot in
../top_entries.snapshot.json). Same seeds 601-610, interleaved ctl/gen, single transfers, head-wrist-rgbd.

| family (source) | control accepted | generated accepted | generated drops |
|---|---|---|---|
| pillar (8) | 9/10 | **0/10** | 8 |
| back door (7) | 9/10 | 8/10 | 0 |

Pillar diagnosis (../diag/inhand_track.py, part pose in the grasp_center frame vs the close-end hold): the generated
hold drifts 10-26 mm / 15-27 deg by the end of carry and the part falls out during the in-hand turn (orient_payload)
before any failure handling, or during insert; survivors drift 36-42 mm in insert and land ~55 mm off. Control holds
within ~5-20 mm through insert. The generator's extract-only rig had passed this entry 27/27: extract-only evaluation
does not predict grip security. Back door: no significant difference at n=10.
Next: rig extended through carry + turn + insert, gated against these lanes (generator/README.md).

## Update: back door across sources, override-path control, pipeline screening (2026-12-09 later)
- back_door[0] (generated) across three sources, seeds 601-620: src7 8/10, src4 7/10, src13 8/10 = 23/30, 0 drops;
  shipped control on the same seeds 24/31 (10/11, 7/10, 7/10). Equivalent at this n.
- Override-path control (genlib-bdhm-hd = the hand-made back-door grasp fed through library_override, i.e. aimed by
  the full measured rotation): 7/10 vs shipped 8/10 on seeds 611-620. The override path does not degrade results.
- The CPU rig is not a valid ranker (generator/README v5: CPU replay of the pipeline's own commands reproduces the
  held/drop outcome in about half the runs; rig grasps land 28-38 mm from the pipeline's). Screening is done in the
  pipeline: 6 stage-B survivors per family, chosen for spread over posture and pick offset (not rig score), 3 seeds
  (621-623), forks genlib-<p|b><rank>-scr (../screen_forks.json; pinch thumb_1 clamped to the -1.047 limit).

| entry | posture | pick offset (part frame, mm) | screen | 10+ seeds |
|---|---|---|---|---|
| p1 | flange_wrap | 9,-20,41 | 0/3 (3 drops) | |
| p3 | block_wrap | 8,14,23 | 1/3 | |
| p4 | pinch | 2,-12,21 | 1/3 | |
| p12 | block_wrap | 3,15,38 | 0/3 | |
| **p13** | pinch | -2,8,29 | 3/3 | **src8 11/13, 0 drops (control 10/13 same seeds; earlier count 10/12 was mid-run); median cycle 36 s vs ~40 s** |
| p15 | block_wrap | 14,14,11 | 2/3 | src8 7/12 |
| b2 | pinch | -1,16,19 | 0/3 (insert not completed) | |
| b3 | block_wrap | 19,9,24 | 1/3 (2 timeouts, no lift) | |
| b9 | pinch | 2,-5,34 | 0/3 | |
| b12 | block_wrap | 12,14,34 | 1/3 | |
| b13 | flange_wrap | 9,-4,29 | 0/3 | |
| b14 | pinch | -1,-2,2 | 0/3 (2 drops) | |

Failure modes seen: drop during the in-hand turn, insert not completed (held pose does not fit the destination),
no lift (reach), camera-unverified placement. A pick->CoM-distance rule was considered and rejected (p13 grips 64 mm
from the CoM and works). Conclusion so far: the generator + corridor filter supplies candidates; a short pipeline
screen (~6 candidates x 3 seeds, ~20 min on one GPU lease) finds a working entry for both block-type parts.
- p13 across sources: src14 8/10, 0 drops (control 7/10, 1 drop, same seeds 641-650); src5 0/4: every run stalled
  in 'enter' (the body walk-in never reaches travel > .175 m) until the 120 s timeout, part untouched (control 3/5 on
  the same seeds). Stopped after 4. Entries need a per-cell feasibility check (generator/feasibility.py, in progress)
  and the pipeline a multi-entry library with per-cell selection.

## Full 15-part shipments with the generated library (genlib-lib1-hi) vs shipped (genlib-ha), seeds 7001-7003
genlib-lib1-hi: pillar [p13, cells 8,14], back door [bd1, cells 4,7,13]; every other cell uses the shipped entry.
| seed | shipped | generated library |
|---|---|---|
| 7001 | 6/15 (4 drops) | 10/15 (2 drops) |
| 7002 | 3/15 (fell: imu tilt after a give-up, 8 unattempted) | 7/15 (6 drops) |
| 7003 | 7/15 (4 drops) | 12/15 (2 drops) |
Attempted orders by cell type: generated-entry cells shipped 8/13 v library 11/15; cells where both arms run the
SAME shipped grasp 8/24 v 18/30. The difference is as large on identical-grasp cells, so it is shipment-to-shipment
noise (adopted gh shipments range 4-11/15, median ~9), not an effect of the library. Reading: no sign of harm from
plugging generated entries into whole orders; no claim of improvement.

## Hatch as the "new part" test (fork genlib-hatch-hj: hatch-only centring paths read the entry; replay gate 0.0)
Screen at source 9 (seeds 621-623, 6 candidates from generator/out/gen_hatch.json, ../screen_forks_hatch.json):
control 3/3; h7 (pinch, pick 1,8,3 mm, thumb_1 clamped) 2/3; h3 (block) 2/3; h1, h2, h5 1/3; h12 0/3
(orientation_not_reached every run). Validation, same seeds v shipped control:
| source | h7 | shipped |
|---|---|---|
| 9 (seeds 621-633) | **11/13** (1 drop) | 7/13 (2 drops) |
| 12 (651-660) | 4/10 (1 drop) | 5/10 |
| 3 (651-660, top row) | 5/10 (3 drops) | 7/10 (3 drops) |
h3 at source 9: 7/13 (3 drops). Reading: the best generated hatch entry is cell-dependent: better than the shipped
grasp at source 9, not better at 12, worse at 3. With per-cell `cells` the library uses h7 at source 9 only.

## Final-fork confirmation (onboard-frozen-stock-genlib-lib2-hk v shipped genlib-ha, fresh seeds 681-690)
| source (family) | library fork | shipped | entry used |
|---|---|---|---|
| 8 (pillar) | 10/10, 0 drops | 7/10 | p13 |
| 9 (hatch) | 9/10, 1 drop | 7/10 | h7 |
| 13 (back door) | 7/10, 0 drops | 6/10 | bd1 |
| total | **26/30** | 20/30 | |
All evidence at the listed cells, paired seeds: pillar@8 21/23 v 17/23; hatch@9 32/38 v 25/38; back door@13 15/20 v
13/20. At these cells the generated entries are at least as reliable as the hand-made ones (no cell is claimed
significant on its own; pooled 68/81 v 55/81).

## Weak-cell per-cell screening (seeds 691-693 screen, 701-710 validation)
Screen: s12 h2 3/3, h5 3/3; s11 p4 2/3, p15 2/3; s15 h5 2/3 (others 0-1/3). Validation (paired, all seeds):
hatch h5 @15: 8/13 v 6/13, drops 2 v 3 -> INCLUDED; hatch h5 @12: 5/10 v 6/10 (stopped after 7 of its 10 validation
seeds at 2/7, 3 drops); hatch h2 @12: 7/13 v 7/13 but drops 5 v 2 -> excluded; pillar p4 @11: 6/10 v 5/10 but drops 2 v 0
-> excluded. Library fork onboard-frozen-stock-genlib-lib3-hl: pillar p13 [8,14], back door bd1 [4,13], hatch h7 [9]
and h5 [15]. Confirmation lanes of lib3-hl at source 15 (seeds 711-720) are running.

## Correction: hatch h5 at source 15 REMOVED (2026-12-10)
The h5@15 inclusion above counted its 3 screen seeds (691-693). The library fork lib3-hl, which uses h5 at 15, was
checked on fresh seeds 711-728 against the shipped control: 9/18 placed, 5 drops v 14/18, 1 drop. h5@15 fails the rule
and is removed. summarize.py now requires --exclude-seeds (screen seeds 621-623 and 691-693 excluded from decisions).
The library stays as in onboard-frozen-stock-genlib-lib2-hk (pillar p13 [8,14], back door bd1 [4,13], hatch h7 [9]),
which was confirmed at 26/30 v 20/30. lib3-hl is not used. h3@9 passes on decision seeds by one seed (5/10 v 4/10) and
would only be a stall fallback behind h7 at 9; not added. Back door screen at source 1 (691-693): control 3/3, bd1 2/3,
b2 1/3, b3 0/2 (generated entries stalled at walk-in) -> stopped, nothing to add.

## Correction 2: pillar p13 at 14 and back door bd1 at 4 REMOVED (2026-12-10)
Library fork lib2-hk on fresh seeds 681-690 v control: cell 4 (back door) 6/10, 2 drops v 7/10, 1; cell 14 (pillar)
8/10, 1 drop v 10/10, 0. Pooled with the earlier non-screen paired seeds: cell 4 13/20 d2 v 14/20 d1, cell 14 16/20 d1
v 17/20 d1 -> both fail the rule (acceptance >= control and drops <= control) and are vetoed in summarize.py.
Kept, pooled non-screen paired seeds: pillar p13 @8 18/20 d0 v 14/20 d2; hatch h7 @9 30/35 d4 v 22/35 d8; back door
bd1 @13 15/20 d0 v 13/20 d2. Library fork now onboard-frozen-stock-genlib-lib4-hm (p13 [8], bd1 [13], h7 [9]).
Pattern: generated-entry gains shrank on fresh seeds at every cell (regression to the mean after selection); only cells
with a margin over ~20 paired seeds survive. Fresh confirmation of lib4-hm (seeds 731-740) at 9 and 13 running.

## lib4-hm fresh confirmation (seeds 731-740) and pooled evidence (2026-12-10)
| cell | lib4-hm 731-740 | control | pooled non-screen paired (all batches) |
|---|---|---|---|
| 8 pillar p13 | 10/10, 0 drops | 8/10, 0 | 28/30 d0 v 22/30 d2 |
| 9 hatch h7 | 6/10, 4 drops | 7/10, 2 | 36/45 d8 v 29/45 d10 |
| 13 back door bd1 | 6/10, 0 drops | 5/10, 3 | 21/30 d0 v 18/30 d5 |
Pooled at the three listed cells: 85/105 v 69/105. Hatch 9 lost this batch; it stays in on pooled evidence, but its
true margin is likely small (batches swing). Pillar 8 and back door 13 hold on every batch.

## Whole-task shipments: lib4-hm v shipped genlib-ha (15 orders each, same seeds 7001-7006)
| seed | ha placed / drops | lib4-hm placed / drops |
|---|---|---|
| 7001 | 6 / 4 | 3 / 5 |
| 7002 | 3 / 0 | 6 / 1 |
| 7003 | 7 / 4 | 8 / 2 |
| 7004 | 2 / 0 | 1 / 1 |
| 7005 | 8 / 5 | 10 / 3 |
| 7006 | 7 / 4 | 12 / 0 |
| total | 33/90, 17 drops | 40/90, 12 drops |
Paired difference +1.2 parts per shipment (per-seed -3..+5, sd ~2.9; about 1 standard error): NOT significant. The
library changes the grasp at only 3 of 15 slots; shipment outcomes diverge strongly from the same seed (one early
difference compounds), so a shipment comparison needs far more seeds to see a 3-slot effect. Direction agrees with the
per-cell lanes; the per-cell lanes remain the evidence.

## Generated-only coverage (positive control for "STL in -> library out"), 2026-12-10
Rule (the new-part absolute bar, no control needed): a generated entry covers a cell if, on decision seeds (screen seeds
excluded), it places >= 0.7 over >= 10 runs with <= 1 drop and no fallback to the shipped grasp. Pooled = all forks
carrying the identical entry at that cell.

| family | covered cells (pooled evidence) | not covered |
|---|---|---|
| back door 1,4,7,10,13 | 7 (bd1 8/10 d0), 13 (bd1 21/30 d0) | 1 (bd1 6/10 d1; control 6/10 d2), 4 (bd1 pooled 18/30 d3), 10 (no candidate) |
| pillar 2,5,8,11,14 | 8 (p13 22/30 d0), 14 (p13 16/20 d1) | 2, 5 (0 placed so far; p13 infeasible at 5), 11 (p15 3/10, p4 6/10 d2; control only 8/24) |
| hatch 3,6,9,12,15 | 6 (h7 8/10 d1) | 3, 9, 12, 15 (blocked by drops) |

Coverage: 5 of 15 cells. Covered cells perform at about the shipped grasp's level on the same seeds (match, not beat).
New lanes this round (seeds 741-774, each paired with the shipped control): bd1@1, p15@11, bd1@4 as in the table.
Perception in these lanes is the sim mark stand-in (not mark-free).

### Screen 3 + confirmation (2026-12-10)
Screen seeds 776-778 at uncovered cells, then 10 fresh decision seeds for the promising ones (paired with control ha):
| cell | entry | screen | confirmation | control same seeds | bar |
|---|---|---|---|---|---|
| pillar 5 | p15 | 2/3 | 7/10 d0 | 9/10 | PASS (new cell) |
| pillar 2 | p4 | 2/3 | 4/9 d2 | 6/9 | fail |
| hatch 12 | r3-h4 | 3/3 | 5/9 d1 | 7/10 | fail |
| hatch 12 | r3-h15 | 3/3 | 6/10 d2 | 6/10 | fail |
| hatch 3 | r3-h15 | 2/2 | 4/10 d1 | 7/10 | fail |
| hatch 9 | r3-h4 | 3/3 | 5/8 d3 | 6/9 d2 | fail |
| back door 10 | all, incl. control | 0-1/3 | - | 0/3 | cell fails for every grasp (placement unverified) |
Screens of 3 runs overstate fresh performance (3/3 -> 4-6/10). Generated-only coverage now 6 of 15 (back door 7, 13; pillar 5, 8, 14; hatch 6).

### Shipments (15 orders each), seeds 7001-7006
ha 33/90, lib4-hm 40/90, lib1-hi 54/90 (lib1-hi minus ha +4,+4,+5,+6,-2,+4). ha and lib4-hm halted on 7002/7004 after a
locomotion runaway (3 of 188 walks); lib1-hi had none. More seeds (7007-7015) and a runaway-guard A/B (recover-ie) are running.
