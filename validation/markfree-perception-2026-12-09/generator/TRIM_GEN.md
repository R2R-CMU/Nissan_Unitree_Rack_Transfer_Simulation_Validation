# Trim grasp generator: v1, v2, and the mid-part diagnostics (2026-12-09)

Scope: `gen.py` mesh mode, family `trim` (Nissan trim, 0.77 scale, 561 hulls, seat = part_08 / order 0, the pillar slot).
Nothing here is validated for the pipeline, and nothing is shipped. Hold limits are unchanged (the pillar plant table,
borrowed). Outputs: `out/gen_trim_v1_chord5mm.json`, `out/gen_trim_v2.json` (both unchanged), `out/gen_trim_diag_*.json`
(new). `out/gen_trim.json` was not touched.

## What was built, in order

- **v1** (`out/gen_trim_v1_chord5mm.json`): chord min 5 mm. 3,804 candidates (after dedupe), 1,326 calibrated corridor
  survivors (1,044 strict). Stage A 128 candidates x 9 trials, stage B top 15 x 27 trials. Every top entry is 130-150 mm from
  the origin at the robot-facing end. Rank 1 (pinch) lifts and extracts without a drop in 22/27 trials, but rotates 30-60 deg
  with about 40 mm origin slip.
- **v2** (`out/gen_trim_v2.json`): the same pipeline on the 2.5 mm corridor records, restricted to |pick| <= 100 mm
  (site norm): 13,330 mid-part candidates, 49 calibrated survivors, 6 strict. All 49 are block_wrap (no pinch). Stage A
  and B scores are 0.0 for every candidate and for the hand-made reference. 209 of 441 stage-A trials failed IK.
- **Chord-min change**: `FAMILY_PARAMS = {'trim': dict(chord_min=.0025)}`, mesh mode only. Box families keep their literal
  5 mm. The 2.5 mm pass yields 40,646 chord-valid start points and 27,253 candidates after exit-normal and dedupe. Corridor
  survivors: 2,042 calibrated, 1,520 strict. The v1 (5 mm) corridor run is the same code at a 5 mm chord min.
- **Touch tolerance**: contacts count only when dist < -tol (tol 0 strict, 5 mm calibrated). This was in the code before
  this pass.

## Corridor-only diagnostics (`out/gen_trim_diag_corridor_2p5mm.json`, 27,253 records)

Regression anchor: 27,253 candidates, 1,520 strict, 2,042 calibrated, all matching the earlier pass. Mid-part (site norm
<= 100 mm): 13,330 candidates, 6 strict, 49 calibrated. Both are as expected.

Failure fields come from the first failing pose only (`corridor.cal.phase`, `classes`, `touch`, `n_pad_part`). Phase is
reach_pre / enter / reach / final, from the site offset to the pick (`gen._phase_of_pose`). Classes are top-level bodies:
trim = part_08, rack = source_cart, neighbour = other part_*. "Exclusive" means the set of classes present at that pose.

| band, posture | candidates | cal pass | cal fail | first-blocker class (exclusive) | phase of first failure |
|---|---|---|---|---|---|
| mid, pinch | 7 | 0 | 7 | trim 7 | enter 5, reach 1, reach_pre 1 |
| mid, block_wrap | 13,235 | 49 | 13,186 | trim 12,697; rack 391; rack+trim 97; neighbour+rack 1 | enter 6,495, reach_pre 5,103, reach 1,575, final 13 |
| mid, flange_wrap | 88 | 0 | 88 | trim 88 | enter 80, reach 8 |
| far, pinch | 4,081 | 904 | 3,177 | trim 2,805; rack 306; rack+trim 66 | enter 2,148, reach 768, reach_pre 229, final 32 |
| far, block_wrap | 5,988 | 16 | 5,972 | trim 5,022; rack 744; rack+trim 160; neighbour 45; neighbour+rack 1 | enter 2,955, reach_pre 2,613, reach 404 |
| far, flange_wrap | 3,854 | 1,073 | 2,781 | trim 2,134; rack 605; rack+trim 42 | enter 1,583, reach 897, reach_pre 253, final 48 |

Posture note: the corridor opens the hand at zero posture for every candidate (`Q_open = 0`). The posture only changes the
pick and wrist geometry, so the corridor table says nothing about the closed hand.

**Counterfactuals** (corridor rerun on the same records, `out/gen_trim_diag_cf_{none,trim,rack}.json`; no regeneration):
- The baseline reproduces the calibrated flags for 27,253/27,253. One strict flag differs (1,521 vs 1,520, candidate
  idx 4251, a contact at dist ~ 0 at tol 0). This is a numerical boundary case and does not affect calibrated results.
- Mid-part calibrated passes, recorded / trim disabled / rack disabled: pinch 0 / 2 / 0 of 7; block_wrap 49 / 1,642 / 92
  of 13,235; flange 0 / 16 / 0 of 88.
- Far-part calibrated passes: pinch 904 / 2,229 / 1,095 of 4,081; block_wrap 16 / 513 / 30 of 5,988; flange 1,073 / 1,829
  / 1,539 of 3,854.
- Mid-part pinch, residual check (`pinch_residual.py`): of the 7 candidates, 2 pass with the trim off (trim-only blockers).
  The other 5 fail with the trim off on source_cart (rack), so they are blocked by the trim and the rack together. With
  the rack off and the trim on, none passes.
- The mid-part pinch contacts involve no pads: `n_pad_part` = 0 for all 7. The hand's non-pad links strike the trim.

Counts are first-blocker counts plus the counterfactuals above; a full both-off pass was not run.

## IK (nominal seat, zero perturbation, `out/gen_trim_diag_ik_nominal.json`)

Method (`drv_ik.py`): the six trial boundaries (reach_pre, enter_end, reach, close, lift, extract) with the trial's seeds,
the same offsets, and the 3 mm / 2 deg limits. Selection: every calibrated survivor plus 300 seeded random non-survivors
per band. Full population was about 0.27 s wall per candidate, so it was not run. Depth in the report is world x of the
pick relative to the seat origin. (The `norm_mm` the IK pass writes is the world pick norm, not the site norm.)

- Mid-part, calibrated survivors: 20 of 49 fail (41%), all at the lift boundary. Non-survivor sample: 15 of 300 (5%).
  Pinch mid (7 candidates, run separately): all 7 pass.
- Cross-check: v2's stage-A trials (with perturbations) had 209 IK fails in 441 trials, 36 of 49 candidates with at least
  one. The nominal 41% fits that, with perturbations adding failures.
- Far-part, calibrated survivors: 444 of 1,993 fail (22%), at enter_end (293) and lift (144). Far pinch: 217 of 996 (22%).
- IK fail by |pick|: 0-60 mm 4 of 77; 60-100 mm 31 of 272; >100 mm 505 of 2,293.
- IK fail by depth: x in [-200,-150) mm 249 of 564; [-150,-100) 221 of 1,562; the bins beyond -100 mm are small.

## v1 top-5 through stage B with grasp-point slip (`out/gen_trim_diag_v1top5_gslip.json`)

Method: `drv_v1top5.py`. gen.N_B = 27 trials, perturbations `lhs_perts(N_B, SEED+23)`, the same seat, and the trial code
unchanged. `gslip` is the grasp_center site's displacement in the wrist frame on the part, from close end to extract end.
For pinch, S_LOCAL to the pad midpoint (`Pc`) is 12.14 mm. Pure pivot about the pad midpoint would give
gslip ~ 12.14 mm x rot (rad).

| v1 rank | posture | lifted / extracted / dropped (of 27) | origin slip med (mm) | gslip med (mm) | rot med (deg) | pure-pivot gslip (mm) | v1 stored slip / rot |
|---|---|---|---|---|---|---|---|
| 1 | pinch | 24 / 24 / 0 | 43.1 | 20.8 | 50.2 | 10.6 | 42.9 / 40.1 |
| 2 | pinch | 22 / 20 / 7 | 92.9 | 24.7 | 33.2 | 7.0 | 79.9 / 33.0 |
| 3 | pinch | 26 / 25 / 4 | 91.0 | 16.5 | 49.0 | 10.4 | 92.3 / 48.7 |
| 4 | pinch | 26 / 26 / 1 | 46.0 | 14.3 | 46.4 | 9.8 | 47.2 / 43.1 |
| 5 | pinch | 27 / 27 / 1 | 51.0 | 16.8 | 39.0 | 8.3 | 54.1 / 39.0 |

Reading: grasp-point slip is 14-25 mm, 1.4-2.4 times what a pure pivot about the pads would give (8-11 mm). So the pinch
does not hold the grasp point fixed while the part turns. Origin slip is not interpreted here.

**Reproducibility is weak.** Identical reruns are bit-identical (`drv_determ.py`), so the simulator is deterministic. But
the v1 JSON stores the pick rounded to 0.01 mm. Shifting rank 1's pick by 0.01 mm changes 21 of 27 trials by more than
1 mm (max 511 mm), and the median slip moves from 43.1 to 40.2 mm. Our medians are within 0-13 mm of v1's stored medians,
but per-trial values are not reproduced. Treat every pinch stage-B number here as sensitive to sub-0.01 mm input changes.

## Plate-pinch control (study rig, from `gen2/plate/plate_ctl.log`)

`validate.trial`, posture pinch, a flat plate, depths 0, 10, 20 and 30 mm into the pinch:
- 3.4 mm plate: 4 of 4 secure (slip 2.0-2.6 mm, turn 3.4-3.6 deg).
- 4.4 mm plate: 4 of 4 secure.
- Total: 8 of 8. The brief's "3.4 mm 8/8" is 8/8 across both thicknesses. The 3.4 mm set alone is 4/4.
- Load: thumb pad 17.1-17.8 N, index and middle pads 0 N. The log only records pad geoms, so link-side load was not
  measured. The claim that the load sits on the thumb pad and not on the finger link sides is an inference from pad loads.

The plate pinches pad-first (the study chose the pinch so that the pads, not the links, touch first). The mid-part trim
pinches link-first (n_pad_part = 0), which is the difference the plate control does not cover.

## Guard and CLI (`gen.py`)

- `run_family(..., force=False)`: for trim, the target (out/gen_trim.json by default; corridor_trim.json for
  corridor-only) is refused before any compute if it exists, unless `force=True` / `--force`. Tested against a dummy
  `gen_trim.json` under a temporary GEN_OUT: the default run raised FileExistsError with no compute, and the new-name run
  went through.
- CLI: `python -I gen.py trim [--force] [--out NAME] [--corridor-only]`. Unknown `--` options exit. `--out` needs a value
  and one family per run.
- Interpreter: `/home/r2r/.local/share/r2r-grasp-lib/venv/bin/python` (mujoco 4.0.1). The system python has no mujoco.
- Review: the reviewer read the diff and confirmed that the sweep ok/why results are unchanged. Its findings were applied:
  unknown flags, `--out` with several families, final-pose touch/classes built from `other` only, and the body class taken
  from the active part.

## Conclusions, and what they do not show

1. **The trim blocks mid-part pinch on the way in.** All 7 mid-part pinch candidates fail the corridor, all on trim contact
   with non-pad hand links in the enter or reach phase. 2 are trim-only; 5 are trim plus rack. This is the approach limit
   the brief asked about: the fixed straight-in approach along the pocket axis is a box-era assumption and fails at this
   geometry. The sample is 7 candidates, so it is small.
2. **The rack also blocks, but it is not the main limit.** Rack-only first-blocker fails are 391 (mid block_wrap) and 306
   (far pinch). With the rack off and the trim on, far pinch passes 1,095 against 904 recorded, a gain of 191. Mid-part
   pinch gains nothing from the rack (0 of 7), since the trim still blocks them. The rack matters mostly for far
   candidates, and fixing it is presentation (how the trim sits in the source rack), for the human.
3. **Mid-part candidates are almost all block_wrap**, with 49 survivors. Pinch survivors are not in the mid band at all.
4. **IK is a second, smaller limit.** Mid-part survivors fail IK at the lift boundary in 41% of the nominal sample. Far
   survivors fail at 22%.
5. **v1's top pinch entries** lift and extract, but the grasp point moves 14-25 mm, not held. The reproducibility
   caveat above means the per-entry counts carry sensitivity.

Not shown: a full both-off counterfactual; the closed-hand corridor (not in the corridor); the link-side load in the plate
control; any pipeline validation of these entries; the full-population IK (sampled). Hold limits were not changed.

## Files

- Code: `gen.py` (guard, CLI, `_DIAG` diagnostics). `rig.py`, `arm_rig.py`, `scene.py`, `hulls.py` unchanged.
- Drivers (not library code): `/home/r2r/.claude/jobs/8bea872a/tmp/gen3/` (drv_corr_diag.py, drv_cf.py, tab_diag.py,
  tab_cf.py, drv_ik.py, tab_ik.py, drv_ik_pinch.py, pinch_residual.py, drv_v1top5.py, drv_determ.py, gen_py.diff).
- Outputs: `out/gen_trim_diag_corridor_2p5mm.json`, `out/gen_trim_diag_cf_{none,trim,rack}.json`,
  `out/gen_trim_diag_ik_nominal.json`, `out/gen_trim_diag_ik_pinch_mid.json`, `out/gen_trim_diag_v1top5_gslip.json`.
