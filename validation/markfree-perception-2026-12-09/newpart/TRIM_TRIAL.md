# Generalizability trial: Nissan trim through the new-part toolkit

**Stopped by choice at about 23 minutes (15:48), before candidate generation.** The generator's candidate stage was
not run: its point sampling still reads the pillar's boxes, and the sampling fix plus a full generation run (about
25-30 min with 6 workers, per `newpart/README.md`) did not fit the trial box. No feasibility, screen, validation,
summarize or library fork was attempted, so there is no validated grasp for the trim.

What was done: one fork created (`onboard-frozen-stock-trim-ia`, a copy of hatch-hj with the 561-hull trim folder and
one settings key; no frozen fork edited); CPU scene and rig probes; one one-seed GPU smoke lane (no pinch); a replay
gate on the trim-ia code (both seeds passed). No code file differs from the base.

Scratch: `/home/r2r/.claude/jobs/8bea872a/tmp/trim/` (timeline.log, scripts/, mesh_parts/, gen_copy/, gate.log).
Patch of trim-ia vs base: `newpart/trim-ia.patch` (174k lines, mostly the 561 hull OBJ files, plus the settings key).

## Assumptions (not measured)
- Trim scale 0.77. Measured at 1.00: study visual 0.462 x 0.180 x 0.098 m. At 0.77 the visual is 0.3559 x 0.1388 x
  0.0751 m (`scripts/build_trim077*.py` output), which fits the 0.367 m pocket.
- Mass 0.137 kg = 0.3 kg placeholder x 0.77^3, split over hulls by volume. The volume split was not checked against a
  measured COM.
- Friction 0.7 placeholder. Destination: a plain pigeonhole (the real destination may need part-specific fixtures).
- Perception: the coloured-mark fitter (`MarkedPartFitter`) is the stand-in, so lane results are grasp-and-motion
  only, NOT mark-free. The trim has no marks of its own (see Marks).

## Wall clock (`tmp/trim/timeline.log`; T0 = 15:25:00, the session's first `date`)
| step | time | result |
|---|---|---|
| read toolkit, generator, mesh notes, lane runner, gate logs, meshspike, study | 15:25 to about 15:27 | done |
| family-keyed site grep and part-library read | about 15:27 | done |
| build 0.77 hull folders (N8 and tight 561) and visuals | 15:30:18 to 15:30:37 | done (about 2 s each) |
| scene XML build with the trim in the five pillar slots (CPU, EGL) | 15:30:45 to 15:30:56 | done (about 3 s each) |
| CPU settle probes (first probe discarded: no gravity bias) | about 15:31 to 15:33 | done |
| trim-ia fork created (18 MB) | 15:34 | done |
| smoke lane (seed 811, cell 8, lease 3) | queued 15:34:42; ran about 15:35:09 to 15:35:41 (32 s wall) | 1 attempt, no pinch |
| generator rig and ArmRig probes (tmp copy) | about 15:35 and 15:46 | rig and ArmRig build; sampling still box-based |
| replay gate on trim-ia, seeds 1373938591 and 4091639023 (CPU) | about 15:41 to 15:43:41 (background) | both passed, delta 0.0 |
| candidates, feasibility, screen, validation, summarize, library fork | not started | not attempted |

Wall clock as run: about 23 minutes (15:25 to 15:48). This is a stop by choice, not a time to a library.

## Measured: scene (CPU, `scripts/settle2.py`, 1.0 s sim, robot held by meshspike's actuator PD with gravity bias)
| scene | contacts max / mean | unstable | slots 02, 05, 08, 11, 14: dz at 1 s | end tilt (deg) |
|---|---|---|---|---|
| stock box (`meshpart/out/gy_s0.xml`) | 308 / 302 | no | -2.0 each | 0.4 to 1.2 |
| trim, N8 hulls (8 pieces) | 223 / 202 | no | -9.9 each | 14.6 to 14.7 |
| trim, tight hulls (561 pieces) | 234 / 205 | no | -9.7 to -10.5 | 14.2 to 16.8 |

- Contacts are per-step counts over 500 steps.
- The trim does not rest flat in the pillar slot: about 8 mm lower and about 14.5 deg tilted, for both hull sets.
  `meshspike/RESULTS.md` reports a 13.9 deg rest tilt, but its stable-pose check timed out, so the tilt was never
  confirmed against the visual mesh. Cause not diagnosed.
- A first probe without gravity bias went unstable on the stock box scene too (penetration -3.4 m), so those numbers
  were probe error and are discarded.

## Measured: marks (partly verified)
- The mesh path keeps the pillar's marks. `part_02` in the tight scene has 12 mark-like geoms
  (`part_02_datum_post0-2`, `part_02_inspection_0-2`, and so on), the same 12 as the box pillar, as children of the
  part body.
- The fitter matches the mark layout from `metrology_points` (industrial_cell). **Unverified:** whether those 12 geoms
  sit inside, on or clear of the trim's hulls, and which points `metrology_points` keys on. Until that is checked,
  treat the marks as "present, placement against the trim not verified", not as a confirmed blocker.
- The smoke run's score `vision` block records fitter activity: `head_part` 19 fixes, `wrist_part` 16 fixes. So the
  fitter did run and produce fixes on the trim scene. The policy's own pose estimate is not stored in the outputs.
  `part_poses` in the score is the scoring dict (scoring may read truth) and cannot be used as the estimate.

## Measured: hull fidelity
- N8 (CoACD 8, `meshspike/hulls_N8.json`, 1.0 scale): at 0.77 the hull volume sums to 0.582 L against 0.136 L for the
  visual, so the colliders are 4.3x the part and fill its open shell. Not usable for pinch grasps.
- Tight (`study/trim_s1.00/p*.obj`, 561 pieces): 0.202 L, 1.48x the visual. Closer, but far beyond the 8-hull pillar copy.

## Measured: replay gate (CPU, `onboard_replay.replay` on the trim-ia code)
| seed | recorded run | checked exposures | max_command_delta | result |
|---|---|---|---|---|
| 1373938591 | stock-posture3-gh-1373938591-head-wrist-rgbd-shipment | 10263 | 0.0 | passed |
| 4091639023 | stock-posture3-gh-4091639023-head-wrist-rgbd-shipment | 10170 | 0.0 | passed |

The gate's `seconds` field is recorded sim time (from `bus['time']`), not wall time. The gate replays the recorded
robot-bus command stream through this fork's code. Those recordings have no mesh override, so the trim feature is
off in them: this shows the untouched families are unchanged, which is the gate's purpose. The fork differs from
its base only in `mesh_parts/trim077t` (new) and one settings key.

## Measured: smoke lane (one seed, lease 3, not validation)
Fork `onboard-frozen-stock-trim-ia`; the 561-hull trim in the five pillar slots (`mesh_part_override`
`lh_upper_b_pillar` -> `mesh_parts/trim077t`); the pillar's shipped hand grasp (no generated grasp); source 8; seed 811.
Run by a copy of the lane command with only the generated arm (no genlib-ha control).

| run | attempted | accepted | drops | stop | sim s | wall s | MJWarp max_contacts |
|---|---|---|---|---|---|---|---|
| seed 811, cell 8 | 1 | 0 | 0 | `no_pinch` (bilateral_pinch_samples 0; status operator_required) | 25.5 | 32.0 | 229 (nconmax 720) |

- The order is `lh_upper_b_pillar`, unit `part_08`, `by_order[0].source` 8 in `onboard-score.json`. `summary.json`
  shows 7 because it is 0-based. The scene references all 561 hull files.
- Reading: the pillar's shipped pinch never closed on the trim. That is one seed of the pillar's grasp on a different
  part. The fitter did fire (fixes above), so this is not evidently a perception failure. The run shows the mesh scene
  loads and the controller runs on GPU, and that the 561-hull scene stayed within the contact budget for this seed.
  The run stopped at the pinch, so hand contact was only lightly exercised.
- Seed 811 is now spent: it may not be used in any validation run.
- The lane dir's `sensors/` (50 MB) was deleted as the disk rule requires; score, summary and logs were kept.

## Blockers and what the probes showed
1. **Generator sampling is box-based (probes in `tmp/trim/gen_copy`).**
   - `rig.Rig` with hull geoms added to the part body (and hull mesh assets in the rig XML) builds in 0.7 s, 570 meshes.
   - `arm_rig.ArmRig` (which loads the recorded run's `scene.xml`) builds with the trim scene (`TRIM_SCENE` override,
     the 561-hull scene) in 1.1 s, part_08, 3847 geoms. The recorded trajectory still places the box pillar's pose,
     so the seat is the pillar's, not the trim's.
   - `generate()` samples candidate points and tests `inside(X, boxes)` (`gen.py:101-115`). `boxes` comes from
     `scene.part_boxes(part)` (`gen.py:236`), which reads the stock scene and returns the 8 pillar boxes. So candidates
     would be sampled inside the pillar's shape. A fix needs a hull-based or voxel inside test, and a hull-aware
     `part_boxes`. Not done.
2. **No seat for the trim.** `gen.py:45-46` (SEAT, ORDER) and `recorded_seat(k)` (`gen.py:154`) take the seat from a
   recorded run. The trim needs a settled seat (a CPU settle in the pocket, manual). The settle above shows the trim
   would carry a 14 deg tilt into that seat.
3. **Marks.** See Measured: marks. Placement of the pillar's marks against the trim surface is unverified, and the
   trim has no marks of its own. A real trim needs its own mark layout, or a mark-free method (the lane stand-in
   cannot be used as a mark-free result).
4. **60 mm pick-offset rule.** `part_library.set_override` rejects a `pick_offset` more than 60 mm from the part origin
   (`norm > .06`). The trim's hull origin is near its middle (vertex centroid (0.003, 0.026, -0.001) m at 1.00). At 0.77
   only the central part of the 0.356 m length is a legal pick under this rule. The count it removes is unknown until
   candidates exist. The limit is not loosened.
5. **Family-keyed code** (read, not run). `nissan_parts.py` defines the three family entries (`half`, `mass`).
   `onboard_control.py:665` and `onboard_hatch_source.py` branch on the hatch family. `hatch_receiver.py:17` and
   `onboard_fixture.py:15,42` are hatch-related. Offsets, finger gain, placement turn and entry lift already read
   `part_library.LIBRARY` in the base (`onboard_top_entry.py:14`, `compact_job.py:20`, `onboard_recovery.py:53`). An
   unknown family raises `KeyError` (`part_library.entry_shipped`), so it is loud. The brief's "silent back-door
   shell" path was not tested.
6. **Fallback.** `entries()` always appends `entry_shipped(family)`, so a trim placed under an existing key falls back to
   that family's hand grasp in the 15 s stall path. The smoke run used the pillar's grasp on purpose and did not
   exercise the fallback. A "no shipped grasp" flag is needed; not implemented.
7. **Lane runner.** `genlib/lanes/run.sh` hard-codes the `onboard-frozen-stock-genlib-$FORK` prefix and runs the
   genlib-ha control, which doubles the GPU time and does not exist for a new part. Not edited (shared script).
8. **Lease note.** Lease 3 showed busy at 15:34:19. The smoke lane ran about 15:35:09 to 15:35:41. The lock is per run,
   and I did not check whether the earlier holder had ended, so no claim is made about the back-door screen. I ran one
   `flock -n` probe on lease 0 (belongs to others) to check it was free; it took and released the lock at once.
   Disclosed; not repeated.

## Manual steps taken (file, why, could it be automated)
| step | file or command | why | automatable? |
|---|---|---|---|
| hull folder from N8 or tight colliders, scale 0.77, outward winding check, volume mass split, visual OBJ with `fix_normals` | `scripts/build_trim077.py`, `scripts/build_trim077_tight.py` | the mesh path needs hull OBJ, visual OBJ and mass.json in the pillar-copy layout | yes (one script from a source STL and a hull set) |
| fork copy of the base | `cp -a` of hatch-hj to `onboard-frozen-stock-trim-ia` | new fork, base immutable | yes (`build_library_fork.py` does this) |
| mesh folder inside the fork | `sim_kitting/fullstack/mesh_parts/trim077t` | fingerprints cover only that folder | yes |
| settings key `mesh_part_override` | `onboard-settings.json` in the new fork | turns the mesh path on for the pillar family | yes (one key per family) |
| XML build for the trim scene | `scripts/build_xml.py` (EGL needed) | to test the scene before any lane | yes |
| CPU settle probe | `scripts/settle2.py` (meshspike hold) | to check the trim's rest in the pocket | yes |
| replay gate call | `scripts/gate.sh` (`onboard_replay.replay` with a `Path`) | the gate needs a `Path`, not a string | yes (`genlib` should own it) |
| lane command without the control arm | `scripts/smoke.sh` (copy of `run.sh`'s line) | `run.sh` runs genlib-ha and the fork, and hard-codes the prefix | yes (a flag in `run.sh`) |
| generator rig patch (hull geoms, hull assets, ArmRig scene override) | `tmp/trim/gen_copy` only | generator reads boxes; no hull support | not yet; needs code |

## Toolkit note (coordinator message, for any later run)
`summarize.py` now requires `--exclude-seeds` (a list or ranges such as 801-803, or `none`). For the trim, pass the
screen seeds (for example `--exclude-seeds 801-803 --new-family`). `build_library_fork.py` refuses a library JSON that
lacks `exclude_seeds`. A `--new-family` feasible cell with zero lane pairs is included but flagged "feasible, not
lane-validated": report those separately, not as validated. `summarize.py` was not run in this trial.

## Family choice (if the trim were run through the pipeline)
Pillar (`lh_upper_b_pillar`, cells 2, 5, 8, 11, 14). It has measured docks and a feasibility model at cells 5, 8 and 14
(`feasibility.CONTROL_RUNS`), and it is the only family the mesh path has been exercised on (`meshpart/lanes/RESULT.md`,
the pillar copy). Back door has docks at 4, 7 and 13, but the mesh path was never run on it. Hatch has no feasibility
model. Replacing the pillar's five slots keeps the pillar's pocket, placement and marks, so the trim is tested under
those, which is also a problem (blocker 3).

## Existing evidence used (not re-run)
- `meshspike/RESULTS.md`: MuJoCo Warp accepted 8, 16 and 25 trim hulls at 0.77 in the rack pocket; settled in 0.4 to
  0.55 s; no NaN; peak contacts 290-291 and peak nefc 1174-1178 against nconmax 720 and njmax 1920 (peaks, not means).
  The 561-hull set was not in that spike; the smoke lane above is the only GPU run of it.
- `meshpart/lanes/RESULT.md`: the mesh pillar copy (8 hulls, with its marks kept) ran 12 single transfers end to end and
  placed 8/12. The box pillar placed 12/44 in its own, non-interleaved lanes. Not interpreted there; no parity claim.
- `study/final_F/T/R.jsonl`: the standalone trim grasp study (own hand, off-toolkit). Not converted to library entries.
  It could be a fallback candidate source, but it is outside the toolkit and was not used.

## What remains for a real new part
- Hull-aware `part_boxes` and a hull or voxel `inside()` for candidate sampling (blocker 1); a settled seat (blocker 2).
  The rig and ArmRig already accept the trim scene, so this is the sampling change plus the seat.
- A collider set that is accurate and within the contact budget. N8 is too fat; the 561-piece set ran once on GPU within
  budget, but its hand-contact load is untested. A middle set is not built.
- A perception stand-in for the trim (its own marks, or a mark-free method), with placement checked against the surface,
  and half-dimensions from its mesh box.
- Explain or fix the 8 mm sink and 14 deg tilt in the pillar slot (observed, undiagnosed).
- A `LIBRARY` entry and a `nissan_parts` entry; a "no shipped grasp" flag; a per-part lane runner without the genlib-ha control.
- Only then: candidates, the 60 mm rule count, feasibility (the trim cells have no dock), screen, validation on seeds
  other than 811, `summarize.py --exclude-seeds ... --new-family`, `build_library_fork.py`. Any further fork change
  needs a new name (for example `trim-ib`), because trim-ia now carries a lane result.

## Not done
- Candidate generation, feasibility, screen forks, validation, summarize, library fork: not attempted.
- No frozen fork edited. No `np-dry-*` fork. No reviewer run: no code file changed (the fork differs only in data).

## Status 2026-12-10 (coordinator): trim through the full pipeline
- Generator mesh mode (generator/TRIM_GEN.md): reachable grasps are end pinches 130-157 mm from the CoM; mid-part
  grasps are blocked on the way in mainly by the trim itself (fixed straight-in approach), partly by the rack.
- Fork newpart-ic: pick_offset_max_m may scale with the part (min(.25, .5 x longest extent); trim .16).
- Screen 1 (ic, t1-t6-scr, source 8, seeds 801-803): 0/17 placed; all stopped at load_observation_missing. Cause
  (diagnosed): in-hand inspection assumed a grasp near the part origin (seed at TCP, extracted gate .105 m).
- Fork newpart-id: flag-gated hand-relative in-hand inspection (anchor from the pre-grasp estimate at close).
- Screen 2 (id, id-t1-t6-scr, seeds 821-823): 0/18 accepted; ONE run (t4, 821) held the part (peak 17.7 cm above
  rest during carry), passed in-hand inspection, was oriented to within 3-5 deg of the seat and released in the
  assigned pocket, then the part flipped during open/withdraw (hand contact) to ~133 deg (36 mm). In the other runs the
  hand reached lift height and the part was lost during extract (12 of 16 that reached extract), sank 1-3 cm in the
  grip, or pivoted ~40 deg at carry (tmp diagnosis: /home/r2r/.claude/jobs/8bea872a/tmp/lift/).
- Perception in these lanes is the sim mark stand-in, not mark-free. Nothing here is a validated trim grasp.
