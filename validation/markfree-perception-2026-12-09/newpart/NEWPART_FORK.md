# newpart-ib fork (stock-newpart-ib)

Fork: /home/r2r/.local/share/reel-to-real/onboard-frozen-stock-newpart-ib (cp -a of onboard-frozen-stock-genlib-hatch-hj; base untouched).
Patch (code only, no mesh files): /home/r2r/.local/share/r2r-grasp-lib/newpart/newpart-ib.patch
Settings file onboard-settings.json: identical to base (no new key is turned on).

## Settings key: family_options (default {} = all behaviour unchanged)
`{family: {no_shipped, pick_offset_max_m, seat}}`, validated in part_library.set_family_options (via set_override, which
validates everything before installing either table). Passed through onboard_trials.policy_options, OnboardJob(family_options=...)
and onboard_replay (recipe['options'].get('family_options')).

| change | key | default | notes |
|---|---|---|---|
| 1. no shipped entry | `no_shipped` | false | part_library.entries() omits entry_shipped; set time requires a generated entry for every source slot 1-15, else ValueError. |
| 2. pick-offset bound | `pick_offset_max_m` | 0.06 | per family; accepted range (0, 0.10]. Global 0.06 check replaced by the family value. |
| 3. mesh destination seat | `seat: {rotation: 3x3 body->rack, origin_height: m}` | absent (box rule) | Replaces placement_rotation (compact_job), seated_origin_height (onboard_recovery), target_point goal and attitude (onboard_score), upright check in compact_job.summary and the seat-relative tilt test in onboard_score.score_trace. Box families: the same expressions, value-identical. |
| 4. fallbacks | none (loud instead) | | see list below |

## Seat script (offline, CPU)
`sim_kitting/fullstack/mesh_parts/settle_seat.py`. Builds the compact rack with only the part and only the target pocket's saddle
(fork's own scene builder), robot and actuators removed, drops the part from 3 cm above the placement attitude, settles 1.5 s
(MuJoCo CPU, no control). Writes JSON with `family_options` ready to paste. Refuses to write if not settled.
Run from fork root:
```
cd <fork> && PYTHONPATH=<fork> OMP_NUM_THREADS=1 nice -n 10 venv/bin/python -B -m sim_kitting.fullstack.mesh_parts.settle_seat \
  --family lh_upper_b_pillar --mesh /abs/mesh_folder --target-slot 13 --seconds 1.5 --out /abs/seat.json
```
`--target-slot` is 1-based (target_cellNN). Sanity check on lh_upper_b_pillar_copy at cells 9 and 13: settled, origin 0.0514 m,
2.3 deg from placement attitude (no trim data yet; the trim's 14 deg is not applied anywhere).
Limits: the seat scene carries the pocket saddle only, not the run-time receiving inserts (onboard_control clear_hatch_flange, hatch
cradles, rack cameras). The xy rest offset is recorded but not applied.

## Item 4: hard-codes met on the path (fixed or left, with reason)
Fixed (fall back to data or fail loudly):
- compact_job.placement_rotation: unknown family raised (was silent 'none' turn).
- nissan_parts.molded_shell: unknown nissan_shape raises KeyError (was silently the back-door U shell).
- onboard_top_entry.TOP_ROW_ENTRY_LIFT: built from every LIBRARY entry (was a 3-name tuple); unknown family KeyError.
- onboard_control._observe_source and onboard_lower_shelf: nominal height uses rest_lift(part, mesh) (equals NISSAN half[2] for box parts).
- no_shipped with no generated entry: loud at set time; entries()/entry() raise rather than return empty.
Left (not on the mesh-seat path, or kept on purpose):
- finger gain: already per-family via LIBRARY/override; constants 4.2 and .052 in onboard_recovery stay as the stiffness base.
- compact_cell.saddle_height mesh branch uses box half[1]*0.55 (pocket saddle height for a mesh part).
- physics_flange dots and onboard_labels shell dict keyed to the three families (KeyError for a new name).
- onboard_score hatch +0.036 offset; onboard_top_empty hatch offset.
- family-name comparisons (about 15 in fullstack, e.g. back_door_finisher grasp choices in compact_job, batch_physics, onboard_control, onboard_hatch_source).
- work_order.py FAMILIES/synonyms, operator.NISSAN_FAMILIES, batch_physics.FAMILIES, nissan_kpis names: a new family NAME is not accepted for orders. This fork only replaces an existing family.
- OnboardPolicy (inspection_recovery False) ignores the seat height (z from dest_offset); InspectionPolicy (the settings path) uses it.
- place_bump_z (B-pillar .018) still adds on top of a seat height.
- stall fallback: with no_shipped, once generated entries are exhausted, onboard_recovery._run_task_policy (line ~255-266) does nothing more; the walk-in continues in 'enter' until order_timeout (compact_job.py:49, 145 s) and physics.py:784 fails the order with 'timeout'. The shipped-entry default behaves the same once the last entry is tried.

## Gates
- Replay gate (CPU, onboard_replay.replay, new keys absent), seeds 1373938591 and 4091639023: see gate results section below.
- CPU key checks: /home/r2r/.claude/jobs/8bea872a/tmp/fork/test_keys.py (rejections, no_shipped entries, seat, atomic failure); test_score.py (seat goal).

## Reviewer (Opus) findings and fixes
- Medium: score_trace tilt test was absolute; now seat-relative for seated families (box branch unchanged).
- Medium: set_override could leave half-applied state; now validates first, then installs both tables (checked).
- Low, fixed: settle_seat refuses to write an unsettled seat.
- Low, not changed: TOP_ROW_ENTRY_LIFT key order differs from base (values identical, not serialized); seat branch drops hatch +0.036 while the policy still adds dest_offset[0] (only matters if the hatch ever gets a seat).

# newpart-ic fork (stock-newpart-ic), 2026-12-09
Fork: /home/r2r/.local/share/reel-to-real/onboard-frozen-stock-newpart-ic (cp -a of newpart-ib; ib untouched).
Patch vs ib (code only): newpart-ic.patch (part_library.py, onboard_control.py, onboard_replay.py).

## Change: pick-offset bound scales with the part
- `family_options[family].pick_offset_max_m` (absent = 0.06, unchanged) may now be up to
  `min(0.25, 0.5 x longest bounding-box dimension of the part)`. Mesh part: longest axis of its hull_*.obj vertices
  (body frame, via industrial_cell.mesh_hulls). Box part: 2 x max NISSAN_PARTS half extent.
- `set_override(override, family_options=None, mesh_parts=None)`: mesh_parts (family -> mesh folder, as
  mesh_part_override) is new and optional; onboard_control and onboard_replay pass their mesh_part_override.
- Measured: trim077t longest extent 0.3559 m, cap 0.1780 m. Box caps: pillar 0.060, back door 0.054, hatch 0.054.
  Box caps below 0.06 mean an explicit 0.06 is refused for back door and hatch (absent key still gives 0.06).
- Checks (CPU, pipeline venv): absent keys accept; pillar 0.06 accept, 0.061 refuse; trim mesh 0.16 accept,
  0.18 refuse (cap 0.178), 0.26 refuse; trim 0.16 without its folder refuse (box cap 0.06).

## Gate (CPU replay, onboard_replay.replay, new keys absent, max_command_delta)
- stock-posture3-gh-1373938591: passed, max_command_delta 0.0.
- stock-posture3-gh-4091639023: passed, max_command_delta 0.0.
- Script: /home/r2r/.claude/jobs/8bea872a/tmp/cap/gate_ic.sh (the ib gate with the ic path).

## Review (Opus reviewer on the fork and toolkit diffs)
- Fixed: build_library_fork and summarize did not pass the mesh folder (trim rejected at the cap); now they do.
- Fixed: verify and override_check pass mesh_parts only when the fork's set_override accepts it (ib forks).
- Open, not changed: box families with an explicit 0.054 cap refuse an explicit 0.06 (spec: cap = 0.5 x longest).

## Toolkit changes (newpart/, generator/gen.py)
- `select.py --gen FILE`: reads another generator output (path, or a name under generator/out). Output records gen_file and
  gen_sha256 only when --gen is given (built-in outputs unchanged).
- `select.py --screen-anyway N`: lane screen only. Takes the N best entries by generator rank that pass the pick bound,
  without the hard-pass rule. Each candidate has rig_rule "unscreened by rig rule" and hard_pass (true/false).
- `make_screen --create` writes out/screen_<family>_src<N>[_tag]_<stamp>.json (per fork: rank, rig_rule, hard_rate, hard_pass, min_rate, gen_file, gen_sha256, base, entry, screen_seeds). The screen_seeds are planned at creation, not proof of runs; summarize checks the run directories. A fork name already in any screen record is refused with --create (plan mode warns).
- families.json trim: base_fork newpart-ic, pick_offset_max_m 0.16 (the v1 pinch norms are 0.130-0.157 m; cap 0.178 m).
- `gen.py`: pick_bound(fam) from families.json. Only families with pick_offset_max_m get within_pick_bound per candidate and
  a pick_bound count block. Box families have no key: no change. Not re-run for trim.
- `make_screen`, `summarize`, `build_library_fork`: pass the source mesh folder to override_check (trim needs it).

## select.py hard-pass rule (read, not loosened)
- Rule: lifted AND extracted AND not dropped in >= 0.9 of the 27 stage-B trials (the rig's own trials).
- With the trim's old 0.10 bound every entry was rejected by the bound. With 0.16, the 0.9 rule leaves ranks 5 (0.963) and 10
  (0.926) of gen_trim_v1_chord5mm.json (13 of 15 rejected; ranks 1-4, 6-9, 11-15 fail the rule).
- The rig is documented as not a valid ranker (generator/README.md v5), so the rule only discards. For a lane screen use
  --screen-anyway; the default rule is unchanged.

## Trim screen forks, ic base (created and RUN at source 8, seeds 801-803)
- Selection: `select.py --family trim --gen gen_trim_v1_chord5mm.json --screen-anyway 6` -> out/select_trim.json
  (ranks 1-6, all pinch). Hard-pass (lifted, extracted, not dropped in >= 0.9 of the B trials): only rank 5 passes
  (0.963); ranks 1-4 and 6 fail (0.815, 0.667, 0.889, 0.778). The rig rule was not applied to them (screen-anyway).
- `make_screen.py --family trim --source 8 --create` -> onboard-frozen-stock-genlib-t1-scr ... t6-scr (base newpart-ic,
  family_options no_shipped / pick 0.16 / seat trim_seat.json, mesh trim077t). Record: out/screen_trim_src8_20261209-190358.json.
- Seeds RUN: 801, 802, 803 at source 8 (results stock-genlib-tN-scr-s8lane-80{1,2,3}-head-wrist-rgbd-lane, N = 1..6; all
  present). The record was amended afterwards (screen_seeds 801-803 and the per-fork fields, see its 'backfill' note).
- These ic forks CANNOT be summarised under the current registry: the trim recipe requires hand_relative_inspect true, and the
  ic base does not carry it, so `summarize.py --family trim --forks t<rank>-scr@<rank>` stops at the fork settings check
  ("not the trim registry recipe: hand_relative_inspect None, registry True"). Not summarised; the id forks below are the
  ones with a summary path.
- Earlier wording "NOT run, seeds 621-623" was wrong. Seeds 621-623 are the built-in screen seeds, not used here.

## Trim screen forks, id base (newpart-id, hand-relative inspection)
- `make_screen.py --family trim --source 8 --tag id- --create --seeds 821 822 823` -> onboard-frozen-stock-genlib-id-t1-scr ...
  id-t6-scr, base onboard-frozen-stock-newpart-id (registry base_fork; family_options with hand_relative_inspect true). Same
  candidates and entries as the ic forks (out/select_trim.json). The base already carries mesh_parts/trim077t identical to the
  source (trim-ia): make_screen reuses it after checking (create_fork compares the trees by sha256; a difference is refused).
- Seeds 821-823 were RUN at source 8 (id-t1..t6-scr). Result: 0/18 accepted; one run (t4, 821) held the part, passed in-hand
  inspection and was released in its assigned pocket, then flipped during open/withdraw (to ~133 deg). Nothing here is a
  validated trim grasp. Details: TRIM_TRIAL.md, "Screen 2". The record's screen_seeds 821-823 are planned; summarize checks
  the runs at source 8 before using them by default. Lane commands used: `cd genlib/lanes && ./run.sh <lease> id-t<rank>-scr 8 821 822 823`.
- The ha control arm runs with them and is not evidence for the trim.

# newpart-id fork (stock-newpart-id), 2026-12-09
Fork: /home/r2r/.local/share/reel-to-real/onboard-frozen-stock-newpart-id (cp -a of newpart-ic; ic untouched).
Patch (code only): newpart-id.patch (onboard_control.py, onboard_recovery.py, part_library.py, newpart/np_common.py).

## Change: hand-relative in-hand inspection (flag family_options[family].hand_relative_inspect, default false)
- Capture at grasp: when the policy enters 'lift' (fingers closed), the part pose in the hand is stored in
  grasp_anchor = (r.T@(last pre-grasp origin - tcp), r.T@last pre-grasp rotation). Fallback when no estimate exists:
  offset = -W.T@pick_offset, rotation = W.T (block-pinch, no wrist: offset = -pick_offset, rotation = I).
  Cleared on retry_open and per order.
- Seeds (flag on, pose_anchor None): OnboardPolicy._inspect_held, InspectionPolicy palm reacquisition (centre and prior),
  both from tcp.xpos + r@offset and r@rotation. pose_anchor (successful views) still takes precedence.
- _is_extracted (flag on): | |pose - grasp_center| - |pick_offset| | < 0.03, plus the unchanged x-displacement and bilateral terms.
- Vision gates (90 mm, 45 deg) unchanged.
- Flag off: identical code paths (checked by reviewer).

## Cap change (coordinator review)
- Box parts (no mesh folder): pick_offset_max_m up to 0.10 (ib limit). Default 0.06 accepted for all.
- Mesh parts: max(0.06, min(0.25, 0.5 x longest hull extent)). Trim: 0.178 m cap.
- Missing mesh folder raises ValueError (was FileNotFoundError).
- part_longest_m: no PARTS[...]['mesh'] reading exists in this fork (the note does not apply here).

## Toolkit (np_common.py, families.json)
- Registry field hand_relative_inspect (bool, new families only). registry_options emits the key only when true.
  recipe_problems requires the recorded key to match the registry. Built-in families unchanged.
- families.json trim: base_fork onboard-frozen-stock-newpart-id, hand_relative_inspect true.
- compare.py before/after (reg_before / reg_after in tmp/inhand): identical apart from timings.
- Dry make_screen (trim, source 8, tag id-dry-): base newpart-id, family_options include hand_relative_inspect, names id-dry-t1..t6-scr.

## Checks
- Key/cap checks: tmp/inhand/test_keys_id.py (flag validation, box cap 0.10, trim cap 0.178, mesh folder ValueError, fallback anchors). PASS.
- Replay gate (CPU, flag absent): stock-posture3-gh-1373938591 and -4091639023, max_command_delta 0.0 (module path id fork).
- Truth-only fallback check on t4-801/802 recordings (tmp/inhand/fallback_check.py): sign convention confirmed (sign-flipped error ~290 mm;
  fallback error 33 mm / 12 mm, rotation 26 / 5 deg at lift). Origin rises 20-36 mm during lift and passes dx > 0.10 m by ~14.5 s (truth).
- NOT DONE: image-based offline replay of t4-801 with the new seed. The sensors/ frames for stock-genlib-t4-scr-s8lane-80x are absent
  from the run folders, so the replay cannot run. Found/total and false-pose counts on those views are therefore unmeasured.

## Reviewer (Opus) findings
- No high or medium findings. Flag-off identity confirmed; no ground truth read.
- Low, not changed: the extraction test uses the entry's nominal |pick_offset| (as specified). For hatch, where the grasp can shift
  by up to ~30 mm, this may need the captured grasp distance instead. Not relevant to the trim.
- Low, not changed: the entry fallback assumes self.rot is the world rotation of grasp_center (IK uses rz(-map_yaw)@rot). Unreachable
  in practice, since observation always precedes reach_pre.
- Low, fixed: grasp_anchor_source initialised in _select.
