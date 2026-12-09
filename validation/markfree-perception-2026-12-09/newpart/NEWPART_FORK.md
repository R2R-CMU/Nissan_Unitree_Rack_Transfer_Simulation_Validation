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
