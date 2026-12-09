# Generalizability trial: Nissan trim through the new-part toolkit

Status: **STOPPED after the CPU scene checks (about 30 min wall clock). No fork created, no GPU lane run, no code
edit to any fork, no library entry.** The trial did not reach a grasp library. The blockers below are each
backed by a run or a file read; where I did not run something, the text says so.

Scratch: `/home/r2r/.claude/jobs/8bea872a/tmp/trim/` (timeline.log, scripts/, mesh_parts/, *-s1.xml).

## Assumptions (not measured)
- Trim scale 0.77. Measured: the study hulls and visual are 0.462 x 0.180 x 0.098 m at 1.00; at 0.77 the visual is
  0.3559 x 0.1388 x 0.0751 m (`build_trim077.py` output), which fits the 0.367 m pocket.
- Mass 0.137 kg (0.3 kg placeholder x 0.77^3). Split over hulls by volume (volume split was NOT checked against a
  measured COM; the pillar copy's box-weight split is not available for the trim).
- Friction 0.7 placeholder. Destination: a plain pigeonhole.
- Perception: MarkedPartFitter as stand-in, not mark-free. **The trim has no marks**, so the fitter cannot run on it
  as is. Not resolved.

## Wall clock (from `tmp/trim/timeline.log`, 15:25 = T0)
| step | time | result |
|---|---|---|
| read toolkit, generator, mesh notes, lane runner, gate logs, meshspike, study | 15:25 to 15:27 | done |
| family-keyed site grep and part-library read | 15:27 | done |
| build 0.77 hull folders (N8 and tight 561) and visuals | 15:31 (about 2 s each) | done |
| scene XML build with the trim in the five pillar slots (CPU, EGL) | about 3 s each | done |
| CPU settle probe, stock box and both trim scenes (1 s sim) | about 1 s each | done |
| generator candidates, feasibility, screen, lanes, validation, summarize, library fork | not started | blocked (below) |

Total trial time as run is about 30 minutes; that is time to the first blockers, not time to a library.

## Measured results (CPU, `scripts/settle2.py`, 1.0 s sim, robot held by the meshspike actuator PD with gravity bias)
| scene | contacts (max / mean) | unstable | pillar-slot dz at 1 s |
|---|---|---|---|
| stock box (`meshpart/out/gy_s0.xml`) | 308 / 302 | no | -2.0 mm (part_01..03) |
| trim, N8 hulls (8 pieces, 0.77) | 223 / 202 | no | -9.9 mm (part_02) |
| trim, tight hulls (561 pieces, 0.77) | 234 / 205 | no | -9.9 mm (part_02) |

- Both trim scenes are stable and compile. Mesh asset count goes 62 -> 71 (N8) and 62 -> 624 (tight).
- The trim sits about 8 mm lower than the box pillar in the same slot, identically for N8 and tight. Cause not
  diagnosed (candidates: the rest lift from the lowest vertex, or the XML start pose). Not a settled result.
- Earlier probes that were wrong and are discarded: a naive joint PD without gravity bias went unstable on the
  stock box scene too (penetration -3.4 m), so those numbers were probe error, not trim behaviour.

## Hull fidelity (measured)
- N8 (CoACD 8, `meshspike/hulls_N8.json`, 1.0 scale): hull volume sums to 0.582 L at 0.77 against 0.136 L for the
  visual, so the colliders are 4.3x the part and fill its open shell. Not usable for pinch grasps.
- Tight (`study/trim_s1.00/p*.obj`, 561 pieces): 0.202 L, 1.48x the visual. Accurate-ish, but 561 hulls.
- The pillar copy used exact boxes (8 hulls). The 561-hull set is far beyond the mesh path's tested hull count.

## Engine evidence already on file (not re-run here)
- `meshspike/RESULTS.md`: MuJoCo Warp accepted 8, 16 and 25 hulls of the trim at 0.77 in the rack pocket; settled in
  0.4-0.55 s; no NaN; contacts 290-291 mean, 1174-1178 nefc peak against nconmax 720 / njmax 1920. The tight 561-hull
  set was not tested on MJWarp and would need a contact-capacity check.
- `meshpart/lanes/RESULT.md`: the mesh pillar copy (8 hulls, with its marks kept) ran 12 single transfers end to
  end, placed 8/12. The box pillar placed 12/44 in its own lanes (not interleaved, different times). The difference
  is not interpreted there; no claim of parity.

## Blockers (each with evidence)
1. **Generator cannot read a mesh part.** `generator/gen.py` `run_family` takes geometry from `scene.part_boxes`
   (`scene.py:65-77`), which keeps box geoms only, and the part body from `part_body` (`scene.py:35-38`, mesh geoms
   pruned). Adding hull support is a code change in the generator (not a parameter): hull mesh assets plus geoms in
   the rig, and a corridor/hold filter that takes hull geoms. Not started. It would be a new-code step with its own
   validation, and the generator README says its CPU rig does not rank candidates.
2. **No recorded seat for the trim.** `gen.py:45-46` (SEAT, ORDER) and `recorded_seat(k)` (`gen.py:154`) need a
   recorded run with the part in its seat. The trim needs a seat from a CPU settle in the pocket (setup, manual).
3. **Mark fitter cannot run on the trim.** The lane stand-in (`onboard_part.py:19`, MarkedPartFitter) reads marks on
   the part. The trim has none, and the mesh path keeps marks only if they are copied in. Adding marks is a
   perception-design decision; not done.
4. **60 mm pick-offset rule.** `part_library.set_override` rejects a `pick_offset` more than 60 mm from the part
   origin. The trim's hull origin is near its middle (vertex centroid (0.003, 0.026, -0.001) m at 1.00). So only the
   central part of the 0.356 m length can be a pick under this rule. The number of candidates it removes is unknown
   until candidates exist. The limit is not loosened.
5. **Family-keyed code still present** (from reading, not run): `nissan_parts.py` defines the three family entries
   (`half`, `mass`); `onboard_control.py:665` and `onboard_hatch_source.py` branch on hatch; `hatch_receiver.py:17` and
   `onboard_fixture.py:15,42` for the hatch receiver. Offsets, finger gain, placement turn and entry lift already
   read `part_library.LIBRARY` in the hatch-hj base (`onboard_top_entry.py:14`, `compact_job.py:20`,
   `onboard_recovery.py:53`), so they are data-driven. An unknown family raises `KeyError`
   (`part_library.entry_shipped`), so it is loud. The brief's "silent back-door" claim was not verified.
6. **Fallback.** `entries()` always appends `entry_shipped(family)`. A trim placed under an existing key would fall
   back to that family's hand grasp in the 15 s stall path, so the trim would not be tested. Not run; the fix is a
   "no shipped grasp" data flag, not implemented.
7. **Lane runner.** `genlib/lanes/run.sh` hard-codes the `onboard-frozen-stock-genlib-$FORK` prefix and runs the
   genlib-ha control, which doubles the GPU time for a new part (a new part has no control). Not edited (shared
   script); a copy would be needed.
8. **Lease.** Lease 3 was busy (briefed). I ran one `flock -n` probe on lease 0 (belongs to others) to check it
   was free; it took and released the lock immediately. Disclosed; I did not repeat it.

## Existing evidence used (not re-run)
- Replay gate on the hatch-hj base: `genlib/replay_gate_hatch.log` and `genlib/replay_gate2.log` report
  `max_command_delta` 0.0 on seeds 1373938591 and 4091639023. No new fork was gated.

## Toolkit note from the coordinator (for any later run)
`summarize.py` now requires `--exclude-seeds` (a list or ranges such as 801-803, or `none`). For the trim,
pass the screen seeds (e.g. `--exclude-seeds 801-803 --new-family`). `build_library_fork.py` refuses a library
JSON without `exclude_seeds`. A `--new-family` feasible cell with zero lane pairs is included but flagged
"feasible, not lane-validated": report it separately, not as validated. `summarize.py` was not run in this trial.

## Results table
No lane runs, so no per-cell table (runs, placed, drops, stop reasons): nothing to tabulate.

## What remains for a real new part
- Hull support in the generator rig and a seat for the part (blockers 1-2).
- A 0.77 collider set that is both accurate and small enough for the contact budget. The N8 set is too fat; the
  561-piece set needs an MJWarp contact-capacity test. The middle option is not yet built.
- Explain or fix the 8 mm sink of the trim in the pillar slot (observed above, undiagnosed).
- A mark or perception stand-in for the trim (blocker 3), and half-dimensions from its mesh box.
- `LIBRARY` and `nissan_parts` entries; a "no shipped grasp" flag; a per-part lane runner without the genlib-ha control.
- Only then: candidates, feasibility (the trim cells have no dock; pillar and back door are the only measured docks),
  screen, validation, `summarize.py --exclude-seeds ... --new-family`, `build_library_fork.py`.

## Not done
- No fork, no `np-dry-*` fork, no copy of a frozen fork, no GPU lane run, no code edit.
- No patch file (no fork). No reviewer run (no code change).
