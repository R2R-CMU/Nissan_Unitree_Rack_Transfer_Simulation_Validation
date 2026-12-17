# Pre-registration: own-body depth mask (`--self-mask`), paired test on fresh seeds

Written and committed before any run on the test seeds. Simulation only.

## Change under test

`--self-mask` (dev/self-mask 19b9c715, scoped in b21ab5e1). In the destination approach, before the first accepted
fit only (the seed fit and the acquisition sweep), the rack-front fit drops depth points that lie within bounding
spheres of the robot's own arm and hand geoms, grown by 0.04 m. All other fits (S13 approach, start check, aisle,
destination fits after acquisition) are unchanged. A global version changed source-side fits and diverged runs from the
first leg on (development seed 440 then failed `vis_back`), so it was not taken to test; it can get its own test when
carrying needs it. The sphere positions come only from the controller's nominal model, its encoder joints and its own attitude
estimate. The margin was fixed before any result and is not tuned.

Motivation: on seeds 3220–3299 (now development seeds), 5 of 6 destination "Rack lost" failures were a false first
acquisition at 0.27 m on the robot's own right hand (FINDINGS, 815ff677).

## Design

- Seeds: 3300–3459 (160). Never used before.
- Arms, identical in all other flags (`--solver stick --turn-offset 0.04 --sensor-error --tag-board --start-check-v2`,
  the opt-in profile served on 8770):
  - **B**: no extra flag;
  - **M**: `--self-mask`.
- Both arms also set the record-only `NAV_DEBUG_LOG` (verified to leave traces unchanged), to log the destination
  acquisition frames.
- Code frozen at the plan commit with `git archive`; 4 parallel lanes; wall-clock timeout 3600 s.
- A run with no result counts as a failure in the primary analysis. Timed-out runs are rerun once as labelled
  second attempts and reported as a sensitivity check only.

Because the change acts only at destination acquisition, B and M are expected to be trace-identical up to that point,
and identical throughout on runs where no own-arm point falls in the acquisition band. Identical traces are reported.

Analysis script: `validation/dest_dock/self_mask_stats.py`, committed with this plan and validated before launch on the
six logged development reruns (5 false acquisitions at 0.27 m against true 1.12–1.29 m, 1 correct at 0.960 against
0.956 m).

## Endpoints

1. **Mechanism (primary).** False destination acquisition: the first accepted destination fit differs from the
   evaluator's true range by more than 0.15 m. True range is −x of the evaluator truth sample (0.1 s grid,
   destination-rack frame) nearest the frame time. Denominator: runs that reach the destination approach; a run that
   reaches it with no accepted frame is counted separately as "no acquisition".
2. **Full loops.** Truth-checked full loop: controller-declared full loop with all three legs passing the evaluator's
   truth checks (dock error within 0.075 m / 0.16 rad, no fall, no rack or invalid contact).
3. Destination "Rack lost" count; falls; contacts; median and p95 loop time; every failure reason.

## Pass rule (all must hold)

1. M has at most 1 false destination acquisition, and fewer than B. If B has fewer than 3, the mechanism result is
   reported as "not enough events to demonstrate", and the change can at most be retained as opt-in.
2. Non-inferiority on truth-checked full loops: M ≥ B − 3 (out of 160), and the exact McNemar test does not show
   M worse than B at p < 0.05.
3. No increase in runs with a fall or any contact; median loop time not more than 2 s worse.

If 1–3 hold, the flag may become part of the opt-in profile (default still off). Whatever the outcome, all failures
are reported, by class, per arm.

## Secondary (no pass rule)

- Return-leg and start-check failure classes per arm. The mask also changes source-rack fits; seed 440 with the mask
  failed "vis_back: rack front lost" in the smoke, so these classes are watched explicitly.
- Wall time per run.

## Development checks before launch (scoped version b21ab5e1; development seeds only)

- Flag off, seed 440: 29cec111 / dc059353 / e82dc510 reproduced. Unit tests: 21 pass.
- Flag on, seed 440: trace identical to the unmasked run (dc059353, loop 73.42 s).
- Flag on, the five own-hand seeds: first destination acquisition 1.128–1.300 m (true 1.12–1.29 m); 3220 and 3225
  complete the loop; 3246 and 3279 fail later at "start check: rack not visible" (S0 arm, no tag board); 3243 fails at
  "start check: correction limit reached". Seed 3229 (side-offset mechanism) is trace-identical to its unmasked run.

## Addendum 1 (17 December 2026; during the run, before any B vs M result was computed or read)

Independent review of the analysis script found two defects that could change the verdict. Both are fixed in
`self_mask_stats.py` in the same commit as this addendum. No B vs M comparison had been computed when it was made; only
completed-run counts and exit codes had been looked at. The rules are made stricter, not looser:

1. **Rule 1 applies in the "not enough events" case too.** If B has fewer than 3 false acquisitions, the result is
   "not enough events (opt-in at most)" only if M also has at most 1 false acquisition and no more than B. Otherwise
   it is FAIL. Before the fix, the M count was ignored in that branch.
2. **Unknown counts as false for M.** For rule 1, an M run with no result, or one that did not reach the destination
   approach on a seed where B did, counts as a false acquisition. The script also reports M's outcome on every seed
   where B had a false acquisition, and lists the seeds where reaching the destination differs between arms.
3. **Rule 3.** Both the combined count of runs with a fall or a contact (the plan's wording) and the separate counts
   must not increase.
4. **Notes.**
   - With the −3 margin, the McNemar clause in rule 2 cannot fire: b − c ≤ 3 gives an exact p ≥ 0.25. Rule 2 is
     effectively the margin.
   - The script now asserts that `dest_debug` is present and that acquired runs have destination truth rows.
   - **Correction:** the Secondary section's sentence "The mask also changes source-rack fits; seed 440 with the mask
     failed …" describes the earlier global version and is wrong for b21ab5e1. In the scoped version, the source-side
     classes are watched only as a check that the arms stay identical.

**Validation.** Three synthetic fixtures were used: B=2 false with M=3 false; B=3 false with M missing on the same
seeds; and B=3 false with M=0. The old script gave NOT ENOUGH EVENTS, PASS and PASS. The fixed script gives FAIL, FAIL
and PASS. On the six development reruns it still finds 5 false acquisitions and 1 correct.

Not changed: the code under test (frozen at 8e689d82), the seeds, the arms and the endpoints. The reviewer's notes on
stale help text and comments, and on the unused `self_mask` plumbing in the S13 approach and the locomotion skill, are
for the merge step.
