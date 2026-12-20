# Part2 / part3 extraction: diagnosis and first pull-length screen (development; gate pending)

Simulation only. Truth is used for evaluation only. Numbers are in `summary.json`; the screen was pre-registered in `PRE_REGISTRATION.md` before the sweep (one smoke pair and one identity run came first and are not counted).

## 1. Premise correction: the part is in the hand

The insert-study note said the part2/part3 runs "end with the part 490 to 1250 mm from the wrist", meaning not in the hand. The stored runs do not support that reading.
- The distance is measured from the wrist to the part body origin. On rowA-S01 (part2, 0.81 m long, gripped at its end) it is 0.965 m before the reach and 0.515 m at the end, while the right fingers are touching the part and the part still rests on the shelf.
- rowA-S25 and rowA-S30 (part3, 0.49 m) never attempted a grasp. Their library had 0 candidates, so 0.49 m is the docked starting distance.
- 1.25 m was not reproduced. The largest distance found on rowA was 0.965 m, at t = 0.

## 2. Stored full-robot runs (101 part2/part3 runs, all in the main run store)

| Class | n | Notes |
|---|---:|---|
| Programmed short pull completed (69–94 mm). Hand on part at end. Part shelf-supported | 58 | part2 48, part3 10 (rowC, pairedC, shiftC/D-S28-932) |
| As above, plus robot–shelf contact | 10 | part2 S07: shiftA–D perturbed (8) and two pilots (69 mm); source_row1_shelf |
| No grasp candidates in the run's library (0 candidates) | 22 | part3, rowA/rowB/shiftA/shiftB, pilotS28, controlA-S28-fine |
| Planner refusal at dock (wrist IK, torso–elbow collision) | 7 | part3 shiftC/D (6), pilotS01 (1) |
| Excluded: RGB-only refusal, operator stop, service interrupt | 4 | |

None of the five suggested classes (no closure, slip in withdraw, rack collision, planner/reach failure, different candidate needed) fits the 68 grasped runs. `motion.Pick` sets `pull_m = 0.085` for every insert-mode slot. The long pull and downward turn exist only for hang-mode slots (part1). So no stored full-robot run ever tried to extract part2 or part3. All 68 stop at the policy's exit check, "Far end still inside the source opening". `contact_links` accumulates over the whole run, so these runs show hand contact at the end, not proven opposition.

## 3. Dev flag `insert_pull` and the pull-length screen

The flag `insert_pull` (metres, 0.05–0.30, default off, insert-mode slots only) replaces the 0.085 m pull. The withdraw waypoints are at most 10 mm apart, and the mean speed stays at or below the baseline's 0.09 m/s. With the flag off, the run is hash-identical to main (S01 seed 0).

Slots S01 and S07 (part2), S25 and S28 (part3). Seeds 0, 201, 202. `stick` solver. Each cell has n = 3, and the per-level part2 pool has n = 6. "Reached" means the pull reached at least 90% of the request with the hand on the part, no robot–rack contact, no left-arm contact and no solver warnings.

| Part | Pull | Reached | Wilson 95% | Other outcomes |
|---|---|---|---|---|
| part2 | 0.085 (off) | 5/6 | 44–97% | 1 shelf contact (S07 s201, also at baseline) |
| part2 | 0.12 | 5/6 | 44–97% | same S07 s201 shelf contact |
| part2 | 0.16 | 5/6 | 44–97% | same |
| part2 | 0.20 | 3/6 | 19–81% | 2 rack contacts (divider, shelf), 1 approach-contact abort |
| part2 | 0.25 | 1/6 | 3–56% | 3 approach-contact aborts, 2 rack contacts |
| part3 | 0.085 (off) | 6/6 | 61–100% | |
| part3 | 0.12, 0.16, 0.20 | 0/6 each | 0–39% | a deterministic planner refusal (wrist IK, torso–elbow collision), not 18 independent failures |

- **Part2:** the longer shelf-supported pull works to 0.16 m with the same top-ranked grasp as at baseline. The outcome matches flag-off on all 6 slot–seed pairs. From 0.20 m the top grasp fails planning. The ranker then falls back to other candidates, which touch the header or divider. The dynamic pulls of 0.20 m at S01 and S07 (seed 0) exceed the 0.12–0.13 m kinematic planted-reach figure. That is a scoped correction: two slots, a different candidate, n is small.
- **Part3:** the planner refuses any pull above 0.085 m. In a planner-only check from the recorded estimate, 0.09 m is already refused.
- This screen measures a shelf-supported pull only. It does not test a hold or an extraction.

## 4. Post-hoc planner-only probes (not registered; no dynamics)

An offline patch sweeps the waist toward the planner's existing exit posture during the short withdraw (the same sweep the long hang-slot pull already uses).
- part3: the planner accepts 0.16 m at S25 and S28 and refuses 0.18 m.
- part2 at S01: it accepts 0.25, 0.30 and 0.36 m (0.36 m is the shelf-supported regrasp distance from the gate-2 near-CoM study), and refuses 0.45 m. The 0.36 m plan uses a fallback candidate that touched the header on approach in dynamics.

## 5. Physical-limit verdict

No physical limit was established here. The part masses (0.23 kg and 0.46 kg) are small. All refusals above are planner acceptance failures at a fixed dock. The earlier static bounds stay the candidate limits, and none was tested dynamically here: the part2 end-pinch cantilever after shelf exit, and part3 end grasps needing 123–162 N against about 78 N.

## 6. Proposed next steps

1. Add a flagged waist sweep to the insert withdraw. Screen part3 to 0.16 m and part2 to 0.30 m dynamically on dev seeds.
2. Then run a shelf-supported pull–release–regrasp near the CoM. For part2 this is the gate-2 two-stage primitive (114009-c120, 11/20 on a floating hand). Part3 needs new near-CoM or palm-support candidates.
3. For the last part of the withdraw, use whole-body step-back while the part is still supported.
