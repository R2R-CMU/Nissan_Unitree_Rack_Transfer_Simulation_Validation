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

## 7. Off-support hold test of end grasps (development; gate pending)

Protocol: `CANTILEVER_PRE_REGISTRATION.md`, with Amendments A1 and A2. Data: `cantilever_results.json`. Script: `cantilever_bench.py` (run-2 sha256 8bfbef6f…).

**Why a bench.** The full robot cannot reach the unsupported condition. At the longest working pull (part2, 0.16 m) the centre of mass is still on the shelf, and the slot lift room is 25 mm for part2 and 8.7 mm for part3.

**Bench.**
- The floating hand from `trimstack.grasp_bench.Bench`, with the released hand MJCF and its actuator limits.
- The real part meshes, mass and inertia; the engine contact parameters; `stick`.
- The part rests on its weight-bearing slot support. Walls and ceiling are disabled. The part1 divider stays active as a side contact.
- Sequence: grasp, then lift 100 mm, then hold 7 s.
- Drift is measured at the grasp point, in the wrist frame.

**Run 1** (seeds 401–402) is invalid under its own rule. Its positive control failed for a fixture reason (A2), so it is not used for the verdict.

**Run 2** (seeds 403–404, counted):

| Part | Arm | Pass | Wilson 95% | Lifted clear | Lost (>20 mm or >0.2 rad) | Median max rotation from closure | Median digit normal force in hold | Max digit force |
|---|---|---|---|---|---|---|---|---|
| part1 (control) | L | 10/26 | 22–57% | 11 | 12 | 11.3° | 15.0 N | 52 N |
| part2 | L (library closure) | 0/28 | 0–12% | 0 | 12 | 10.6° | 5.6 N | 24 N |
| part2 | S (squeeze to actuator limit) | 0/28 | 0–12% | 2 | 21 | 22.2° | 28.2 N | 58 N |
| part3 | L | 0/12 | 0–24% | 0 | 12 | 14.7° | 12.5 N | 30 N |
| part3 | S | 0/12 | 0–24% | 0 | 12 | 15.6° | 31.3 N | 34 N |

Pooled: part2 0/56 (0–6.4%), part3 0/24 (0–13.8%). Median grasp-point slip from closure was 1.9–7.0 mm. The failure is rotation in the hand about the grip, not translation.

**Verdicts.** The positive control is valid at 10/26. Under the registered rule, both bounds are confirmed: an end grasp from the current library does not hold either part off its support.
- **Part3:** at the actuator limit the hand delivers at most 34 N of summed digit normal force (median 31 N), and all 12 squeeze trials lose the part by rotation. This is below the optimistic ~78 N estimate and far below the 123–162 N static requirement.
- **Part2:** one candidate (index 13) under full squeeze lifted the part fully clear on both seeds, 97–100 mm. Grasp-point slip was ≤ 1.8 mm, rotation from closure about 7°, and hold drift ≤ 0.8 mm / 2.6°. It fails only P6, because the palm touches the part during the hold. So a palm-assisted end grasp can carry the part2 cantilever in this model. The bound applies to the library's digit-only pinches. It is not a hand capacity limit. Even the palm-assisted case rotates about 7° from closure, more than the 3° in-hand screen allows.

**Consequence.** Extraction of both parts needs a regrasp near the centre of mass while the part is still on the shelf, or a different grasp type (palm support). End-grasp withdrawal alone will not do.

**Caveats.**
- Bench only: floating wrist (90 N, 5 N·m), no arm or balance.
- Disabled walls let the hand pass through them for part2 and part3.
- The part1 control touches the divider in 99–100% of hold samples. Divider friction may make the control easier to pass.
- Arm S clips the squeeze target to the joint limits (not in the A2 text). Thumb_1 still reached 0.86–1.0 of its limit on the part2 candidates the clip affects.
- Contacts are sampled every 5 ms.
