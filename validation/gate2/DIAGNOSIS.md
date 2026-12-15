# Gate 2 diagnosis: long trim and pillar extraction

Simulation only. Diagnosis of existing records. No new trials were run, no policy code changed and no seeds were drawn. Truth values appear only in evaluator-side records. Machine-readable summary: [diagnosis.json](diagnosis.json).

## Bottom line

- The 0/32 (release) and 2/32 (stick) records are a long-trim fixture bench with a floating hand. It has no arm, so it cannot show reach or IK failures. Of its 64 trials, 61 lost opposition, 1 stopped short without a loss flag, and 2 passed. No trial hit the rack.
- The robot-in-the-loop station never attempted a full extraction. Long-trim pulls stop at 92–94 mm and pillar pulls at 84 mm. The station stop is a planner request, not a measured reach limit (see below).
- Two limits block a full draw, and each is sufficient on its own. Kinematic: the full draw needs about 0.87 m of travel, while the arm reaches 0.20 m (0.30 m rejected) from the dock. Grip: when reach is removed, the chosen grasps still lose opposition in 61 of 64 trials. Offline full draws also hit the rack in 35–36 of 100 long-trim candidates.

## Which records

- **Long-trim dynamic bench** (`dyn_results_v2.json`, post-review; v1 is superseded): 8 poses x 4 draws x 2 solvers, fixture part2 seated at S01. The part is pre-pulled 0.36 m, then a straight 0.51 m withdraw with no turn follows. A pass is a completed 0.51 m withdraw with no opposition loss, floor, palm or rack flag. The stick profile gives 30 failures (the "30/32"). Every trial is long trim. No pillar trial appears in this bench.
- **Robot-in-the-loop station**: `validation/december/development.json`, studies rowC and shiftD.
- **Offline full-draw grasp tests**: `repro_01/part2_trials.json` (long, 100 candidates per profile, commanded up to 0.87 m) and `pinch_01/part3_trials.json` (pillar, 6 candidates per profile, commanded up to 0.54 m).
- **Live S07 long-trim pulls** (`dec_motion_dev/split/live4.txt`, 16 attempts at 0.85 m, older development log).

## Failure classes

Dynamic bench, per trial (release n=32 failures; stick n=30 failures):

| Class | release | stick |
|---|---:|---:|
| Not engaged, part pushed in (pull ≤ 0, grasp opposition < 0.7) | 3 | 3 |
| Opposition lost during withdraw | 28 | 24 |
| Opposition lost during hold | 1 | 2 |
| Short withdraw, no loss flag | 0 | 1 |
| Rack collision | 0 | 0 |
| Part reached floor (subset of losses) | 9 | 5 |
| Palm contact (subset of losses) | 3 | 5 |

The stick short trial (rank 3, draw 0) stopped at 0.452 m. Its opposition stayed at 1.0 through withdraw and hold. Wrist-relative drift from closure was 9.5 mm, yet the part origin moved about 58 mm less than the hand. The summary does not explain that gap. It needs the trace before it is interpreted.

Pull distance is measured from the pre-pulled position. For lost trials it includes the displacement of a part that has dropped or moved. Lost-trial pull (min / median / max): release -0.066 / 0.58 / 0.78 m; stick -0.066 / 0.55 / 0.85 m. The time of loss is not stored, so the loss point needs the trace before it is quoted.

Offline full-draw tests, long trim (worst class per candidate, 100 candidates per profile, zero full passes):

| Class | parts profile | fine profile |
|---|---:|---:|
| Rack contact | 35 | 36 |
| Grip loss | 57 | 57 |
| Palm contact | 8 | 7 |

Pillar offline (6 candidates per profile, all failed): grip loss 6 and 6.

Robot-in-the-loop, from development.json:
- **rowC long (S01–S12, n=12):** pulls 92.4–94.1 mm. Stop reason is "far end still inside the source opening". No robot-to-fixture contact.
- **rowC pillar (S25–S30, n=6):** pulls 83.8–84.6 mm. Same stop reason.
- **shiftD:** long trims stopped at 92–94 mm. Two of four short trims lost opposed finger load (S13 at 517 mm, S19 at 515 mm). Three pillar runs returned "no feasible grasp at this dock" (S25 seed 811, S28 seed 811, S25 seed 932). One pillar run stopped at 83.8 mm.
- **live4 (S07, 0.85 m, 16 attempts):** 13 lost opposed finger load, 1 early contact during approach, 1 wrist-IK failure, 1 unclassified jump. This is the only per-attempt IK failure found for a long trim.

## Why the station stops at 92–94 mm and 84 mm

The stop reason comes from the exit check in `trimstack/policy.py:79`, which fires when the projected rear is still inside the opening. The pull length is a planner request set in `trimstack/motion.py:321`: 0.115 m for sling mode when not full, 0.085 m for non-sling mode, and part length plus 0.0585 m only in the full sling case. The realised stops sit just under those requests. The README says the programme deliberately limited the draw after full extraction failed offline. So the 92–94 mm figure reflects the request, not a measured reach limit. The request and the realised stop are not reconciled in these records.

## Kinematic limit

| Quantity | Long trim | Pillar |
|---|---:|---:|
| Full extraction travel | about 0.87 m (part length about 0.81 m plus 0.0585 m margin, `motion.py:321`) | about 0.55 m |
| Reach from dock, planner (`reach_sweep.json`, part2 S01–S12) | 0.20 m planned in all rows; 0.30 m and beyond: no candidate | none at 0.12 or 0.20 m |
| Reach from feet-planted dock, per FINDINGS | 0.10 m | 0.08 m |
| Planner single-pull cap | 0.54 m | 0.54 m |

Consistency check: rowC S01 shows a pull of 92.65 mm and an engine `final_rear_mm` of 720.2 mm (`engine.py:271`, far-end x in mm). Their sum, 812.8 mm, matches a part of about 0.81 m. After the 92.65 mm pull, the far end still has about 0.74 m to travel to clear the front (x < -0.025 m, `policy.py:79`). The total is therefore about 0.84–0.87 m. The shortfall from the dock to full extraction is about 0.67 m (using the 0.20 m reach) to about 0.77 m (using 0.10 m).

Reach is the largest measured shortfall. The 0.10 m figure is from FINDINGS and has no supporting sweep file in these records. The only sweep file found gives 0.20 m.

## Contact and grip

- **Rack contact** is absent from the dynamic bench (0/64). It is present in the offline full-draw tests (35–36 of 100 long-trim candidates per profile). Those tests use different grasps and a different withdraw path, so the two results are not in conflict. The offline rack contacts are a real contact limit on those grasps.
- **Grip** is the binding limit once reach is removed. 61 of 64 bench trials lost opposition. Only 2 passed under stick, both from one pose (rank 2, xc -0.15), and the other two draws of that pose failed during hold.
- In the bench, the stiffer solver bracket moves full draws from 0 to 2 of 32, and both passes come from one pose.

## Regrasp and mid-withdraw step (right arm only)

A regrasp at 0.36 m would need a step-back of about 0.26 m (long) if reach is 0.10 m, or about 0.16 m if reach is 0.20 m. Total base retreat with the part held is about 0.67–0.77 m. A pillar regrasp at 0.15 m needs about 0.07 m of step.

Evidence:
- **Pillar step of 0.07 m:** plausible. Unloaded step-back to a 0.07 m target settled at truth error -0.040 to -0.007 m over 5 seeds at the S13 dock stance. The pillar bench stays flat to 0.15 m.
- **Long-trim step of 0.16–0.26 m:** not shown. A 0.26 m target gave -0.014 to +0.048 m over 5 seeds. However, the return-leg 0.18 m step-back timed out on 3 of 5 seeds, and backward walking tracked about 70% with a dead band below about 0.10 m/s.
- **Loaded step:** with a 1.4 or 2.7 N wrist load there were no falls and a minimum pelvis height of 0.75 m. Hand drift was 8–9 mm, against 9.6–10.2 mm with no load.
- **Regrasp:** not demonstrated dynamically. The 464-attempt bench failed its own controls and was rebuilt. The 0/32 under-grasp trial contains no regrasp step. Offline, a near-COM regrasp at S13 has 2 geometric passes in 38,621 candidate records (`dev/regrasp-orient`, `orient_search_summary.json`), and 0 of 44 stow refinements are feasible because of wrist intrusion. Single-hand regrasp is therefore close to geometrically infeasible at S13 on current evidence.

Verdict: a pillar step is plausible right-arm-only. The long trim needs a 0.16–0.26 m step plus a regrasp; neither is demonstrated, and the near-COM regrasp is nearly infeasible on the records. The gap should be closed with measurements, not assumed.

## Recommended next experiment (simulation only)

1. Measure the feet-planted reach sweep for part2 and part3 at the actual docks, recording the maximum planned withdraw per candidate and the rejection reason. This settles 0.10 m versus 0.20 m.
2. Re-run the long-trim dynamic bench with a backward hand-and-base translation of 0.16–0.26 m, from the 0.36 m point, on pre-registered seeds. Log the time of loss and hand x, and report pull and loss separately. Use the rank 2 pose and the other poses on the same seeds, under stick.
3. Inspect the 35 offline rack contacts for their location on the far end. If they occur on the shelf lip, add a path-shape check before the next gate.

Do not start loaded walking. Gate 1 is not passed.
