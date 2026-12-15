# Gate 2 diagnosis: long trim and pillar extraction

Simulation only. Development diagnosis of existing records. No new simulations were run, no policy code changed, and no seeds were drawn. Not a KPI attempt. Truth values appear only in evaluator-side records.

Machine-readable form: [diagnosis.json](diagnosis.json). It is built from `dyn_results_v2.json` (the post-review file; the v1 file gave 3/32 under stick before review fixes, as FINDINGS notes) and `validation/december/development.json`.

## Which records

- **0/32 (release) and 2/32 (stick)** are the long-trim dynamic bench: 8 poses x 4 draws x 2 solvers, floating-hand fixture, part pre-pulled 0.36 m, then a straight 0.51 m withdraw with no turn. A pass is a completed 0.51 m withdraw with no opposition loss, floor or palm flag and no rack hit.
- The 2 stick passes both come from one pose (rank 2, xc -0.15). The other two draws of that pose lost opposition during the hold.
- The bench does not model reach or IK. It cannot show a reach failure.
- No per-trial pillar dynamic record was found. Pillar figures are the summary numbers in FINDINGS (0/24 full draws, 0/6 offline).

## Failure classes (per trial)

| Class | release (32 fail) | stick (30 fail) |
|---|---:|---:|
| Opposition lost during withdraw | 31 | 27 |
| Opposition lost during hold | 1 | 2 |
| Opposition lost during grasp or lift | 0 | 0 |
| Short withdraw, no loss flag | 0 | 1 (pull 0.452 m; cause not identified) |
| Rack collision | 0 | 0 |
| No reachable grasp or IK failure | not modelled in bench | not modelled in bench |
| Joint or reach limit | not modelled in bench | not modelled in bench |
| Part reached floor (subset of losses) | 9 | 5 |
| Palm contact (subset of losses) | 3 | 5 |

Robot-in-the-loop records (rowC, 30 slots, one trial each) did not attempt full extraction. Long-trim pulls stopped at 92.4–94.1 mm (12 of 12) and pillar pulls at 83.8–84.6 mm (6 of 6). The stop reason is "far end still inside the source opening", set by the programme at its reach limit. None of these had robot-to-fixture contact.

Pull distance for the lost bench trials, after the 0.36 m pre-pull (min / median / max): release -0.066 / 0.58 / 0.78 m; stick -0.066 / 0.55 / 0.85 m. Lost trials can show more than the 0.51 m command because a dropped part keeps moving. The record does not store the time of loss, so the loss point should be read from the trace before it is quoted.

## Dominant limit: kinematic, as the station experiences it

| Quantity | Long trim | Pillar |
|---|---:|---:|
| Withdraw needed for full extraction | about 0.87 m | about 0.55 m |
| Reach from feet-planted dock (planner) | 0.10 m | 0.08 m |
| Plannable withdraw at dock (FINDINGS table) | 0.20 m; 0.30 m rejected (wrist IK, rack, path) | none at 0.12 or 0.20 m |
| Planner maximum single pull | 0.54 m | 0.54 m |
| Realised station pull (rowC) | 92–94 mm | 84 mm |

The 0.10 m reach matches the realised 92–94 mm and 84 mm pulls. Shortfall from the docked stance is about 0.77 m for the long trim and 0.47 m for the pillar.

Contact is not a limit: 0 rack hits in 64 bench trials and 0 robot-to-fixture contacts in rowC.

Grip is the second limit. Once reach is removed (fixture bench), the chosen grasps still lose opposition during the withdraw or hold in 61 of 64 trials across the two solvers. Only 2 of 32 pass under stick, and only from one pose. The stiffer solver helps, but the full draw is not reached reliably. So a reach fix alone would not clear the gate. Both limits have to be addressed.

## Regrasp and mid-withdraw step (right arm only)

Needed extra pull with a step: a regrasp at 0.36 m (long) or 0.15 m (pillar), so a backward step of about **0.26 m (long)** or **0.07 m (pillar)** while holding.

Evidence in the records:
- **Pillar, 0.07 m step:** plausible. A 0.07 m step-back target settled with truth error −0.040 to −0.007 m over 5 seeds at the S13 dock stance. The pillar bench stays flat to 0.15 m. A 0.07 m step is inside the measured accuracy.
- **Long trim, 0.26 m step:** not yet shown. A 0.26 m target gave −0.014 to +0.048 m truth error over 5 seeds. Earlier unloaded backward walking tracked only about 70% with a dead band, and the return-leg 0.18 m step-back timed out on 3 of 5 seeds.
- **Supported step with load:** a 1.4 or 2.7 N external load at the wrist gave no falls and a minimum pelvis height of 0.75 m. Hand drift was 8–9 mm, against 9.6–10.2 mm with no load, so the step itself, not the load, drives the drift.
- **Regrasp:** not demonstrated. 464 attempts on the bench failed their own positive controls, so the negatives do not count as a physical limit. The end pinch holds with rear support at friction-level force, so the pull to 0.36 m with support is statically feasible for all three parts.
- **Right-arm-only constraint:** a single-hand regrasp needs the part set on a surface (the shelf) while the hand opens and re-closes. Plausible, but untested.

Verdict: a pillar step is plausible right-arm-only. A long-trim step of 0.26 m plus a regrasp is plausible in principle but not demonstrated, and it needs both a working backward-step primitive and a regrasp bench that passes its controls.

## Recommended next experiment (simulation only)

1. Rebuild the regrasp bench so all three controls pass (short-trim lean 15.7°, release-and-re-close opposition at 0.9, long-trim flat to 0.40 m). Only then run regrasp at 0.36 m under stick with pre-registered seeds, counting the pass rate per pose.
2. In parallel, measure a backward step of 0.26 m with the right hand holding the part, using the head-depth stop. Record truth error and drift, with no left-arm contact.
3. Do not start loaded walking. Gate 1 is not passed.
