# Pre-registration: gait-phase-aware approach brake (`NAV_DEV_PHASE_BRAKE=1`), paired test on fresh seeds

Written and committed before any run on the test seeds. Simulation only. Truth is used for evaluation only.

## Change under test

`dev/phase-brake`, code frozen at the plan commit. It applies to the S13 approach (`Approach._walk`, including retries) and to the destination approach (`DestApproach._walk`).

When the existing brake condition is met, the controller predicts where it will settle: the visual pelvis range plus the
feet-midpoint offset. The offset comes from forward kinematics in the controller's own model, using the joint encoders and the
IMU-integrated attitude.

If the prediction is short of the goal by more than 0.07 m, the brake is deferred, and the robot keeps creeping until one of these happens:
- the next foot lift-off;
- 0.45 s have passed since the last touchdown (touchdowns are detected from the forward-kinematics foot heights; no contact data);
- the estimated pelvis position reaches 2 cm past the goal;
- the walk deadline is about to expire.

Once deferred, the decision is latched.

Motivation, from development seeds 3300–3459 (FINDINGS, 17 Dec):
- every corridor stop was a brake in early double support, which settles at the feet midpoint about 0.08–0.09 m short;
- a late brake lets the trailing foot complete its step.

Constants were set on development seeds and are fixed by this plan: −0.07 m, 0.45 s, 0.02 m, the touchdown gap 0.02 m and the touchdown land 0.008 m. Their history (v1 to v6) is in FINDINGS.

## Design

- **Seeds:** 3460–3619 (160). Never used before.
- **Arms:** both use `--solver stick --turn-offset 0.04 --sensor-error --tag-board --start-check-v2` and the record-only
  `NAV_DEBUG_LOG` and `NAV_GAIT_LOG`, so the 8770 opt-in profile is unchanged apart from the arm difference.
  - **B:** no extra setting.
  - **P:** `NAV_DEV_PHASE_BRAKE=1`. Every P result.json must contain `phase_brake`, and the script checks this.
- **Execution:** 3 parallel lanes (workstation memory); wall-clock timeout 3600 s.
- **Missing results:** a run with no result counts as a failure in the primary analysis. A run killed by an infrastructure fault (OOM or worker death with no traceback) is rerun once as a labelled second attempt; the primary analysis is also reported with that substitution.

## Endpoints

1. **Corridor stops (primary mechanism).** Runs whose controller reason is "Stopped outside the approach corridor" (S13 or destination), per arm.
2. **Full loops.** Truth-checked full loop: a controller full loop with all three legs passing the evaluator truth checks (dock error within 0.075 m / 0.16 rad, no fall, no rack or invalid contact).
3. **Other counts:**
   - runs with a fall or any rack contact;
   - truth dock x error distribution at S13 and at the destination, including the count above +0.05 m;
   - median and p95 loop time;
   - every failure reason.

## Pass rule (all must hold)

1. P has at most 2 corridor stops, and fewer than B. If B has fewer than 3, the result is "not enough events" and the change can at most be kept opt-in.
2. Full loops: P ≥ B, and the exact McNemar test does not show P worse at p < 0.05.
3. No increase in runs with a fall or in runs with any contact (counted separately). The median loop time is not more than 2 s worse.

**If all hold**, the brake may join the 8770 opt-in profile, with the default still off. Whatever the outcome, all failures are reported by class and per arm.

Analysis script: `validation/dest_dock/phase_brake_stats.py`, committed with this plan.

## Addendum 1 (17 December 2026; during the run, before any B vs P result was computed or read)

When this addendum was written, only completed-run counts and exit codes had been looked at (81 of 320 runs, all rc = 0).
The rule is made stricter, not looser.

1. **Rule 1 counts every P approach failure.**
   - For P, every run whose controller reason starts with "S13 approach" or "Destination approach" counts toward rule 1, whatever the reason. Reason: a brake that turns an undershoot into an overshoot fails as "Observation stance outside approach tolerance", not as a corridor stop. Development seed 3404 under v1 did exactly that, at +0.089 m.
   - A P run with no result also counts, as does a P run that did not reach the destination approach on a seed where B did.
   - B keeps the pre-registered corridor-stop count.
   - Rule 1 then becomes:
     - count(P) ≤ 2 and count(P) < B's corridor stops;
     - with fewer than 3 B events, the result is "not enough events" only if count(P) ≤ 2 and count(P) ≤ B's corridor stops.
2. **Settled position from truth.** The settled position at both docks is reported from truth (`debug_truth`) for every run, because `dock_error` is missing on exactly the overshoot failures. Also reported: P's outcome on every seed where B had a corridor stop.
3. **Implementation.** `phase_brake_stats.py` is updated in the same commit. Nothing else changes: the code under test (f13ff9d5), seeds, arms and the other rules are unchanged.

## Review note on the frozen code (17 December 2026; no rule change, recorded as limitations)

The reviewer checked f6613a31..f13ff9d5 and found no correctness bugs. Low-severity limitations of the code under test:

- **A latch can go stale.** `_pb_deferring` is updated only inside the brake zone. If range jitter moves the robot back out of the zone during a deferral, the next entry keeps deferring. Every exit is still bounded: lift-off, 0.45 s, the cap and the deadline.
- **The latch is not logged.** `pb_log` does not record whether the latch was held.
- **The 5.6 s deadline is defined twice.** It appears in `Approach.__init__` and in the DestApproach timeout, and the near-deadline guarantee depends on the two staying equal.

## Result (18 December 2026): FAIL under the pre-registered rule (Addendum 1). The flag stays development-only.

All 320 runs completed (rc = 0, no reruns). The result file is `phase_brake_test_3460_3619.json`.

| | B | P |
|---|---|---|
| Truth-checked full loops | 103/160 (Wilson 0.567–0.714) | 118/160 (0.664–0.800) |
| Corridor stops (S13 / destination) | 24 (12 / 12) | 3 (3 / 0) |
| Approach failures, any reason | 29 | 7 |
| Runs with a fall / any contact | 2 / 3 | 2 / 3 |
| Loop time, median / p95 | 78.5 / 85.8 s | 78.4 / 86.4 s |
| Truth settled position at the destination, max | +0.086 m | +0.088 m |

- **Paired comparison:** the discordant pairs are 22 P-only passes against 7 B-only passes, exact McNemar p = 0.008. 106 seeds have identical traces in both arms.
- **Rule 1 fails.** The Addendum 1 count for P is 7 approach failures:
  - 3 S13 corridor stops;
  - 3 destination "Rack lost";
  - 1 destination "No recent rack estimate at observation stance".

  That is more than 2.
  - **Scoring defect in the script:** it also counted seed 3584 a second time as "did not reach the destination", giving 8. That run is an S13 corridor stop that the script counted twice. The verdict is the same either way.
  - **Rule 2 passes:** P 118 against B 103, with p < 0.05 in P's favour.
  - **Rule 3 passes.**
- **P on the 24 B corridor-stop seeds:**
  - 16 full loops;
  - 2 S13 corridor stops, settled at −0.095 m and −0.076 m;
  - 6 later failures of a different class (all "turn: move timeout"), all of which had docked at both racks within the corridor.
- **The baseline differs between seed blocks.** B scored 103/160 here, against 131/160 for the same profile on 3300–3459. A rerun of B seed 3462 with the 3300–3459 frozen tree (8e689d82) reproduced this test's trace exactly, so the code is equivalent and the gap is between the seed blocks. Pass rates should therefore be compared only within a paired test.
- **Not adopted.** Under the pre-registered rule the change does not join the opt-in profile. Its effect on corridor stops (24 → 3) and on full loops (+15, p = 0.008) is recorded as the measured result. Any adoption will need a new pre-registered test on fresh seeds, decided before it is run. The rules above are not reinterpreted.
