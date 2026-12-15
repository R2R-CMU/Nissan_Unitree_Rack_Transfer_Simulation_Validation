# Gate 2 diagnosis: long trim and pillar extraction

Simulation only. Diagnosis of existing records. No new trials were run, no policy code changed and no seeds were drawn. Truth values appear only in evaluator-side records. Machine-readable summary: [diagnosis.json](diagnosis.json).

## Bottom line

- The **0/32 (release) and 2/32 (stick)** records are a long-trim fixture bench with a floating hand, so they have no arm and cannot show reach or IK failures. All 64 trials are long trim, from fixture part2 seated at S01. No pillar trial is in this bench. Of the 64 trials, 61 lost opposition, 1 stopped short without a loss flag, and 2 passed. None hit the rack.
- The **robot-in-the-loop** station never attempted a full extraction. Long-trim pulls stop at 92–94 mm and pillar pulls at 84 mm, set by the planner's pull request (see below), not by a measured reach limit.
- **Dominant limit: kinematic, for a single planted pull.** The full long-trim extraction needs about 0.87 m of travel. The longest single pull recorded from the dock is about 0.51 m (short trims, rowC), and the planner cap is 0.54 m. The shortfall is at least 0.33 m beyond any single planted pull, and about 0.67 m beyond the planner's 0.20 m plannable reach for the long trim.
- **Grip is the second limit.** The 0/32 and 2/32 records measure grip once reach is removed. Offline full draws also hit the rack in 35–36 of 100 long-trim candidates. Either limit alone blocks a full draw.

## Which records

- **Long-trim dynamic bench** (`dyn_results_v2.json`, post-review; v1 is superseded and gave 3/32 stick before fixes): 8 poses x 4 draws x 2 solvers. The part is pre-pulled 0.36 m, then a straight 0.51 m withdraw runs with no turn. A pass needs a completed 0.51 m withdraw with no opposition-loss, floor, palm or rack flag. The stick profile has 30 failures (the "30/32").
- **Robot-in-the-loop station**: `development.json`, studies rowC and shiftD.
- **Offline full-draw grasp tests**: long trim (`repro_01/part2_trials.json`, 100 candidates per profile, commanded up to 0.87 m); pillar (`pinch_01/part3_trials.json`, 6 candidates per profile, commanded up to 0.54 m, so never a full 0.55 m extraction).
- **Live S07 long-trim pulls** (`live4.txt`, 16 attempts at 0.85 m, older development log).

## Failure classes

Dynamic bench, per trial (release n=32 failures; stick n=30 failures):

| Class | release | stick |
|---|---:|---:|
| Pushed in during approach, then lost opposition at withdraw onset (pull ≤ 0, lift opposition ≥ 0.5) | 2 | 3 |
| Never engaged (pull ≤ 0, lift opposition 0) | 1 | 0 |
| Opposition lost during withdraw | 28 | 24 |
| Opposition lost during hold | 1 | 2 |
| Short withdraw, no loss flag (approach push-in, inferred) | 0 | 1 |
| Rack collision | 0 | 0 |
| Part reached floor (subset of losses) | 9 | 5 |
| Palm contact (subset of losses) | 3 | 5 |

All six pushed-in trials are the rank 3 pose (xc -0.30). That pose has the smallest part clearance in the set, 5.64 mm, against ±3 mm draw noise. The class is therefore approach push-in, not grasp failure. Five of the six reached lift opposition of 0.87–1.0 before losing at withdraw onset. The one "never engaged" case is release rank 3 draw 3, with lift opposition 0.

The stick short trial (rank 3, draw 0) stopped at 0.452 m, with opposition 1.0 through withdraw and hold and wrist-relative drift from closure of 9.5 mm. `x0` is taken before approach. So its 0.452 m is best read as a clean 0.51 m draw minus about 58 mm of push-in during approach. This is an inference from the code, not a trace-verified result.

Pull distance is measured from the pre-pulled position. It is the part origin's displacement, not a withdrawal measure. For lost trials it includes post-loss motion (a dropped part keeps moving). Lost-trial pull (min / median / max): release -0.066 / 0.58 / 0.78 m; stick -0.066 / 0.55 / 0.85 m. The time of loss is not stored, so a loss point needs the trace before it is quoted.

Offline full-draw tests, long trim (worst class per candidate; zero full passes):

| Class | parts profile | fine profile |
|---|---:|---:|
| Rack contact | 35 | 36 |
| Grip loss | 57 | 57 |
| Palm contact | 8 | 7 |

Pillar offline (6 candidates per profile, all grip loss): 6 and 6.

Robot-in-the-loop, from `development.json`:
- **rowC long (S01–S12, n=12):** pulls 92.4–94.1 mm; stop reason "far end still inside the source opening"; no robot-to-fixture contact.
- **rowC pillar (S25–S30, n=6):** pulls 83.8–84.6 mm; same stop reason.
- **rowC short (S13–S24, n=12):** pulls 505–508 mm, all clear and held. This is the largest single planted pull in the records.
- **shiftD:** long trims stopped at 92–94 mm. Two of four short trims lost opposed finger load (S13 at 517 mm, S19 at 515 mm). Three pillar runs returned "no feasible grasp at this dock" (S25 seed 811, S28 seed 811, S25 seed 932). One pillar run stopped at 83.8 mm. One long-trim run (S07 seed 811) recorded robot-fixture contact.
- **live4 (S07, 0.85 m, 16 attempts):** 13 lost opposed finger load, 1 early contact during approach, 1 wrist-IK failure, 1 unclassified jump.

## Why the station stops at 92–94 mm and 84 mm

The stop reason comes from the exit check in `trimstack/policy.py:79`, which fires while the projected rear is still inside the opening. The pull length is a planner request set in `trimstack/motion.py:321`: 0.115 m for sling mode when not full, 0.085 m for non-sling mode, and part length plus 0.0585 m only in the full sling case. The realised stops sit just under the 0.115 m and 0.085 m requests. The README states that the programme deliberately limited the draw after full extraction failed offline. So the 92–94 mm and 84 mm stops are request-limited. They do not establish a reach limit. These records do not reconcile the request with the realised stop.

## Kinematic limit

| Quantity | Long trim | Pillar |
|---|---:|---:|
| Full extraction travel | about 0.87 m (part length about 0.81 m plus 0.0585 m margin, `motion.py:321`) | about 0.55 m |
| Planner plannable pull from the dock (`reach_sweep.json`) | 0.20 m planned in all 12 rows (S01–S12); no candidate at 0.30 m or more | no candidate at any length tested (0.20–0.54 m, S25–S30) |
| Planner single-pull cap (`motion.py`) | 0.54 m | 0.54 m |
| Largest pull recorded from the dock with feet planted | rowC short trims 505–508 mm (a different part and grasp set) | none |
| Rear-supported pull held (`pullout.json`, part2 S01) | supported to 0.40 m; fails from 0.42 m | not tested |

Consistency check: rowC S01 shows a pull of 92.65 mm and an engine `final_rear_mm` of 720.2 mm (`engine.py:271`, far-end x in mm). Their sum, 812.8 mm, matches a part of about 0.81 m. After the pull, the far end still has about 0.74 m to travel to clear the front (x < -0.025 m, `policy.py:79`). The total is about 0.84–0.87 m.

The 0.10 m and 0.08 m "feet-planted reach" figures in FINDINGS match the 0.115 m and 0.085 m default requests and have no supporting sweep file in these records. They are not treated here as reach values.

The reach limit for the long trim is a reach window on the grasp site, not a travel figure. The short trim pulled 505–508 mm from the dock. The long trim's grasp sites sit at the far end, where the planner's wrist IK and rack clearance reject the withdraw (FINDINGS: wrist IK, rack collision, path continuity at 0.30 m). Pillar candidates fail at every length in `reach_sweep.json`, and FINDINGS reports wrist IK and torso-elbow self-collision as the causes.

## Contact and grip

- **Rack contact** is absent from the dynamic bench (0/64), but present in the offline full-draw tests (35–36 of 100 long-trim candidates per profile). The two use different grasps and withdraw paths, so the results are not in conflict. The offline contacts are a real contact limit on those grasps.
- **Grip** is the binding limit once reach is removed. 61 of 64 bench trials lost opposition. The two passes under stick both come from one pose (rank 2, xc -0.15). Its other two draws failed during hold.
- The stiffer solver bracket moves full draws from 0 to 2 of 32, and both passes come from one pose.

## Regrasp and mid-withdraw step (right arm only)

Rear-supported pull is feasible to 0.40 m (`pullout.json`, part2 S01). A regrasp at about 0.36 m would therefore need a backward step of about 0.16–0.26 m, depending on the planted reach used (0.20 m planned versus 0.10 m request). Total base retreat with the part held is about 0.67–0.77 m.

The long-trim under-grasp frontier from FINDINGS gives 567 opposed and clean closures out of 1,600 finalists. Of these, 161 carry at least 1.3x weight with the released friction profile, and 6 with part-only friction. Dock reach has not been checked for these poses, so the frontier is not yet a reachable regrasp.

Evidence on stepping:
- **Pillar step of 0.07 m:** plausible. An unloaded step-back to a 0.07 m target settled at truth error -0.040 to -0.007 m over 5 seeds at the S13 dock stance.
- **Long-trim step of 0.16–0.26 m:** not shown. A 0.26 m target gave -0.014 to +0.048 m over 5 seeds. However, the return-leg 0.18 m step-back timed out on 3 of 5 seeds, and backward walking tracked about 70% with a dead band below about 0.10 m/s.
- **Loaded step:** with a 1.4 or 2.7 N wrist load there were no falls and a minimum pelvis height of 0.75 m. Hand drift was 8–9 mm, against 9.6–10.2 mm with no load.
- **Regrasp:** not demonstrated dynamically. The 0/32 under-grasp trial has no regrasp step. The short-trim near-COM records in `dev/regrasp-com` and `dev/regrasp-orient` apply to a part1 short trim inside the rack and are not applied to the long trim here.

Verdict: a pillar step is plausible right-arm-only. A long-trim step of 0.16–0.26 m plus a regrasp is plausible in principle but not shown, and the frontier poses have not been checked against dock reach.

## Recommended next experiment (simulation only)

1. Run a dock reach sweep for part2 at its real grasp sites (not a request value), reporting per candidate the maximum planned withdraw and the rejection reason, using pre-registered seeds. This settles the 0.20 m versus 0.51 m question for the long trim.
2. Re-run the long-trim dynamic bench with a backward hand-and-base translation of 0.16–0.26 m from the 0.36 m point, on pre-registered seeds under stick. Log the time of loss, hand x and part x, and report pull and loss separately.
3. Inspect the 35 offline rack contacts for their location on the far end. If they occur on the shelf lip, add a path-shape check before the next gate.

Do not start loaded walking. Gate 1 is not passed.

## Addendum: instrumented stick re-run (evaluator-only logging, no policy change)

Script: private, not committed. Summary: [loss_rerun.json](loss_rerun.json). The run used `dyn_trial.trial` unchanged, with evaluator-side logging of part-rack and finger normal forces, wrist-relative drift, part x and CoM x. It covered 8 poses x 2 draws under stick.

**Not reproduced.** The re-run does not match the stored `dyn_results_v2.json` for any of the 16 trials (`match 0/16`). Draw 0 of rank 2 gave 0.513 m and a full draw in both a single process and a fresh process per trial, while v2 records 0.543 m with a loss. `dyn_results_v2.json` was written at 22:09:32, and commit 05d942e9 (the review-fix commit) at 22:09:36, so the record may come from different code. Until this is resolved, the v2 counts (0/32, 2/32) are unconfirmed by re-run.

**Loss classes are not resolved.** The pre-declared snag rule (rack normal force >= 0.5 N in the 200 ms before loss) is invalid. The part rests on the shelf, so rack contact is present throughout withdraw. The weight is about 1.3 N, so every loss scored as "snag" (14/14). Rack normal force before loss was 1.0–6.6 N (about 0.7–5 times part weight). Telling support from snag needs a spike above the static support load, which was not implemented.

**Gravity-moment bound not computed.** It needs finger moment arms (joint axis to pad) and the pinch span at each grasp site. Neither was logged. The bound is not evaluated here.

**Finding that stands:** the bench's rack flag counts only hand-rack contacts. The part-rack contact is not flagged, so the bench's "0 rack hits" cannot show that the part avoided the shelf.

Next: resolve the v2 reproduction against the code state at 22:09, then repeat the instrumentation with a spike threshold set relative to the static support load.

## Correction and v3 re-run (supersedes the addendum above)

The earlier "not reproduced" result came from using `dyn_trial.py`. The v2 records were generated by `underhook_dynamic.py` at commit 05d942e9, which uses the per-pose noise seeds. Under that driver, the current code reproduces v2 on 16 of 16 trials (draws 0–1 of the 8 poses). The earlier `loss_rerun.json` is therefore from the wrong driver and should be disregarded.

Consistency: v2 has 15 losses among these 16 trials (draws 0–1). The v3 re-run also has 15. Neither has any pass in these draws, so the aggregate is consistent.

**Rule applied as pre-declared** (`SNAG_RULE.md`, commit 45268ff7, before data): k = 2, friction-level or stall, and a 200 ms window.
- SNAG: 12 of 16.
- OTHER: 3 of 16 (no rack spike; rotation or lever criteria not met).
- No loss: 1 (the short pull, rank 3 draw 0).
- Stall criterion was never met (0 of 16). All snag classes passed the friction-level test (rack tangential force >= 0.5 x normal at the spike sample).

Caveat: the friction-level test can also be met by sliding friction on the shelf during support, so SNAG here means "spike plus tangential load," not proven shelf snag. A stricter test would need the spike to exceed the static support force. The part weighs 0.23 kg (about 2.3 N), which is not the 1.3 N used earlier in FINDINGS.

**Gravity-moment bound: not evaluated for most trials.** It needs thumb and at least one other pinch digit in contact during withdraw. That held in only 2 of 16 trials. Where it held, at 500 mm pull, N_req was 6.6 N against N_cap of 84 N (ratio 0.08 in the second trial; 0.06 in the first). At the Dex3 joint limits, these sites can resist gravity at the moment with margin. The bound therefore does not show infeasibility for these sites. N_cap uses the weakest joint per digit with no friction credit, so it is conservative in the other direction only if the controller saturates the joints. The bound is a diagnostic, not a physical limit proof.

Net reading: the stick losses are mostly rack-contact events (SNAG class) rather than gravity-moment slips. The gravity bound does not show that these grasp sites exceed the actuator limit. Next: a strict spike test against the static support force, and full pinch-digit coverage in the logs.

## Loss geometry (evaluator-side, stick, 8 poses x 2 draws; see loss_geometry.json)

- **Consistency checks.** The 0.87 m full-extraction figure is `motion.py:321`: part2 length 0.8069 m plus 0.0585 m margin, which gives 0.865 m. It is not a depth or a travel to the rack front. part2 is the long trim (scene.json "Long curved trim", 0.807 x 0.098 x 0.075 m, 0.23 kg). The library mesh hash (5d11c3ad...) equals the workcell `parts/part2/visual.stl`, so the library and bench use the same mesh.
- **Lift room.** The CAD slot at S01 is 100 mm tall and the part is 74.5 mm thick, so 25.5 mm of total vertical room. In the simulation, the top of the opening sits 24–26 mm above the part top at the loss step (S_header, 4 trials where the header overlaps the footprint). The two agree.
- **Loss instant.** In 13 of 14 losses the part has no contact with any rack box at the loss step, and no rack box overlaps its footprint within 2 mm vertically. The rack-force spikes used by the SNAG class happened earlier in the 200 ms window, so the part is in free air when opposition is lost. The SNAG label therefore describes an earlier contact, not the loss itself.
- **The exception.** The rank 3 draw 1 trial (OTHER) has five part-rack contacts on S_shelf1 at the loss step, with normals +z. Part-local contact points are about x = -0.08 m (near the end of the trim, where the part's rear rests) and y = ±0.045 m (the edges). The contact is on the shelf top, not the front lip.
- **Net.** The contact at loss is almost never with the rack. The mechanism of loss, which happens in free air after an earlier contact, is unresolved. This is the next thing to pin down.

## Hypothesis H (pre-registered in H_pre_registration.md, commit e7c3d7ba, before evaluation)

Result: **H not supported.** Evaluated per trial in `H_evaluation.json`.

- (a) Shelf contact ends within 200 ms before loss: 10 of 16. Among the 12 SNAG losses, 10 pass (1–163 ms). Two end 279 and 497 ms before loss. The three OTHER trials fail: rank 3 draw 1 still touches the shelf at loss, and rank 2 has no shelf contact in the 500 ms window.
- (b) CoM at or beyond the shelf front edge at loss: 14 of 16. The rank 3 trial fails. The CoM is 0.39–0.46 m beyond the edge at loss in the other 14. This is measured only at the loss instant, so it does not test timing.
- (c) Angular velocity mainly about the pinch axis: **not evaluable.** No trial has a thumb-plus-other-digit contact pair at any step in the 200 ms before loss, so no pinch axis exists during the window.

Reading: at the loss instant the fingers are not in two-digit contact with the part. The loss is a loss of the pinch itself, not a pivot about it, so H's mechanism does not apply. The data do not show what removes the fingers from the part. The implications (pinch axis parallel to gravity, reachability) are not applicable, because H failed. The library axis-versus-gravity check needs the grasp orientation, which is not stored in the library.

Caveat: the CoM timing test would need CoM position over the preceding 500 ms, which is logged but not yet analysed against the edge crossing.

## Pinch timing and mechanisms (descriptive, no pre-registration; pinch_end.json)

Definitions: the thumb carries no force in these grasps, so the pinch is index plus middle, both above 0.05 N. t_pinch_end is the last step with both above threshold. Mechanism is labelled descriptively from the 200 ms window.

- **Pinch never formed** (index and middle never both above 0.05 N in any step): 8 trials. Of these, 7 lost opposition (no loss in rank 3 draw 0). The grasp was index-dominated.
- **Pinch formed, then lost:** 8 trials.
  - Middle unloads first, no rack contact, pinch ends 30–90 ms before loss: 2 trials (rank 6, draws 0 and 1).
  - Rack contact during pinch end (8.8 N in window): 1 trial (rank 3 draw 1). Pinch ends 224 ms before loss, middle unloads first.
  - Pinch still intact through loss (persists to end of run): 4 trials (rank 11 draws 0 and 1, rank 2 draws 0 and 1). Loss is drift within the pinch, not pinch loss.
  - Loss before pinch end: 1 trial (rank 30 draw 0, loss 645 ms before the last pinch step).
- **Premise check.** The claim that the two-digit pinch is gone more than 200 ms before loss holds for one trial (rank 3 draw 1, 224 ms). It does not hold generally: 4 trials keep the pinch through loss, and 3 lose it within 90 ms or after.

Caveat: the 0.05 N threshold is descriptive. Pinch formation and end are sensitive to it.

## Correction to the pinch addendum above (supersedes it)

The earlier pinch pass (`pinch_end.json`) mislabelled the digit groups. In the bench, group 1 holds other hand and wrist geoms, group 2 is the thumb, group 3 the index and group 4 the middle. The earlier pass read group 1 as "thumb" (always zero) and never logged group 4. So:

- The "thumb carries no force" result and the "pinch never formed in 8 trials" result are artifacts. The thumb contacts the part in all 16 trials (summed normal force up to 65 N, a sum over contacts that has not been checked for penetration).
- Corrected pinch (thumb plus index or middle above 0.05 N) forms in all 16 trials.
- In 12 of 16 trials the pinch persists to the end of the run. Loss is then drift within an intact pinch, not pinch loss.
- Pinch-end before loss: 2 trials, both with the index unloading first and no rack contact, 30 and 77 ms before loss (rank 6, draws 0 and 1). One trial has rack contact in the window (rank 3 draw 1, 4.5 N), and its pinch ends 99 ms after loss.
- The bench poses (underhook frontier) are not library candidates. The nearest library open-joint pose is 1.4–2.1 rad away in joint norm for all 8 poses.

Committed corrected output: `pinch_end_corrected.json`. Descriptive only.

## H re-score with corrected contact groups (criteria unchanged from e7c3d7ba)

Per-trial values in `H_rescore.json`. The pinch axis u is the unit vector from the thumb (group 2) contact centroid to the centroid of the index and middle (groups 3 and 4) contacts present in the step. The angular-velocity test uses the window-averaged angular velocity over the 200 ms before loss.

Results over 15 losses (one trial, rank 3 draw 0, has no loss):
- (a) shelf contact ends within 200 ms before loss: 11 of 15. Two fail: rank 30 draw 1 (497 ms), rank 24 draw 1 (279 ms). Rank 2 (two trials) has no shelf contact in the 500 ms window, which fails the literal criterion.
- (b) CoM at or beyond the shelf front edge: 14 of 15. Rank 3 draw 1 fails (CoM 118 mm outboard).
- (c) angular velocity mainly about the pinch axis: evaluable in 14 of 15 (rank 11 draw 0 has no pinch pair in the window). 12 of those 14 pass (fraction ≥ 0.5).
- All three together: 8 of 15 losses.

H as pre-registered ("for each loss") is **not supported**: 8 of 15 losses meet all three criteria. Criterion (b) is weak, because the CoM is already 0.39–0.46 m past the edge for most losses, so it does not discriminate. Criterion (a) fails for the two longest contact-to-loss gaps.
