# Part3 (pillar cover, 0.459 kg): can the right hand alone carry it? Notes

Simulation only. Right hand only, friction, solver (impratio 50) and contact masks as in the released model.
Truth lives only in the bench and in evaluation. No markers on parts. Reserved seeds not used
(569, 611-615, 641-645, 701-759, 763). Scratch scripts: run scratch folder part3/ (not in the repo).

## 56.1 Registration (before any run)

**Step 1, static wrench bound (rack-free, part free, gravity as load).**

- Part: part3, mass 0.459 kg, COM from the model body (inertial of the drop model). Hand: the released
  Dex3 right hand of the bench (trial.xml), no tendon or equality coupling in the model (none found),
  finger joints actuated with actuatorfrcrange: thumb_0 +/-2.45 Nm, other finger joints +/-1.4 Nm.
- Contacts: MuJoCo collision of the hand against the part collision meshes with a 5 mm geometric
  margin (enumerate near contacts; a near contact has zero force unless it is in equilibrium). Contact
  friction is the model's contact friction (MuJoCo pair rule), unchanged. Torsional friction is dropped
  (a relaxation: upper bound).
- Friction cone: outer polygon, K = 16 facets, u_k . t <= mu fn (circumscribed; contains the true cone).
- Joint limits: |tau_contact_j| <= fmax_j for interior joints. A joint at its range stop (within 0.01
  rad) gets a one-sided limit (tau <= fmax at the lower stop, tau >= -fmax at the upper stop).
- Palm and wrist-body contacts: no joint torque constraint (the arm is ideal here; relaxation).
  This is reported separately (count of palm/wrist contacts per pose).
- Balance: contact forces sum to -m * 9.81 * (k * g_hat + 0.2 * delta), moment about the COM zero.
  g_hat: 64 Fibonacci directions in the part frame. delta: 0 and the 6 axes and 8 cube corners (unit),
  each with its own contact forces (relaxation). Output per pose and direction: k_max (LP maximum of k).
  Pose feasible for a direction if k_max >= 1.
- Pose set: random hand poses around the part (wrist position 0.10 to 0.22 m from COM, uniform
  orientation), fingers closed per digit until first contact; seeds 1001 to 1004. Target count at
  least 3000 poses with two or more part contacts; if fewer, report the count and the yield.
- Controls: C1, part1-83-66784-c80 (0.135 kg, short trim, held in the bench): k_max >= 1 in the
  part-frame gravity direction of its bench hold. Must PASS. C2, same grasp with friction 0.01 and
  all finger torque limits 0: k_max < 1 in every direction. Must FAIL (infeasible) or the bound is wrong.
- Pass criteria for the bound (step 1): none is a claim until the controls pass.

**Predictions (written before any run).**
- P1: C1 passes (k_max >= 1 in its hold direction). Confidence: medium.
- P2: C2 gives k_max < 1 in all directions. Confidence: high.
- P3: a fraction of the sampled part3 poses has k_max >= 1 in at least one direction, but few or none
  are feasible in all 64 directions with the 0.2 g margin. Confidence: low.
- P4: the wrench bound does NOT separate the near-centre drops (154 to 172 mm) from the holds of the
  earlier bench, because the drops came from state (pinned closing, pivot) and not from static
  capacity. If the bound says near-centre grips are feasible, the drop is not static. Confidence: low.

**Step 2, carry bench (honest start).** Not yet registered. Will be registered after step 1 numbers
pass the controls and the reviewer has checked the wrench code. Predicted rule: a grip counts only
if the part is set onto the hand or closed while a support carries it and the support is removed;
free hold 10 s; drop of the lowest mesh vertex under 5 mm; slip under 5 mm; rotation under 3 deg
relative to the pose taken before the support leaves. Robustness at +/-3 mm and +/-2 deg.

**Step 3 (access) and step 4 (verdict):** registered when reached.

## Measures and limits

- Hand, arm and reach: not part of step 1.
- Limits of step 1: sampled poses only; the arm is ideal for wrist and palm contacts; no
  finger-link weight; rigid contacts (no compliance); static only.

## 56.2 Results so far (2026-12-22; simulation only; append-only after the 56.1 commit)

- Controls, same LP code path (corrected LP, torsional friction included, 64 directions, 15 cases):
  C1 part1-83-66784-c80 (0.135 kg), closed at its library close target: k_min 31.96 over all 64
  directions (k capped at 50 in 48 directions); feasible at k = 1 in 64 of 64. PASS.
  C2 same grasp, friction 0.01 and finger torque limits 0: infeasible in 64 of 64 directions. PASS.
  Limit of C1: the closed target penetrates by 4 to 8 mm, so it is an over-closed state, not the
  settled hold. C2 is infeasible even at k = 0 (the 0.2 g case alone), so it does not test gravity
  alone.
- Earlier screen (first version of the LP, 2614 poses): VOID. It dropped torsional friction (a
  restriction, not a relaxation; found in review), used a 5 mm near-contact closure, and counted
  solver failures as infeasible. Stopped at about 1000 poses; no numbers from it are used.
- Corrected screen, seed 1001, first 600 of 2615 kept poses (40,000 raw draws): 9 pass the 32-direction
  screen; 8 pass the full test (all 64 gravity directions, each with the 0.2 g case in 15 directions,
  k_min at least 1): part3-1001-6922 (k_min 34.5, 94 mm mean contact distance from COM, palm contacts),
  -496 (5.0, 49 mm, two fingers), -3664 (3.4, 68 mm), -88 (3.3, 89 mm, palm), -8389 (1.8, 199 mm),
  -3739 (1.3, 231 mm), -6775 (1.3, 95 mm), -2129 (1.2, 246 mm). 10 LPs unresolved (solver status,
  not counted). 580 of 600 are infeasible at k = 0 in some direction (they cannot resist a 0.2 g push
  in that direction). Remaining 2015 poses not screened.
- Prediction check: P1 (C1 passes) holds; P2 (C2 infeasible) holds; P3 (few or none feasible in all
  directions) holds at 8 of 600 (1.3%). P4 is NOT tested: the bound passes grips at 49 to 89 mm, so
  near-centre grips are not excluded statically, but no carry result exists to compare with.
- Step 2 (carry bench, honest start): NOT VALID YET. The support plane does not engage (a probe shows
  the part passing through it; cause not found, suspected world geom setup). The nominal runs in
  carry_s1001_top.json are free falls and are not results. No carry verdict is made.
- Not done: steps 2 (valid), 3 (access, reach, clearances with the mesh) and 4 (verdict). The
  question (can the right hand alone carry part3) is therefore OPEN.
- Known limits of the bound: closure fixed at the sampled stop (no closure sweep); rolling friction
  absent (condim 4 in the model); finger link weight and hand self-contact omitted; palm and wrist
  contacts unconstrained; rigid contacts; static only.

## 56.3 Bench fix and validation, then step 2 registration (2026-12-22; simulation only)

- Support: a plate geom under the part does not work. Moved at runtime, its midphase BVH is stale
  (MuJoCo builds it at compile time), so the part falls through. The coordinator's probe confirmed this.
  Setting mjDSBL_MIDPHASE fixes it, but a plate collides with the hand where the hand lies below the
  part (rejected as hand_on_support for grip 3664). So the honest start uses a SUPPORT FORCE: an external
  force equal to the weight applied at the part centre of mass (no moment, no position constraint),
  present while the fingers close and removed before the 10 s hold. The part is not pinned.
  This is a declared deviation from the plate the coordinator asked for; the plate was tested and
  rejected for the reason above.
- Midphase flag: set in the carry bench only (mjDSBL_MIDPHASE, exact pair tests). Check in a scene that
  does not need the support: C1 free grasp in the same bench gives identical results with the flag
  and without it (slip 4.048 mm, rot 2.597 deg, drop 3.165 mm in both).
- Validation of the support-force bench:
  - C1 part1-83-66784-c80, closed to library target, support removed: HELD (slip 4.05 mm, rot 2.60 deg,
    drop 3.17 mm; z drift under support 0.11 mm over 0.5 s). PASS. Note: rot 2.60 deg is close to the 3 deg
    limit; the older bench gave 1.35 deg for the same grasp (difference unexplained, reported).
  - Planted failure, friction 0.01: DROPS (drop 485 m, z drift under support 151 mm). PASS.
  - Support fraction: the support is the applied weight, so "near 1" is by construction; the check that
    matters is the z drift under support (0.11 mm above). Support contacts after release: none exist
    (no support geom), so this criterion is met trivially.
- Step 2 registration (before the run): the 8 grips from the 600-pose screen, bench impratio 50,
  nominal hold 10 s after support removal, pass slip < 5 mm, rotation < 3 deg, drop of lowest mesh vertex
  < 5 mm. For each grip that holds nominally: 10 pose offsets drawn uniformly (seed 1101) within
  +/-3 mm translation and +/-2 deg rotation in the part frame, and 6 pushes of 0.2 g (each axis, both
  signs), applied for 0.2 s at t = 3 s after release. Every run reported.

## 56.4 Step 2 result, variant A (closed while support carries), and variant B registration (2026-12-22)

- Variant A (as 56.3, fingers from the open template to the sampled closed pose, support force at COM):
  0 of 8 nominal holds. Diagnosis (diag_step2.py): after closing, 0 part-hand contacts and the part is
  77 to 106 mm from the hand. The sampled open template already overlaps the part (about -0.9 mm), and
  closing pushes the free-floating part away. A force at the COM resists only vertical motion, so
  variant A does not test the grasp. Reported as a failure of this start, not of the grip.
- Variant B (set down onto the hand; registered before running): fingers start at the sampled
  contact pose q (no closing), the part is held at its pose by the support force for 0.5 s settle, then
  the support is removed. Same pass criteria and the same robustness and push cases as 56.3 for any grip
  that holds. Variant B is the primary step-2 test from here.

## 56.5 Cause of the step 2 failures and re-sampling (2026-12-22)

- Variant B (56.4) also failed: 0 holds; 3 of 8 grips rejected for penetration at the start, 5 dropped at
  release. Cause: the sampler stopped each finger at the 5 mm margin (contacts() enumerates within 5 mm),
  so the sampled grips were not touching the part. The bound also used those near contacts as if they
  could push. This is a sampler error. The 8 bound-passing grips from 56.2 are therefore NOT valid
  feasible claims (the infeasible claims from the bound remain valid).
- Re-sampling: sample2.py, same seed 1001 and 40,000 raw draws, but each finger stops at true contact
  (dist <= 0). Old poses2 file replaced for all later steps; the 56.2 numbers are withdrawn.

## 56.6 Screen of the touch-stop sample and step 2 amendment (2026-12-22)

- Screen (screen3.py, corrected LP, 32 directions at screen settings, full 64 directions and 15 cases for
  screen passes): all 2437 touch-stop poses from sample2.py (seed 1001, 40,000 raw draws).
  88 poses pass the full test (k_min at least 1 in all 64 gravity directions with the 0.2 g case).
  7 LPs unresolved (solver status; not counted as pass). 42 poses failed the screen with k between 0
  and 1 in some direction (closure-sweep candidates, not yet swept).
  Of the 88: 69 have mean contact distance under 190 mm; 20 have palm or wrist contacts; digit sets
  thumb-index-middle 63, index-middle 16, thumb-middle 5, thumb-index 4.
- Caveat on the bound: the contact set includes contacts up to 5 mm away (not touching at the sampled
  closure), so a pass is a relaxation result, not a feasibility proof. Infeasible results are valid.
- Amendment to step 2 (registered before running): the 56.3 protocol is applied to all 88 bound-passing
  grips (not 8), in VARIANT B (set down: fingers at the sampled pose, support force at the COM for 0.5 s,
  support removed). Variant A is not repeated. Pass criteria and the robustness and push cases as in 56.3.

## 56.7 Step 2 results on the 88 bound-passing grips, and the validation status (2026-12-22)

- Plate support (midphase disabled, the flag set in the bench): REJECTED by hand_on_support for the C1
  control itself (the hand lies under the part in the library grasp), so the plate cannot be validated
  as the coordinator's criterion asks (C1 held, planted failure drops, support fraction near 1). With
  midphase ON the plate is stale and the part is held with support fraction 0, so that run is not valid.
  Plate-based closure on the 88 grips: 62 rejected (hand under the part), 26 ran, 0 held.
- Support-force start (COM force, no plate), validated on C1 in 56.3 (held, slip 4.05 mm, rot 2.60 deg; planted
  friction 0.01 drops; midphase flag gives identical results with and without it):
  - Variant A (close from the open template with the support force): 0 of 8 nominal holds (56.4). The
    closing pushes the free part away (0 contacts after closing, part 77 to 106 mm from the hand).
  - Variant B (set down at the sampled contact pose, no squeeze): 0 of 88 nominal holds; 19 rejected for
    open-pose penetration (threshold -2 mm); the other 69 drop at release (no normal force before the
    support leaves; the grasp was never squeezed).
- Interpretation: no run gives a valid hold. The bench as built cannot start the honest carry for these
  grips: a COM force does not hold the part against the closing fingers, a plate collides with the hand
  under the part, and a set-down without squeeze has no grip force. This is a bench limit, not a finding
  that the hand cannot carry the part: the bound says these grips are feasible in all 64 directions, so
  the bound and the bench disagree and the disagreement is not resolved.
- Not run: the 10 pose offsets and 6 pushes (no grip held nominally); step 3 (access and withdrawal);
  step 4 (verdict); the screen of the 42 narrow fails (closure sweep).
- Status of the question: OPEN. No grip is shown to carry the part freely in the bench; the bound
  predicts 88 of 2437 touch-stop grips are statically feasible with the 0.2 g margin (relaxed, not
  validated, with unresolved LPs counted as not passing).

## 56.8 Variant C registration (2026-12-22; simulation only; written before the variant C validation runs)

Bench fixture, declared: a world-frame spring-damper on the part centre of mass replaces the rack
opening during the finger close. It is a bench device, never part of a trial. Spring stiffness kf = 2000 N/m
(sag at rest 2.2 mm, set so the fixture force at the start pose equals the weight; rest target = start pose
plus m g / kf), damping cf = 60 N s/m, translation only (no moment). The force is recorded every step.
Sequence per run:
1. Close the hand from the open template to the sampled pose q over 250 steps, then 100 steps at q
   (fixture on).
2. Hold targets: the LP (touching contacts only, see 3) at the worst gravity direction gives contact
   forces; the actuator torque needed a_j = -(hand reaction), scaled so that max_j |a_j| / peak_j = s, with
   s = 0.25, 0.50, 0.75 (peak 2.45 Nm thumb_0, 1.4 Nm others). Finger target = q + a/kp with kp = 10 (the
   bench's finger gain). Hold 0.5 s. Record the fixture load at the end of the hold (the highest load of the
   release start).
3. Release: the fixture force is ramped to zero over 0.5 s; reference pose taken at the start of the ramp.
   From then only the hand (no fixture) for 10 s.
Metrics as before: pass slip < 5 mm, rotation < 3 deg (vs the reference), drop of the lowest mesh vertex < 5 mm.

Controls and fixed reading (before runs):
- V1: C1 part1-83-66784-c80 closed to its library close target, no extra hold torque: must HOLD.
  V1b: same with friction 0.01 (planted failure): must DROP. V1c: same with fixture stiffness 2 x 2000 N/m: must HOLD.
  V2: one sampled grip with k_min < 1 (touching contacts): must DROP.
- Table of the 88 grips: k_min before (screen, all contacts within 5 mm), k_min with touching contacts (dist <= 0 at the
  end of closing), and the result at 50 % (nominal); 25 % and 75 % for those that fail at 50 %.
- Offsets (10, seed 1101, within +/-3 mm and +/-2 deg) and 6 pushes of 0.2 g only for grips that hold nominally.
- Reading, fixed now: (a) at least one grip holds nominally and in 8 of 10 offsets -> check access and withdrawal;
  (b) no grip with touching k_min >= 1.5 holds -> look for an error in the bound; (c) no grip reaches touching k_min >= 1
  -> evidence for a limit of this hand with this part (within the sampled grips, not a proof).
- Limits, stated now: the LP is for static equilibrium with the 0.2 g case; the hold targets are open-loop from the LP; the
  sampled set is one seed (1001); closure sweep (42 narrow fails) is after step 5.

## 56.9 Variant C validation result (2026-12-22; simulation only). The 88-grip run was NOT started.

- V1, C1 part1-83-66784-c80 closed to its library target, fixture kf = 2000 N/m, no extra hold torque:
  NOT HELD by the registered criterion. Slip 5.22 mm (limit 5), rotation 2.15 deg, drop -3.75 mm (the part
  rises). Diagnostic (diag5.py, same run): slip grows through the hold, 1.13 mm at 1 step, 1.81 at 0.5 s,
  2.27 at 2 s, 3.24 at 5 s, 5.22 at 10 s. It is creep over the hold, not a release transient.
  Earlier carry benches gave slip 4.05 mm for this grasp (56.3, different reference and no fixture).
- V1b, same with friction 0.01 (planted failure): DROPS (drop 469 m). PASS.
- V1c, fixture 2x stiffer (kf = 4000 N/m): NOT HELD, slip 5.39 mm. The fixture stiffness does not change the
  creep.
- Validation fails at V1. Per the fixed order ("validation first"), the 88-grip run, the LP-touching table, the
  offsets and the pushes are not run. The reviewer was not asked to review the variant C bench, because it is not
  yet used for numbers.
- No threshold was changed after the result. Next step: decide whether the pass criteria, the reference time or the
  C1 hold itself are the issue (the creep is the failure mode), with the coordinator, before any grip is run.

## 56.10 Amendment: two outputs of the screen (decided after the C1 control of 56.9 and before any of the 88 grips ran)

- Decision by the coordinator after the C1 control (V1: slip 5.22 mm, creep 0.4 mm/s, see 56.9). Not a change
  to any trial acceptance limit.
- RETAINED (screen output, used for the offsets, pushes and the table "holds"): after the 10 s hold the part is
  still in the hand (at least one part-hand contact at the end), slip < 20 mm, rotation < 10 deg, and the slip rate
  over the last 3 s is below 0.5 mm/s and not larger than the rate over the 3 s before it (slip recorded at 4, 7 and 10 s).
- QUALITY (reported beside RETAINED, never called "carry passed"): slip <= 5 mm and rotation <= 3 deg, drop of the
  lowest mesh vertex < 5 mm, as in 56.1.
- Reason given: about 0.4 mm/s creep is a known property of the simulated soft contact (FINDINGS Dec 22 11:15),
  and C1 is carried in real runs with it. The screen shall find whether any grip exists at all.
- Controls with the amendment: C1 RETAINED with kf 2000 and kf 4000 N/m (slip reported 5.22 and 5.39 mm, QUALITY
  fails as in 56.9; older bench 4.05 mm); friction 0.01 DROPS; a grip with k_min < 1 (touching contacts) DROPS.
- Unchanged: 25/50/75 % hold levels, touching-contact LP table, offsets (seed 1101) and pushes for RETAINED grips,
  closure sweep of the 42 narrow fails after the 88.

## 56.11 Control check under the amendment 56.10 (2026-12-22; simulation only). The 88 grips were NOT run.

- C1, kf 2000 N/m: slip 5.22 mm, rotation 2.15 deg, drop -3.75 mm, contacts at the end 7, slip rate 0.354 mm/s over
  4 to 7 s and 0.417 mm/s over 7 to 10 s. RETAINED: NO. Rate limit (< 0.5 mm/s) met, but the rule "not increasing"
  fails (0.417 > 0.354). QUALITY: NO (slip 5.22 > 5).
- C1, kf 4000 N/m: slip 5.39 mm, rotation 2.16 deg, contacts at the end 7, rate 0.335 then 0.399 mm/s. RETAINED: NO
  (same reason). QUALITY: NO.
- Friction 0.01: DROPS (drop 469 m, no contacts at the end). Drops as required.
- The grip with k_min < 1 check was not run (the control gate failed first).
- Slip values for the record: 5.22 and 5.39 mm (variant C, kf 2000 and 4000) next to 4.05 mm (56.3 bench).
- Reading: the registered control does not pass as written, and the amendment's wording excludes C1 on a rise of
  0.06 mm/s in the last 3 s. Whether that wording or the bench should change is a decision for the coordinator.
  Nothing was edited to make the control pass. The 88 grips, the touching-contact table, offsets and pushes wait.
  No reviewer was run since carry5.py has no new numbers yet.

## 56.12 Amendment 2: final screen rule (registered after the C1 control of 56.11, before any of the 88 grips ran)

- Reason for the change: the clause "rate not larger than the 3 s before" in 56.10 was set without a basis. A
  slowly rising creep rate is information, not a drop. The change was made after seeing the C1 control (no
  grip of the 88 had been seen). No further rule change after the first of the 88 has run.
- Level 1 (10 s hold, "passes the short screen"): slip < 20 mm, rotation < 10 deg, part still in the hand (at
  least one part-hand contact at the end), slip rate over the last 3 s (7 to 10 s) < 0.5 mm/s. The change in
  rate is reported, not judged.
- Level 2 (only for level-1 grips; 40 s hold, the real carry time): same slip and rotation limits at 40 s, part
  still in the hand at 40 s. Report slip, rotation and the summed finger effort (sum of the absolute finger
  actuator torques, in % of its value at the start of the hold) every 5 s. Only level 2 may be called
  "retained". Effort: the carry runs show effort falling to about 47 to 61 % after 25 to 40 s against fixed
  finger targets; late losses are examined against it, and it is not a gate.
- QUALITY (reported separately, never a gate for level 1 or 2): slip <= 5 mm, rotation <= 3 deg, drop < 5 mm.
- C1 also goes through level 2. Whatever comes out is recorded; it is not a gate.
- Order (fixed): (1) control: a grip with touching k_min < 1 must DROP at 50 % (if it does not, report before
  going on); (2) reviewer on carry5.py; (3) the 88 at 50 % with the touching-contact table (k_min before, k_min
  with touching contacts); (4) 25 % and 75 % for the failed ones; (5) level 2 for level-1 grips; (6) 10 offsets
  (seed 1101, within +/-3 mm and +/-2 deg) and 6 pushes of 0.2 g for the level-1 grips, reported at level 1;
  (7) closure sweep of the 42 narrow fails.
- Controls already fixed in 56.10 and 56.11 stay: friction 0.01 DROPS; C1 is reported at level 1 and level 2.

## 56.13 Control and review before the 88 grips (2026-12-22; simulation only). The 88 grips were NOT run.

- Level-1/level-2 controls under amendment 2 (validate6.py): C1 kf 2000: level 1 passes (slip 5.22 mm at 10 s,
  rotation 2.15 deg; QUALITY fails); level 2 at 40 s: slip 19.66 mm, rotation 9.08 deg, RETAINED (marginal on slip).
  C1 kf 4000: level 1 passes (5.39 mm); level 2 slip 19.81 mm, RETAINED (marginal). Friction 0.01: level 1 fails
  (drops). Effort (% of start) falls to about 81 % at 40 s for C1 (kf 2000) and 80 % (kf 4000).
- Control k_min < 1 (part3-1001-39753, touching k_min 0.0, at 50 %): fails level 1 and level 2 (DROPS). Passes, but
  the torque path was zero for this grip (see below), so it only tests the zero-torque case.
- Reviewer (carry5.py, reviewer agent) verdict: FIX FIRST. Blocking:
  1. hold torque is zero for 79 of 88 grips (touching k_min 0, the torque function returns zeros silently);
  2. the hold torque balances the LP solution for the worst gravity direction at load k_min, not the -z load of the
     run (grip 22608 loads the fixture to 9.6 N against a 4.5 N weight); this is the 56.8 definition, so a change needs
     an amendment, not only a code edit;
  3. the fixture has no rotational restraint and acts at the body origin, not the COM (15.6 mm offset); 61 of 88 grips
     had no part contact at the reference time and 29 had rotated more than 10 deg before it.
  Non-blocking: QUALITY omits the drop < 5 mm (in run2); actuator_force is not clipped by actuatorfrcrange (use
  qfrc_actuator); NaN LPs skipped in k_min (must be unresolved); friction override persists after run2.
- Decision: the 88 grips are NOT run. Fixing item 2 changes the registered torque definition (56.8) and item 3 changes
  the fixture (56.8), both before any grip result, so they need the coordinator's amendment (amendment 3) first.
  The non-blocking items are code fixes and are made with the amendment.

## 56.14 Amendment 3: fixture, closing without LP torques, reference, LP role (registered after the reviewer's blocking findings of 56.13; no grip of the 88 has been counted)

- Reasons (reviewer, 56.13): (i) hold torque zero for 79 of 88 grips (touching k_min 0; silent zero); (ii) hold torque
  balanced the worst-direction LP at load k_min, not the world -z load of the run; (iii) fixture had no rotational
  restraint and acted at the body origin, not the COM; 61 of 88 had no part contact at the reference time.
  Non-blocking: QUALITY omitted drop < 5 mm; actuator force not clipped by actuatorfrcrange; NaN LPs skipped; friction
  override persisted after run2.
- Fixture: 6 degrees of freedom at the part CoM, position and orientation held in the world (critically damped, stiff
  enough for < 0.5 mm and < 0.5 deg during closing). Reports force and moment. Release over 0.5 s, linear to zero.
  Declared as a bench device, never part of a trial.
- Closing without LP torques: from the opened hand (sampled pose, fingers opened by 0.15 rad against the closing
  direction), every finger joint closes with a constant closing torque of s = 25 / 50 / 75 % of its peak (2.45 Nm thumb_0,
  1.4 Nm others) in the library closing direction, until all joint speeds are < 0.02 rad/s for 0.2 s (limit 2 s). Then
  hold targets fixed = joint position + torque / kp with the bench's real gains (kp = 10, damping 0.12), torque clipped at
  actuatorfrcrange.
- Reference for slip and rotation: the pose at the START of the release (part still in the fixture). A grip with fewer
  than two fingers loaded, thumb included, at that time is "no closure" (its own class, not "dropped").
- LP: analysis only, on the contacts present at the start of the release: k_min for gravity in world -z of this pose, and
  the worst case over all directions. Bound and bench compared with these values.
- Fixes: QUALITY includes drop < 5 mm; NaN LPs count as unresolved (not skipped); friction override reset after each run.
- Controls, fixed now: C1 with its own library closure must pass level 1 (known slip 5.2 to 5.4 mm); friction 0.01 drops;
  C1 at s = 50 % closing for information only; one grip with only thumb contact is classed "no closure".
- Order (unchanged from amendment 2): reviewer on the changes; the 88 at 50 %; 25 / 75 % for the failures; level 2
  (40 s); offsets and pushes for level-1 passes; closure sweep of the 42 narrow fails. Rules of amendment 2 stay.
- Contingency, registered now: if fewer than 10 of the 88 reach closure at any s, sample new grips with this closing
  procedure (seed 1002, 2000 openings, full closing in the fixture, no LP prefilter), registered first (see below).
- Note: C1 at 40 s has slip 19.7 mm and rotation 9.1 deg in a motionless hand (56.13); consistent with the short trim carry runs.

## 56.15 Amendment 3 bench: fixture deviation and controls (2026-12-22; simulation only). The 88 grips were NOT run.

- Fixture (carry6.py): 6-DOF at the COM, world frame. Translation kf = 10000 N/m, critical damping 2 sqrt(kf m).
  Rotation kr = 5 Nm/rad, damping 2 sqrt(kr I). Release ramp linear to zero over 0.5 s (as registered).
- DEVIATION from amendment 3, reported not accepted: the rotational restraint must be < 0.5 deg during closing, and it
  is not met. At kr = 5 the part turns 1.1 deg during the closing of C1 (before the reference). kr = 10 or more is
  unstable in the explicit step (the part spins to tens of degrees or more, measured: 36 deg at kr = 10, 178 deg at
  kr = 20). Translation at kf = 10000 was 0.37 mm in a test (not the full closing). A fixture meeting 0.5 deg needs a
  different integration (implicit or substeps) or a different inertia scaling; that is a decision for the coordinator.
- Controls under amendment 3 (kr = 5, kf = 10000):
  - C1, own library closure, position closing (as amendment 3 item 6): level 1 PASSES (slip 5.36 mm, rotation 2.62 deg,
    7 contacts; QUALITY fails on slip). Level 2 at 40 s: slip 18.72 mm, rotation 8.99 deg, RETAINED. Effort 82 % of start
    at 40 s. At release start the LP (touching contacts): k_min 1.36 (worst direction), k in world -z 8.35.
  - C1, friction 0.01: fails level 1 (DROPS, drop 476 m, no contacts). Pass.
  - C1 at s = 50 % closing (information): not run (the control gate was checked first, and the fixture deviation above
    needs a decision before any further runs).
- The torque-closing path (amendment 3 item 2) and the no-closure class were not exercised yet, except that the loaded-digit
  count is implemented.
- Stop reason: a registered fixture requirement (rotation < 0.5 deg during closing) is not met, and the reviewer has not
  yet reviewed carry6.py. The 88 grips are not run.

## 56.16 Amendment 4: fixture accepted at kr = 5 N m/rad, moved-while-closing flag, full run order (2026-12-22; registered before the first counted grip)

- Fixture accepted by the coordinator: translation kf = 10000 N/m, rotation kr = 5 N m/rad, critical damping
  (see 56.15). The 0.5 deg closing requirement of amendment 3 is withdrawn: slip and rotation are counted from the
  pose at the start of the release, so closing motion is not in the grip metric. Closing motion is still reported.
- Moved-while-closing flag: per grip, the part's displacement (mm) and rotation (deg) from its pose before closing
  to the start of release. If it exceeds 2 mm or 3 deg, the grip is flagged "moved while closing". Still run and
  counted; listed separately in the table.
- Principles, stated by the coordinator: (1) nothing that favours a grip over the real hand; (2) rules fixed before
  the first counted grip, unchanged afterwards; (3) every deviation declared.
- Run order (fixed): (a) C1 at 50 % closing, information; (b) thumb-only control: one grip with only the thumb in
  contact must be "no closure"; (c) reviewer on carry6.py and fixes; (d) the 88 at 50 % with the touching-contact
  table; (e) 25 % and 75 % for the grips that fail at 50 %; (f) level 2 (40 s) for level-1 grips; (g) 10 offsets (seed
  1101) and 6 pushes of 0.2 g for level-1 grips; (h) closure sweep of the 42 narrow fails; (i) if fewer than 10 of the
  88 reach closure at any s, new grips per amendment 3 point 7 (seed 1002, 2000 openings, closing in the fixture,
  no LP prefilter), registered first.
- Declared deviations so far: the 6-DOF fixture is a bench device replacing the rack opening (not in any trial); its
  rotational stiffness is 5 N m/rad, not stiff enough to hold the part within 0.5 deg during closing (accepted, 56.15).

## 56.17 Amendment 5: fixes from the reviewer of carry6.py, before the first counted grip (2026-12-22)

Reviewer findings (verdict FIX FIRST, run on 24 grips and controls): (1) thumb_0 has no closing direction when its
closing from the open template is zero; the default +1 drove it to its stop (C1); (2) no_closure ignored the thumb
(3 of 5 "closures" in the sample were index and middle only), against "thumb included" in 56.14; (3) the opened hand
overlaps the part in 29 of 88 grips (up to 12.6 mm), which can favour a grip; (4) the moved-while-closing flag of
56.16 was not implemented; (5) the LP used the body-frame COM with world contacts; (6) rotational damping used Imax
on every axis; (7) the wrist gravity feedforward used the part mass, where Bench.step uses the hand mass.
Thumb_1 and thumb_2 move away from the part in some sampled contacts (reviewer, 18 of 42 and 15 of 42): this is not
fixed here; it is reported.

Changes, each declared:
- A. thumb_0: when its closing from the open template is below 0.02 rad, its closing direction is zero and it is held
  at its sampled angle (no torque, no opening). Otherwise unchanged (sign from the sampled angle). Principle (1): no
  arbitrary push to a stop.
- B. no_closure = fewer than two loaded digits, or thumb not loaded (56.14 "thumb included").
- C. Moved-while-closing: part COM displacement (mm) and rotation (deg) from the pose before closing to the start of
  release, flag if > 2 mm or > 3 deg (56.16). Still run and counted, listed separately.
- D. Start overlap: penetration at the opened pose; grips with penetration > 2 mm are flagged "start overlap", still
  run and counted, listed separately (not dropped; the 88 denominator stays).
- E. LP COM = world COM of the part at the release start (d.xipos).
- F. Rotational damping cr = 2 sqrt(kr * Imin) (critical for the smallest axis; more damping on the others).
- G. Wrist gravity feedforward in the servo = hand mass (as Bench.step), not part mass.
- Re-validation before the 88 (registered): C1 with its library closure must pass level 1 (position closing) and
  C1 torque closing at s = 50 % is information. Friction 0.01 drops. The thumb-only control is not built from the
  sample (the index keeps force with its joints fully open, 56.15/56.16 notes); the no_closure rule is checked as a
  logic test on the loaded set {1} and {2,3}. This is declared.
- Unchanged: fixture (kf 10000, kr 5), closing torque s x peak, hold targets q + tau/KP, reference at release start,
  level 1 at 10 s and level 2 at 40 s, QUALITY 5 mm and 3 deg (with drop < 5 mm), touching-contact LP table,
  the 25 / 75 % levels, offsets (seed 1101), pushes, closure sweep.

## 56.18 Results of the amendment 5 bench on the 88 grips, controls, offsets, pushes, worst-direction hold, closure sweep (2026-12-22; simulation only)

Controls (amendment 5 bench): C1 library closure (position closing): level 1 PASS (slip 5.41 mm, rot 2.57 deg), level 2
RETAINED (19.2 mm, 9.2 deg). C1 torque closing at 50 %: information, level 1 PASS (3.5 mm) but moved-while-closing
(5.9 mm, 6.7 deg); level 2 slip 8.1 mm. Friction 0.01: DROPS. Thumb-only control: NOT BUILT (the index keeps force with
its joints fully open, so the sampled pose cannot give a thumb-only grip); the no_closure rule is checked as a logic test only
(loaded {1} and {2} and {2,3} no_closure; {1,2}, {1,2,3} closure).

The 88 grips (all with full_min >= 1 at the screen; the 88 are the screen's pass set):
- At 50 %: 13 closures, 75 no closure. Level 1 pass 4 (part3-1001-18351, -33916, -6775, -88). Level 2 retained 3 (33916, 6775, 88);
  18351 is level 1 only. Moved while closing: 53 of 88. Start overlap > 2 mm: 14 of 88 (not counted among the 4 passes; see below).
- At 25 %: 12 closures, 72 no closure (of the 84 failing at 50 %). At 75 %: 10 closures, 74 no closure. No additional level-1 pass.
- Closures in total at some s: 19 (>= 10: no new sampling, amendment 3 point 7).
- Offsets (10, seed 1101) and pushes (6 of 0.2 g, 3 s after release, 0.2 s), level 1 screen:
  18351: offsets 3/10, pushes 6/6. 33916: 10/10, 6/6. 6775: 10/10, 6/6. 88: 9/10, 6/6.
- Retained three, grip stored AFTER closing (H_post, q_post in grips6d_retained.json):
  - joint torque, % of peak at 40 s (thumb_0, thumb_1, thumb_2, index_0, index_1, middle_0, middle_1):
    33916: 6, 26, 49, 13, 1, 34, 48. 6775: 5, 57, 52, 17, 45, 60, 47. 88: 2, 62, 52, 21, 20, 35, 23.
  - worst gravity direction (LP at post-closing state, touching contacts): 33916 k_min 0.00 (direction part-frame
    (0.06, -0.16, 0.98)); 6775 k_min 1.77 (direction (-0.27, 0.13, 0.95)); 88 k_min 0.39 (direction (0.29, 0.65, -0.70)).
    Bench hold in that direction (gravity 9.81 x direction, applied after the grip formed): all three FAIL level 2
    (33916 drops, 6775 slip 30.9 mm, 88 slip 17.1 mm). Hold in -z: retained (level 2).
  - Note on 6775: the touching LP says k_min 1.77 at the post-closing pose, yet the bench drops in its worst direction. A
    discrepancy between bound and bench. A likely cause (not yet tested): the bench fingers are position-controlled with
    kp = 10 (the bound assumes ideal force control), so the joints cannot supply the required torque without deflection.
- Closure sweep (LP only, touching contacts, closure f = 0.9, 1.0, 1.1, 1.2 along the sampled closure, k_min per f):
  45 narrow fails (the count is 45, not the 42 noted earlier); 19 reach touching k_min >= 1 at some f; max 34.5. Not run on the bench.
- Start overlap flagged (amendment 5 D): 14 of the 88 start with penetration > 2 mm. Among the 4 level-1 passes, none is flagged
  (start overlap 0 for 33916, 6775, 88; 18351 status: see grips88_s50.json).
- Moved while closing among the retained three: 33916 2.4 mm / 8.7 deg; 6775 1.5 mm / 8.6 deg; 88 1.6 mm / 14.7 deg (flagged, counted).
- NOT DONE: (a) full-robot kinematic check (arm-body >= 5 mm, reach of the grip in the source opening, hand/palm not inside the part,
  reachable carry posture) for the three retained grips: not started; this needs the full robot model and IK tools and is the next step.

Correction to 56.18: part3-1001-18351 has start overlap 5.6 mm (flagged by amendment 5 D, counted, listed separately).
Its 10 s level-1 pass is therefore a flagged pass. The other three level-1 passes (33916, 6775, 88) have no start overlap.
The grip set is the 88 screen passes (full_min >= 1); the closure sweep set is 45 narrow fails (0 < scr_min < 1, no full_min).

## 56.19 Reviewer pass on the 88-grip evaluation (2026-12-22): FIX FIRST; 56.18 claims corrected

Blocking:
1. Change A (thumb_0) is not implemented as written. For the 29 grips with a zero thumb_0 direction the thumb is limp during
   closing and then held where it drifted (q_post thumb_0 drift: 33916 0.05 rad, 6775 0.07 rad, 88 0.21 rad). A says both "held
   at its sampled angle" and "no torque". Sensitivity (reviewer, single runs, 40 s): with thumb_0 held at the sampled angle,
   33916 NOT retained (11.5 mm / 10.3 deg), 6775 retained (10.8 mm / 8.7 deg), 88 NOT retained (12.4 mm / 13.6 deg); all four
   still pass level 1. The "3 retained" result depends on this reading. Coordinator to decide and register; if "held" binds,
   the 29 grips and their offsets/pushes/worst-direction runs must be rerun.
2. The closure sweep (56.18, "19 reach touching k_min >= 1, max 34.5") is WITHDRAWN. sweep42.py extrapolates joint angles without
   joint-limit clipping and without contact physics: 11 of 19 successes are past a joint limit (0.16 to 0.34 rad); 18 of 19 have
   4 to 17 mm finger-part penetration. Not a valid sweep. Needs clipping plus penetration rejection, or closure in the fixture.

Non-blocking, to be stated:
3. Retained margins are close to the 10 deg limit (8.5, 9.9, 9.7 deg at 40 s) and rotation still rises (6775, 88 about 0.6 deg/5 s).
   QUALITY is false for all four level-1 passes at both levels (quality values are in grips88_s25_75.json / grips88_s50.json).
4. The worst-direction hold (grips6d.py) applied a part-frame direction as world gravity, after the part had turned 8.6 to 14.7 deg;
   error 2.5 to 4.6 deg. All three still fail level 2. The wrist feedforward still assumes -z. This is exploratory and not a
   registered test. 33916 has k_min 0 in 32 of 64 directions; its "worst direction" is the first of a tie. The 6775
   "discrepancy" is not a contradiction: the LP allows full torque and was evaluated while the fixture still carried load.
   6775 slips 30.9 mm and keeps 8 contacts (it does not "drop"). 88 fails on rotation (15.5 deg), not slip (17.1 mm).
5. 25 of 88 at 50 % hit the 2 s closing limit without settling (including 18351). Declared here.
6. Fixture motion: the four level-1 passes moved 0.7 to 2.4 mm and up to 14.7 deg during closing (flagged; 56.14 asked < 0.5 mm).
7. Change F text is wrong: Imin-based damping is critical only on the smallest axis and gives about 0.37 to 0.40 of critical on the
   others (less, not more). The code matches the formula.
8. Set definitions: the sweep set (45) is 0 < scr_min < 1 with no full_min; the 42 in 56.6 is unexplained. 12 further grips passed
   the screen with full_min < 1 and are in neither set.
9. Offsets: grips6c.py uses one random stream across grips, so the per-grip offset sets differ by grip.

Checked and correct: changes B, C, D, E, G; flags and no_closure recompute with 0 mismatches; level 1 / level 2 / rates recompute
from JSON (drop is not stored, so the drop clause cannot be rechecked); counts at 50/25/75 %; the 88 are the full_min >= 1 set;
the three -z runs reproduce exactly.

Not done: the access / kinematic check for the retained grips (a)-(c of the coordinator) except hold torque per joint at 40 s
(grips6d_retained.json) and worst-direction hold (exploratory, see 4). The kinematic check needs an IK and collision pipeline on
g1_body29_hand14.xml with scene.json placements (part3 at S25 to S30); not started.

## 56.20 Amendment 6 (coordinator decision, 2026-12-22): binding rules before the rerun

Decided by the coordinator after the reviewer pass (56.19). Principle: the bench must describe what the robot can do.

1. thumb_0 (binding reading): thumb_0 is actively held at its commanded angle with the robot hand gains (kp 10, damping 0.12),
   as every finger joint of the real controller. No limp joint. Change A of amendment 5 is replaced by this rule.
   Results under the earlier limp reading (56.18, 3 retained at 40 s) are KEPT AS DIAGNOSTIC ONLY and marked "not applicable".
2. Rerun ALL 88 grips at 50 % closing under amendment 6 (not only the 29 affected). Controls first: C1 library closure at
   level 1 and 40 s retained; friction 0.01 drops. 25 % and 75 % only for grips that close at 50 %.
3. Settling: after closing, settle until the mean joint speed is below 0.02 rad/s for 0.2 s, to a maximum of 5 s; a grip
   that does not settle in 5 s is reported "unsettled" and is not a level-1 pass.
4. Fixture motion: the rotation and slip of the part are measured in a frame attached to the hand at the start of release
   (so the fixture's own motion is not counted as slip). Moved-while-closing (> 2 mm or > 3 deg, 56.16) is still reported;
   a grip that moves more than 5 mm or 10 deg during closing is "invalid closing" and is not counted as a pass.
5. Start overlap: penetration at the opened pose above 1 mm makes the grip INVALID (listed, not counted as a pass). (56.17 D
   flagged above 2 mm; this tightens it.)
6. Order: (a) reach filter first with trimstack.motion.Pick at the pillar-cover slots (see 56.21), (b) controls, (c) 88 at 50 %
   under amendment 6, (d) 25 / 75 % for closures at 50 %, (e) offsets and pushes for level-1 passes, (f) reviewer before any
   number is called a result. The closure sweep stays withdrawn (56.19 item 2).

## 56.21 Reach filter with trimstack.motion.Pick at the pillar-cover slots (planner only, 2026-12-22): NOT VALID YET

- Run: the 88 samples as candidates (T_part_hand from poses2, open = C1 open template, close = sample q) at S25 to S30,
  Pick(ROOT, slot, T_world_part, [candidate], start=dock_qpos). Result: 0 of 88 accepted at every slot, all refused at
  "wrist IK" (out_pillar_slots.json in run-scratch/part3/reach/).
- Control (same Pick, part1 library grasp part1-83-66784-c80 at its own slot S15): accepted with the estimated pose
  est_dock3 (a 4x4 pose, run-scratch/grasprank/out/pick), REFUSED with the scene placement pose. So the placement pose is not the
  frame Pick expects, and the 0 of 88 above is NOT interpretable.
- The estimate differs from the scene placement for part1 at S15: orientation about 106 deg apart and position 2 cm / 5 mm
  off (placement quat 90 deg about x; estimate rotation not identity). No validated mapping from placement to estimate for part3
  exists in the accessible files (dest-dock notes say the rack-front estimate is not recorded).
- Required before any reach result: (a) a part3 estimate convention (coordinator decision), validated by a part3 control
  accepted at its own pillar slot; then (b) the reach filter over the 88 and a larger sample at S25 to S30.
- Hold bench (amendment 6 rerun of the 88): NOT STARTED. It waits for (a). The rerun is ordered by the coordinator after the
  reach filter.

## 56.22 Reach with the engine pose convention (2026-12-22; kinematic study, planner only)

Pose convention (coordinator, 56.21 follow-up): the part body pose after settling 1 s in the engine scene (scene_for, standard,
robot collisions off, part and rack kept; a part-on-rack settle, not a whole-robot contact sim; the body is named 'part').
Check on part 1 at S15: settled pos (0.2332, 0.6479, 0.9871) against the dock-3 estimate: 2.8 mm, 0.9 deg. Pick accepts
part1-83-66784-c80 with the settled pose. The convention holds for part 1 and is used for part 3 (no part-3 estimate needed).
Settled poses: settled_poses_p1.json, settled_poses_p3.json (run-scratch/part3/reach). Part-3 settled attitude at S25 to S30 is the same
for all slots (within 2 deg of identity; part frame gravity [0.013, -0.034, -0.999]).

Part-3 library ([run store]/libraries/part3.json, 6 grasps) through Pick at S25 to S30:
- -113- family (c80, c42, c120): refused at every slot at every pull, reason "wrist IK".
- -357- family (c80, c42, c120): planned at every slot for pull 0.02, 0.04, 0.06, 0.08 and the default (0.085 m, non-sling
  default). Refused at 0.10 and 0.12 m: "rack or self collision: torso_link, right ..." (for c42) and wrist IK (others).
  Stages planned (Pick path): settle, align (pre-pose), guarded approach, close, check grip, lift, withdraw (pull), hold.
  Largest pull in the grid that plans: 0.08 m; default 0.085 m; 0.10 m refused.
- Filter for now (approach + grasp + lift + 0.05 m pull): the -357- family passes at all six slots; the -113- family does not.

The 88 samples (wrapped as candidates with approach_m 0.08, T_part_hand, open and close; Pick does not use T_part_pregrasp)
through Pick at S25 to S30 at 0.05 m and default: 0 of 88 accepted at every slot, all refused at "wrist IK". So no grip of the 88
passes the reach filter. The hold bench results of the 88 are therefore NOT reach-qualified.

Design numbers (for the two-step withdraw question): part 3 length 0.494 m along the pull axis (x), width 0.244 m, thickness
0.071 m, mass 0.459 kg. The planned single pull is at most 0.085 m (default) and 0.08 m on the grid, i.e. about 17 % of the
part length. Supported length, the distance needed to clear the source opening, and the walk needed are NOT yet measured;
this is a design question for the coordinator. Gravity phases: settled pose at source (above), stays in slot attitude during
pull (translation only, no turn is planned).

## 56.23 Amendment 6 bench: controls and the 88 rerun (2026-12-22). NOT YET REVIEWED: not results until the reviewer pass

Bench changes that implement amendment 6 (scratch carry6.py, pre-change copy carry6_pre_a6.py):
- point 1: during torque closing an unmoved thumb_0 (closing direction zero) is held by PD at its sampled angle (kp 10,
  damping 0.12), and its post-closing hold target is the sampled angle. Before: zero torque, limp during closing, then held at
  the drifted angle.
- point 3: settle limit 5 s (was 2 s); a grip that is not settled is "not valid".
- point 4: invalid closing if the part moved more than 5 mm or 10 deg during closing (flag 'invalid_closing').
- point 5: invalid if start overlap > 1 mm ('start_overlap_invalid'). 'valid' = not invalid closing and not invalid overlap
  and settled; passes_short_screen requires valid.
- point 2: 25 % and 75 % only for grips that close at 50 %.
- Gravity in the part frame from the settled part-3 pose (S25 to S30 identical): 9.81 * [0.0129, -0.034, -0.9993].
- Hand-attached slip frame (point 4 of 56.20): the wrist servo fixes the hand in the world, so world slip equals hand slip.
  Fixture motion is measured and flagged (invalid above 5 mm / 10 deg); the stiff-fixture alternative is not used (kr >= 10
  unstable, 56.16).

Controls (amendment 6 bench):
- C1 library closure, position closing: level 1 PASS (5.41 mm, 2.57 deg), retained at 40 s (19.2 mm, 9.2 deg). Control PASSES.
- Friction 0.01: DROPS. Control PASSES.
- C1 torque closing at 50 % (information): moved 5.9 mm, 4.8 deg, so INVALID (closing motion > 5 mm). Not a pass.

The 88 at 50 % (gravity from the settled pose, amendment 6):
- 73 no closure, 15 closure. Of the 15: 8 valid, 21 grips invalid for closing motion (over all 88), 20 invalid for start
  overlap > 1 mm (over all 88), 1 unsettled.
- Level 1 pass (valid): part3-1001-33916 and part3-1001-6775. Level 2 retained: the same two.
- 25 % and 75 % for the 15 closures: 33916 passes level 1 at 25 % (valid) and fails at 75 %; 6775 fails at 25 % (not
  level 1) and at 75 %. Others: no level-1 pass at 25 % or 75 % (listed in grips88_a6_s25_75.json).
- Offsets (10, seed 1101) and pushes (6 of 0.2 g): 33916 at 50 %: 7/10 offsets, 6/6 pushes; 33916 at 25 %: 10/10, 6/6;
  6775 at 50 %: 10/10, 6/6.

Reach (56.22): none of the 88 passes the reach filter (approach + grasp + lift + 0.05 m pull). These bench results are
therefore NOT reach-qualified. The two level-1 grips, 33916 and 6775, are not reachable by Pick at any slot tested.

Files: grips88_a6_s50.json, grips88_a6_s25_75.json, grips6a6c.json (run-scratch/part3).

## 56.24 Reviewer pass on 56.23: FIX FIRST. The 88 results are not yet results.

Blocking:
1. The controls ran with part-frame -z, the 88 with the settled part-3 gravity (G_PART). For part 1 the settled slot attitude is
   about 106 deg from -z (settled_poses_p1.json, S15: [0.017, -0.963, 0.269]). C1 library closure, position closing:
   - part -z (as run): level 1 pass 5.41 mm / 2.57 deg; retained 19.2 mm / 9.18 deg.
   - nominal slot attitude [0,-1,0]: level 1 pass 12.9 mm / 4.27 deg; not retained 29.8 mm / 9.7 deg.
   - settled attitude (the rule used for the 88): level 1 FAIL 16.4 mm, rate 0.589 mm/s; not retained 40.1 mm / 13.2 deg.
   So the C1 control, which 56.20 point 2 requires to pass level 1 and be retained, does NOT pass under the gravity rule used for
   the 88. Under amendment 6 this is a control failure. Coordinator decision needed: a bench limit, or a real property of C1.
2. The gravity change from -z to the settled attitude is not registered before the rerun (it first appears in 56.23). It
   decides one grip: 33916 at 50 % is retained with G_PART (11.1 mm / 9.95 deg) and NOT retained with -z (11.5 mm / 10.30 deg).
   6775 is retained either way (7.6 / 8.7 deg). The settled attitude is physically more correct; it still needs registration and
   both values reported.
3. No passing control covers the torque-closing path used for all 88. The only torque-closing control (C1 at 50 %) is invalid
   (5.9 mm closing motion). Friction 0.01 through the torque path behaves correctly (33916 no closure; 6775 and C1 drop), but
   that is a negative control only. The gap is stated: no positive control exists for the torque path.

Non-blocking (to be declared):
4. 33916 margins: closing rotation 9.71 deg (limit 10), 40 s rotation 9.95 deg (limit 10), level-1 rate 0.46 mm/s (limit 0.5).
   Three small offsets (0.5 mm / 0.3 deg) stayed retained at 8.9 to 9.9 deg. At 25 % it passes level 1 but is NOT retained at 40 s
   (5.2 mm / 10.0 deg). QUALITY is not reported for level-1 passes.
5. The 25 / 75 % "fail" entries hide reasons: 6775 at 75 % is invalid for closing rotation (10.2 deg); 33916 at 75 % invalid
   (11.4 deg) and fails the metrics; grip 88 at 50 % meets the level-1 metrics and is excluded only by closing rotation (12.75 deg).
6. Thumb scope: the hold applies to the 29 grips with zero closing direction. In the other 59 the thumb is still torque-driven
   and can end up to 1.1 rad from the sampled angle. No level-1 pass is in the 59. The reading must be declared.
7. Settling criterion: 56.20 says mean joint speed; the code uses the maximum. Stricter, so no grip is favoured. Declare it.
8. Slip frame (56.23 point "hand-attached frame") is wrong as written: carry5.rel is already hand-relative and the hand is held by a
   finite servo, not fixed in the world. Point 4 is met in code; the text must be corrected.
9. Offsets use one random stream across grips (already in 56.19). Offsets and pushes are 10 s results only.

Checked and correct: the thumb indices and gains (kp 10, kd 0.12, b.qi / b.vi); the gating (valid gates level 1; level 2 needs level 1);
counts (88: 15 closures, 73 no closure; 8 of 15 valid; overall 21 invalid closing, 20 overlap invalid, 1 unsettled; level 1 and
retained 33916 and 6775; offsets 7, 10, 10; pushes 6/6 each).
Not checked by the reviewer: the LP values, the reach results (56.22), the 73 no-closure grips beyond flag recomputation.

Status: the 88 numbers in 56.23 are NOT results. Reach filter: 0 of 88 pass (56.22). Nothing is called a result until items 1 to 3
are decided and the controls rerun under the registered gravity rule.

## 56.25 Amendment 7 (coordinator decision, 2026-12-22): gravity rule and stop of the 88

1. Binding gravity: the settled slot attitude, for controls and candidates alike. Gravity in the part frame is R_settled^T (0,0,-g),
   from the settled part pose at the slot (settled_poses_p1.json, settled_poses_p3.json). The part-frame -z convention is retired.
2. C1 control under amendment 7: C1 library closure FAILS level 1 under the settled gravity (16.4 mm, rate 0.589 mm/s; not
   retained, 40.1 mm / 13.2 deg; 56.24). The bench is therefore NOT a validated absolute pass/fail test at present. The control is
   recorded as failed. No limit is loosened; C1 is not switched back to -z.
3. Withdrawn: the level-1 passes 33916 and 6775 (56.23) are NOT passes. Their numbers are kept with the reviewer note (56.24).
4. The 88 are stopped: 0 of 88 reachable (56.22). No rerun, no further offsets or pushes. Nothing from the 88 queue is run.
5. New order: (c) reach first; generate part-3 grasps from the CAD around what motion.Pick can reach at S25 to S30, starting from
   the -357- family (vary position along the part, approach angle, roll, finger closure); keep only grasps that plan approach,
   close, lift and a 0.05 m pull at three or more slots. No bench before that filter. No hand-picked winner in the code.
   (d) Hold question goes to the full engine: one short run with the best reachable -357- grasp at S25 through simgate.sh,
   seed 9201, extraction only, no transfer. Measured: slip and rotation in the wrist frame at close, lift, end of the 0.05 m pull
   and a 7 s hold; contacts; left arm contact must be 0. (e) Two-step withdraw: offline table over S25 to S30 with the collision
   model: pull distance at which the part leaves its last support, distance to clear the opening, pelvis walk-back needed beyond
   the 0.085 m arm pull. No controller.
Launch gate for any full-engine run: frozen copy only, through run-scratch/freeze_wt.sh COMMIT DIR.

## 56.26 Reach-first grasp generation (2026-12-22): step (c) partial

- Library generator (trimstack.grasps.generate, part3, seed 9201, 200 and 8000 samples, validate off): no closure survivors
  ("closure_survivors": 0, "screened": 0). Failed once; not pursued further.
- Variants of the -357- family (base part3-pinch-0-357-0-c80): translations dx in -0.10..+0.10 (step 0.05), dy and dz in
  -0.02..+0.02, roll about the hand x axis -20..+20 deg (step 10); 225 variants; filter = Pick accepts at pull 0.05 m (approach,
  close, lift, pull) at S25..S30 (vary357_out.json, run-scratch/part3/reach).
  - Accepted at 6 slots: 18 variants (incl. the base). Accepted at 3 to 5 slots: 15. Accepted at 0 slots: 192.
- Caveat: Pick plans the close to the candidate's close pose; it does not check that the closed hand touches the part. Contact of
  each variant is NOT verified. The 33 variants are kinematic passes only and must be checked for contact (bench or engine) before
  any use.
- Not done: (d) the full-engine run through simgate.sh (seed 9201) and (e) the two-step withdraw table (offline collision).

## 56.27 Kinematic contact check of the 18 six-slot variants, rule stated before computing (2026-12-22)

Rule: (1) grasps._screen closure from open to closed in six fractions: no palm, rack or open-hand contact; (2) thumb pad touches
the part and at least one finger pad touches it; (3) opposing normals, -(n_thumb . n_finger) >= 0.32 for each finger (the
_screen oblique test); (4) penetration of the CLOSED target: minimum part-contact distance in [-6 mm, -1 mm].
Frame: the bench places the part at b.T; the hand pose is b.T @ T_part_hand (found by testing the base library grasp; the
first attempt in the part frame gave "one-sided" for all, and is discarded).

Result (contact18.json, run-scratch/part3/reach):
- Base library grasp part3-pinch-0-357-0-c80 (variant 0,0,0,0): screen OK (thumb and one finger, quality 1.52), closed
  minimum distance -7.74 mm, so it FAILS rule (4).
- Other 17 variants: 12 one-sided, 5 open-contact. No survivor.
- Survivors under the stated rule: NONE. The penetration band excludes the library base grasp itself.
Consequence: no grip is queued for (d). The band was stated before computing and is not changed after seeing this. The
library grasp's own 7.7 mm closed penetration shows that the 1 to 6 mm band is inconsistent with the library closure; that is
for the coordinator to decide (a band change is an amendment, not a post hoc choice here).

Reserved-list check for seed 9201: not in 701-759, 763, 611-615, 641-645, 569, or 9601-9630 (development use only; allowed).
Not done: the score ranking (no survivors), (e) the two-step withdraw table, and (d).

## 56.28 Amendment 8 (coordinator decision, 2026-12-22): penetration band dropped; selection of the base grasp; (d) queued

1. The 1 to 6 mm penetration band (56.27, rule (4)) is DROPPED as a filter and is only reported. The band was the coordinator's
   number with no experimental basis; the library's own closure is at -7.7 mm. This is a change made AFTER seeing the result of
   56.27 and is therefore development only, with no claim.
2. The 17 other variants stay rejected (one-sided or open contact; independent of the band).
3. The base library grasp part3-pinch-0-357-0-c80 is the only candidate that passes reach at all six slots AND the closure
   screen (thumb plus at least one finger, opposing normals). It is selected by that rule, not by hand.
4. (d) queued: part3-pinch-0-357-0-c80 at S25, seed 9201, extraction only, no transfer, through simgate.sh, on a frozen copy
   made with run-scratch/freeze_wt.sh. Measures (fixed before launch): wrist-frame slip and rotation of the part at close, at lift, at
   the end of the 0.05 m pull, and over a 7 s hold; contacts; left-arm contact must be 0.
5. Seed 9201 is not in the reserved lists (701-759, 763, 611-615, 641-645, 569, 9601-9630).

## 56.29 (d) launch check (2026-12-22): NOT launched

- The engine (trimstack/engine.py run) has no extraction-only switch. The config keys read are backend, depth, profile, stock,
  slot, seed, turn, shelf_regrasp and related dev flags; no stop-after-extraction key exists. An "extraction only" trial would
  need an engine change, or a stop rule in the event loop, which is a code change on the engine path.
- The forced-candidate route (check_forced_candidate, force_candidate = candidate id) needs dev_diagnostic = 'amendment-3'.
  That marker is the amendment-3 diagnostic; using it for amendment 8 would mislabel the run. Not used.
- A forced run also needs a development store (not the archive or station store) with a part3 order at S25 and the part3
  library in the trial inputs. Not checked in this session.
- Status: (d) is BLOCKED on a decision: (a) an engine switch for extraction-only (code change, declared), or (b) a stop
  after the extraction check via the existing event loop, and (c) a declared marker for amendment 8 with the store named.
- Not done: the withdraw table (e) and the wider reach-first sampling (3) are not started in this report.

## 56.30 (d) registered before launch: part-3 -357- grasp at S25, full engine, extraction only (2026-12-22)

- Frozen copy: commit 3ad00ccecd9b94887e52b0d64e27e959be84840a (the version the left-pilot run uses; its worktree was clean).
  Frozen at [code copy] via run-scratch/freeze_wt.sh (the hard-link step was cut short by a timeout; the
  copy is complete and clean, only the disk saving is missing).
- Store: [run store] (new, mktemp). Not the archive, not the station store.
- Command (no transfer; the engine without --transfer stops in 'review' after pick, pull and hold, as all extraction runs):
  python -B -m trimstack.engine --id part3-S25-s9201-357 --slot S25 --seed 9201 --stock --solver stick --contact-log
  with TRIM_RUNS=[run store], TRIM_ROOT=[workcell] (read only), TRIM_MODELS=[station backup]/weights,
  TRIM_RELOOK=1 and TRIM_INDEX_CLEAR_DEV=0.005 (as the pilot; left-only variables omitted), MUJOCO_GL=egl, OMP/OPENBLAS threads 2.
  Not used: --inhand-wrist and calibration (not in the specified command; declared). No forced candidate: the engine selects the
  grasp by its own rule from the part-3 library (6 grasps; -113- refused by Pick at every slot).
- Launch through [run scratch]/simgate.sh (one simulation at a time).
- Measures (fixed before launch): wrist-frame slip and rotation of the part at close, at lift, at the end of the 0.05 m pull, and
  over a 7 s hold, read from the run folder's record; contacts from --contact-log; left-arm contact must be 0. If a measure is not
  recorded by the engine, it is reported as "not measured", not estimated.
- Seed 9201 is not in the reserved lists (701-759, 763, 611-615, 641-645, 569, 9601-9630); it was used in development.

## 56.31 Withdraw table (e), offline, S25 to S30 (2026-12-22)

Method (withdraw_table.py, run-scratch/part3/reach): the part at its settled slot pose (settled_poses_p3.json); robot collisions off;
rack geoms (source_cart, target_cart) and part only; slid along world -x (toward the robot) in 2.5 mm steps to 0.70 m.
Support = part contact with a rack geom whose normal has |z| > 0.7. Clear = no rack contact at that step.
No controller and no robot pose; this is the geometric withdraw distance only.

| slot | last support (m) | clear of opening (m) | walk-back beyond 0.085 m arm pull (m) | support margin after arm pull (m) |
|---|---|---|---|---|
| S25 | 0.358 | 0.360 | 0.275 | 0.273 |
| S26 | 0.358 | 0.360 | 0.275 | 0.273 |
| S27 | 0.358 | 0.360 | 0.275 | 0.273 |
| S28 | 0.358 | 0.360 | 0.275 | 0.273 |
| S29 | 0.358 | 0.360 | 0.275 | 0.273 |
| S30 | 0.358 | 0.360 | 0.275 | 0.273 |

Reading: after the 0.085 m arm pull the part still has 0.273 m of shelf support on the part's length (0.494 m long). The part
clears the opening after 0.360 m of travel, so the pelvis must walk back about 0.275 m beyond the arm pull with the part held.
The same numbers at all six slots: the rack geometry is identical per slot in the offset. For comparison, the short-trim
reverse walk was 0.33 m at -0.20 m/s with the part in hand (56.31 reference: Dec 14 note). The table is geometry only.
Source: withdraw_table.json (run-scratch/part3/reach).

## 56.32 Wider reach-first sampling around the -357- family, contact from the start; score written before ranking (2026-12-22)

Sampling (wide357.py, grid fixed before running): translations dx, dy, dz in -0.03..+0.03 step 0.01; roll -20..+20 step 5 deg;
pitch -10..+10 step 5 deg; closure amplitude f in {0.85, 1.0, 1.15} of the library close (open to close scaled). 9*9*9*9*5*3
= 0.2 M? (grid of 7 x 7 x 7 x 9 x 5 x 3 as coded). Filter 1: grasps._screen closure (contact from the start: thumb and a finger,
opposing normals, no palm, rack or open-hand contact). Filter 2: Pick accepts at 0.05 m pull at S25..S30.
Score (fixed before ranking), for screen survivors that plan at all six slots:
  S = screen quality (as _screen: 1.5 * mean opposing + 0.5 * fingers + 0.7 * clip(span/0.05) - std of closure fractions)
      - 10 * |grip-axis offset from the part COM, in the part frame, in metres|
      + 0.5 * (slots_ok - 6)   (reach margin; zero at six slots)
Rank by S, descending. Ties keep the grid order. No manual choice.
Correction to 56.32 (appended, same day): the grid is 7 x 7 x 7 x 9 x 5 x 3 = 77,175 combinations, as coded in wide357.py.
The grip-axis offset is the hand-origin offset T_part_hand[:3,3] minus the part COM (scene parts com_m), in the part frame.

## 56.33 (d) failed start (2026-12-22): no trial, start error; relaunch registered

- First launch (ID part3-S25-s9201-357) started at 23:54:33 via simgate and ended at 23:55:18 with rc=1 before any physics.
  Cause: trimstack/job.py revision() runs `git rev-parse HEAD` in the current directory; the launch was made outside a git tree.
  No trial folder was created with physics; the store [run store] was left empty. (The earlier report that the
  run was still queued was wrong: the start had happened.)
- Relaunch: from inside the frozen copy [code copy], with TRIM_REVISION=3ad00ccecd9b94887e52b0d64e27e959be84840a,
  new ID part3-S25-s9201-357-r1, same store, same command otherwise (--slot S25 --seed 9201 --stock --solver stick --contact-log).
- Pre-queue check without physics (done): imports of trimstack.engine and trimstack.job succeed; revision() returns the hash
  with TRIM_REVISION set; `-m trimstack.engine --help` parses; the options used are in the parser.
- Measures and rules are unchanged from 56.30.
Correction to 56.33: the store [run store] holds one empty folder, part3-S25-s9201-357 (created before the git error);
it is not a trial and it does not clash with the -r1 ID. No physics output exists for the failed ID.

## 56.34 (d) start failure 2 and preflight; relaunch r2 (2026-12-23)

- Start failure 1: ID part3-S25-s9201-357 (23:54), no physics, git rev-parse in a non-git directory (56.33). Folder kept, not a trial.
- Start failure 2: ID part3-S25-s9201-357-r1 (00:19), no physics: FileNotFoundError for libraries/part3.json in store
  [run store] (engine.py line 226-227). The store had no libraries directory. Folder kept, not a trial.
- Preflight (no physics), before r2:
  - Store reads by the engine before physics: STORE/libraries/<part>.json (engine.py 226; read, hash checks). Inventory reads
    TRIM_ROOT/scene.json (not the store). Weights come from TRIM_MODELS. Store folder for the run is created at launch.
  - Reference: store [run store] holds libraries/part3.json; a part-3 S25 run (ip-S25-s0-012) started and loaded the same file.
  - Copied to [run store]/libraries/part3.json. sha256 9c81dcd3eafaf643dc6973894cb5e5f4313905b91dda33948a98f535d62da1bf
    (same as the source [run store]/libraries/part3.json and the reference copy).
  - Engine's own checks passed: part_id part3; hand_hash(ROOT) matches; mesh sha matches parts/part3/visual.stl; 6 candidates
    including part3-pinch-0-357-0-c80, -357-0-c42, -357-0-c120; S25 holds part3; weights directory has 3 onnx files.
  - Selection: the engine selects by its own rule from these 6 candidates (no forced candidate; -113- refused by Pick at every
    slot). The library contains the -357- grasps, so a -357- grasp or another -357- is what the engine can pick, not a fallback.
- Relaunch r2 through simgate: ID part3-S25-s9201-357-r2, from [code copy] with TRIM_REVISION
  3ad00ccecd9b94887e52b0d64e27e959be84840a, same store, command `-m trimstack.engine --slot S25 --seed 9201 --stock --solver stick --contact-log`.
- Measures as in 56.30.

## 56.35 (d) RESULT, run part3-S25-s9201-357-r2 (2026-12-23 00:26 start; stopped at 6.1 s sim time)

- Engine selection (its own rule, exit.json): part3-pinch-0-357-0-c80 (the base library grasp); -113- refused (wrist IK).
- Stop: state review, phase 'Check extraction', reason "Far end still inside the source opening". The extraction is NOT complete:
  the rear of the part moved from 0.416 m to 0.501 m (85 mm); the opening needs about 0.36 m of travel (56.31).
- Engine audit: peak lift 1.74 mm; final pull 84.95 mm; final touch True; supported by rack True; solver warnings 0;
  right-only clean True; left-arm contact steps 0 (required 0: met); fixture hits none; rack-free hold 0 ms (no free hold).
  Contacts: right_hand_index_1_link, right_hand_thumb_2_link.
- Wrist-frame slip (part position minus wrist position, change within each stage, evaluation.npz; method declared here):
  close 0.35 mm; check grip 0.21 mm; lift 4.28 mm; withdraw (end of the 85 mm pull) 0.74 mm; hold for visual check 0.12 mm over
  0.42 s (the trial ended at 6.1 s; the 7 s hold was NOT reached). Approach and align show large wrist-relative changes (86 to 103 mm)
  because the hand moves there; they are not grip measures.
- Rotation of the part: NOT measured (the evaluation records hold only part and wrist positions). Reported as not measured.
- Result class: one trial, seed 9201, development only. The grip held the part through the 85 mm pull with no left contact, but the
  trial did not reach the 7 s hold and did not complete extraction. No pass or fail claim is made.
- Failed starts kept as folders, not trials: part3-S25-s9201-357 (rc 1, git) and part3-S25-s9201-357-r1 (rc 1, library file missing).

## 56.36 Corrected grip statics for c80 and the regrasp question (2026-12-23; analysis only, UNREVIEWED; no sim, no build)

- Contact friction, verified in MuJoCo at the r2 pull pose: thumb pad_thumb sliding 1.7, torsional 0.015 m (scene.xml). Index contact is
  on the unnamed collision mesh of right_hand_index_1_link (contype 144, no friction attribute): MuJoCo defaults, sliding 1.0, torsional
  0.005 m. The 56.35 and earlier calculations using 0.015 for both fingers were wrong for the index.
- Moment about the pinch of c80 after shelf support ends: W x |COM - contact centroid| = 4.50 N x 0.213 m = 0.957 N m, about the pinch
  line (both contacts lie on it, 36 mm apart along y, normals about +/-y; friction gives no lever arm).
- Squeeze limits at the r2 pull pose (joint anchor and axis method, cross-checked with a Jacobian): thumb about 22.5 N (thumb_1 limit 1.4 N m,
  0.062 N m per N); index about 5.1 N (index_0 limit 1.4 N m, 0.275 N m per N; the index lever arms look large and are NOT verified).
- Capacity at the joint limits: 0.015 x 0.881 x 22.5 + 0.005 x 0.971 x 5.1 = 0.32 N m, against 0.957 N m needed (ratio 0.33).
  Thumb alone would need 72 N. Verdict: c80 cannot hold the moment after support ends. Prediction (not tested): pivot about the pinch line.
- Library field max_payload_moment_Nm (1.49 for c80) is W x |COM - hand origin| (0.33 m). It is NOT a grip capacity and must not be used
  as a pass criterion. Earlier wide357 rows carry it as off_m (0.321 to 0.338 m, all 27 six-slot candidates at digits 2,3).
- Coordinator's plan (regrasp near COM, 3 to 4 strokes, then step back). Answers:
  (1) Prior work (grep of PART3_NOTES and FINDINGS for regrasp, re-grip, two-step, stroke): FINDINGS lines 58-65 (near-COM regrasp
      inconclusive, bench failed positive controls); 625-650 (part1 box-shelf model: withdrawn up to 40 mm stays put, at 50 mm drops
      78 mm and tilts 43 deg; the only reach window x -0.06 to -0.05 is 4-31 mm inside the rack front, fails clearance); 689-722
      (960 hand frames, 39,081 feasible on the surface, none passes the 10 mm rack clearance, best 9.5 mm; the two that pass have
      lambda = 0); 1215-1232 (gate 2: static bound closes end grasps, residual 0.42-0.80 N m); 1357 (pillar near-COM generator:
      0 of 160; open-hand 64, fixture 62, blocked approach 34); 2834-2835 (part3 second strokes refused for self-collision at S25/S28,
      stance change needed); 2847-2850 (part3 strokes reach 0.35 m shelf-supported; last ~0.20 m needs off-shelf grasp; no candidate
      reachable at current crouch); 2906-2913 (part2 S07 regrasp refused, shoulder within 8.7 mm of the part, 10 mm margin).
      The coordinator's sequence is therefore not new; it has been tried on part1 and part2 and is blocked at the regrasp.
  (2) Stability with hand off (COM over support): dev/pillar geometry gives the COM crossing the shelf front at 0.244 m pull (part 3,
      length 0.494 m, width 0.244, thickness 0.071, 0.459 kg). Support is lost at 0.358 m and clear at 0.360 m (withdraw table), so the
      COM is about 0.11 m outside the front when support ends, not at the front edge as assumed in the plan. Strokes of 85 mm: after 2
      strokes (0.17 m) the COM is 74 mm inside the front; a 3rd stroke (0.255 m) takes it beyond the front, so with the hand off the part
      tips. Stable hand-off stroke limit: about 0.24 m (2 strokes). Roll on the profile was not computed.
  (3) Grip sections between the near end and the COM: NOT computed in this pass. Known blockers: sites inside the rack front fail the
      10 mm wrist clearance (see (1)); sites near the COM are single-wall (about 3 mm span) on the part1 analysis.
  (4) Lever and squeeze for the last grip, best three grasps: NOT computed; no candidate in the existing library or the 27 six-slot
      candidates lies between the near end and the COM. The statics for a grip 30 mm from the COM is 4.50 N x 0.030 m = 0.135 N m, which
      the joint-limit capacity above (0.32 N m for the end grasp, same finger limits) would cover if the squeeze is possible there; this is
      a bound, not a grasp.
  (5) Strokes and time: 2 hand-off strokes are stable; a third is not (see (2)). Time not estimated.
  (6) Insertion reverse: not analysed.
- Coordinator decision (2026-12-23): end grips ruled out; approved run stays unused; the c80 bench adaptation is not built.
- Result class: analysis only, UNREVIEWED. No simulation was run in this section.

## 56.37 Re-grip window at 0.20 to 0.23 m pull: stance evidence, bound, and filter status (2026-12-23; analysis only, UNREVIEWED; no sim, no build)

Filter table: NOT RUN. No sampling was executed in this section. Reason: the existing planner has no free-stance reach mode. The
evidence below (1) says the sites were checked from the fixed S25 dock, and the free-stance sampler (pelvis -0.35 to -0.75 m, lateral
+/-0.15 m, yaw +/-20 deg) would have to be built before any count exists. So no claim of "nothing survives" is made.

(1) Stance in the earlier refusals (quoted; the entries do not restate the stance in full):
- FINDINGS.md ([code copy]), line 2829: "Part3 grasp generator ... 26 candidates at 0.21-0.35 m pulls; 0 reachable by the right
  arm from the S25 dock." Explicit: fixed S25 dock stance.
- FINDINGS.md line 2830: the bench pass 1/25 is "conditional on finding a reachable stance".
- FINDINGS.md line 2835: "Part3 second strokes are refused for self-collision at S25/S28, so a stance change between strokes is
  needed. A stance search is running." Implicit: the refusal was at the fixed stance; the entry gives no stance numbers, so this is an
  inference from the stance-change conclusion, not a quoted fixed stance.
- FINDINGS.md line 1357 and the pillar near-COM entry (dev/pillar fb514667): "0 of 160 generation attempts survived" (open-hand 64,
  fixture 62, blocked approach 34). The stance is NOT stated in that entry. Unknown; not assumed fixed.
- FINDINGS.md line 2913 (part 2 S07 regrasp, shoulder within 8.7 mm): stance used was the planted stance of that run; the
  "Part3 is parked until a crouch/torso posture search is done" line (2913) says the part3 search was not done.

(2) Bound for the window (not a filter result). Lever 40 to 60 mm (COM at the front edge at about 0.24 m pull, grip 40 to 60 mm in
front of the rack). Moment = 4.503 N x L = 0.18 to 0.27 N m. Capacity at joint limits for the 56.36 end grip geometry: 0.32 N m (thumb
torsional 0.015 m, index 0.005 m, normals about +/-y). Need/capacity 0.56 to 0.84. This is a bound for an end-grip-like contact pattern
only. A site with two opposite walls, or a hook, has different normals and must be computed on its own normals; no such site was
evaluated.

(3) Table of samples, survivals and best three: not produced (see the filter status above).

(4) First 0.20 m with 85 mm strokes, end grip c80 then re-grip (kinematic reasoning, not simulated):
- Stroke 1 (85 mm, end grip): support still holds (support ends at 0.358 m); stable with hand off to about 0.24 m (56.36).
- Stroke 2 (85 mm, 0.17 m total): stable, COM about 74 mm inside the front edge; per the 56.36 analysis the second stroke is the one
  refused for self-collision at S25 (FINDINGS 2835, fixed stance).
- A third short stroke to 0.20 m needs a re-grip near the end.
- Can the end grip sit on the same part site again after the robot steps back 85 mm? The site is the same on the part (c80 pinch
  at part x -0.22), but the part's leading end has moved 85 mm out, so the hand must reach 85 mm further out. The 85 mm step back
  is the stroke that makes this reach possible. Geometrically it is not a re-use of the rack clearance margin (the hand is farther out).
  Whether the reach and self-collision are allowed was not checked, because the reach at S25 from the dock is the blocker in (1).

Documented limit status: NOT a finding yet. The window is open by bound (0.56 to 0.84 of capacity for an end-like pattern) and the
reach/self-collision of the second stroke is the blocker. The filter table is the next deliverable and needs a free-stance reach mode.

Scripts: validation/december/extract_p23/scripts/part3_squeeze_limits.py (joint-limit squeeze at a recorded run pose; env TRIM_RUN, TRIM_ROOT).

## 56.38 Free-stance re-grip filter: validation, stroke check, and the sampled count at 0.20, 0.22, 0.23 m (S25) (2026-12-23; analysis only, UNREVIEWED; no sim, no build, no engine change)

Tool: scripts/part3_regrip_stance.py (filters R, C, K, M), scripts/part3_regrip_sample.py (sampler), scripts/part3_stroke_check.py.
Same damped least-squares IK as trimstack.motion._Arm._solve_once (step rule, 60 iterations, tolerance 0.18 mm and 2 mrad), with waist yaw
as a free variable; joint margin 0.03 rad; waist yaw within +/-0.9 rad. Stance grid as requested: pelvis x -0.35 to -0.75 (0.05 steps),
lateral +/-0.15 (0.05), yaw 0, +/-10, +/-20 deg: 315 stances. Collision: MuJoCo contacts and geom distances on scene.xml (robot, rack,
neighbour parts). Friction: MuJoCo effective contact friction (contact.friction). Joint limits: actuatorfrcrange (thumb_0 2.45 N m,
other finger joints 1.4 N m). Moment: linear program for the largest lambda such that lambda x (part weight at COM) is balanced by
the contact wrenches (friction diamond, torsion disc, normal force <= 150 N, finger joint torques within actuator limits).
lambda >= 1 passes; available moment = lambda x needed moment (needed = |(COM - grip centre) x W|).

Validation (reference and planted cases):
- V1, c80 at S25, pull 0, dock stance (-0.347, 1.071, 0): IK converged (reach); closure at f = 0.32 with thumb and index, opposing
  normals, 5 contacts; lambda = 0.336 (analytic: 0.32 N m capacity against 0.957 N m, ratio 0.33). Reproduces the 56.36 statics.
- V1 rule check: the wrist surface is 4.6 mm outside the mouth plane (x = 0), not 10 mm. The engine ran this grasp, so the engine's
  wrist rule and this check disagree. The 10 mm rule is applied as written here and c80 at pull 0 fails it. This needs resolving
  before any count is compared with the engine.
- V2, planted: wrist target moved 40 mm into the rack at the same stance: rack penetration -26 mm, refused (wrist contact at f = 0).
- Shift control at pull 0.22: c80 moved 40 mm inward along the part axis (dx = 0.04 m), same orientation: the wrist yaw link touches
  the part at f = 0 (fingers still open), closure refused. Shifts of 0.08, 0.12, 0.16 m refused the same way. The wrist sits over the
  part's top face, where the slot leaves about 9 mm of lift room (FINDINGS: slot lift room 8.7 mm). So the front-approach family cannot
  place a pinch inward of the leading end.

Stroke check, c80 end grip, free stance (315 stances; from scripts/part3_stroke_check.py):

| pull (m) | reach | closure | clearance and collision | lambda (min to max over closing stances) | lambda >= 1 |
|---|---|---|---|---|---|
| 0.00 | 82 | 82 | 0 (wrist 4.6 mm, rule 10 mm) | 0.321 to 0.336 | 0 |
| 0.085 | 144 | 144 | 144 | 0.322 to 0.336 | 0 |
| 0.17 | 203 | 203 | 203 | 0.321 to 0.336 | 0 |

Reading: the end grip is reachable and clear at 0.085 and 0.17 m with free stance (144 and 203 of 315 stances), so the same site can be
gripped again after a stroke geometrically. Its moment limit (lambda 0.32 to 0.34) does not change with pull, so it cannot hold the
part after support ends (0.358 m), at any stance.

Re-grip sample, S25, pulls 0.20, 0.22, 0.23 m. Proposals: 1500 aimed hands (approach from the robot side along +x, tilt up to about
30 deg, roll uniform, wrist 0.09 to 0.18 m from the site, site on the part surface with x in [-0.13, -0.01]) plus 500 fully random
orientations, per pull; seeds 31, 32, 33. Stage A screens each hand at three stances (-0.40, -0.50, -0.60; y 1.071; yaw 0); the full
315-stance grid was run only for hands passing stage A to the moment filter, and no hand did, so the full grid was not needed.

| pull (m) | hands | reach (any of 3 stances) | closure (TI, TIM, IM) | clearance and collision | lambda >= 1 |
|---|---|---|---|---|---|
| 0.20 | 2000 | 872 | 1 | 0 | 0 |
| 0.22 | 2000 | 862 | 0 | 0 | 0 |
| 0.23 | 2000 | 860 | 1 | 0 | 0 |

The one closure at 0.20 m (grip centre 14.6 mm in front of the mouth) fails the 10 mm front rule (8 mm) and penetrates the rack (-8.6 mm,
36 contacts). The closure at 0.23 m fails the same way (the record was not kept in the 0.23 m run; count only).

Best three with lever, needed and available moment, clearance: none (no hand passed the moment filter). Other five slots: not run, since
S25 has no survivor.

Documented limit (for this sampled family, not the full space): with the hand off, no re-grip sampled at 0.20, 0.22 or 0.23 m passes
reach, closure, the 10 mm wrist rule, rack and neighbour collision, and the moment limit together. The shift control (56.38, shift)
shows why: a pinch inward of the leading end puts the wrist over the part's top face at f = 0. The random and aimed proposals do not
reach a two-wall or hook pinch with the wrist off the part; a targeted proposal is needed before a count claim covers the full space.
This is NOT yet a finding about the hand alone: a proposal set designed for two-wall and hook grips (fingers on opposite faces, wrist
clear of the top face) was not run.

Answers to the plan: (2) stability, (3) sections and grips: see the table and the limit above; (4) the first 0.20 m with end-grip strokes
of 85 mm: the second stroke (0.17 m) is reachable and clear under free stance (203 of 315 stances), but the end grip's moment limit
(0.336) blocks any hold after support ends, and the re-grip that would take over has no survivor. So the sequence is blocked at the
re-grip. Insertion (6): not analysed.

Raw sampler output (JSON, per hand): outside the repo, under the run scratch folder (part3/grip). Not committed.


## 56.39 Targeted re-grip families, closed-posture LP, corrected counts (S25, pulls 0.20, 0.22, 0.23 m)

Status: UNREVIEWED offline analysis, with one independent review (Opus) whose blocking finding is fixed below. Several review findings remain
open and are listed. No simulation, no build, no engine change. Scripts: part3_regrip_stance.py (shared filter, changed as noted),
part3_regrip_targeted.py (new). Raw per-hand JSON is under the run scratch folder (part3/grip), not committed.

Supersedes 56.38 on one point. 56.38 concluded that no re-grip survives at 0.20 to 0.23 m. The proposals there did not include two-wall or
thickness pinches, so that conclusion was too strong. The targeted families below are the first to cover them, and they give one or two
marginal candidates at 0.20 and 0.22 m. None of them is shown to hold a grip.

### The 10 mm rule: source and status
- The engine does not measure it. Its "front clearance" (engine.py line 524, `min_clearance = min(..., -rear)`) is the part's rear position,
  not a wrist-to-mouth distance. The 4.6 mm wrist position of c80 at pull 0 was therefore not a violation of an engine rule.
- It is a project screen rule from the gate-2 kinematic analysis: "every right-wrist collision geom must be at least 10 mm outside the mouth
  plane at pregrasp, open grasp, closed grasp and transit" (FINDINGS line 1270; the 10 mm open-hand front limit also appears at line 130).
  The 5 mm limit at line 130 is hand-to-part; the hand-to-rack margin used here is the project 5 mm limit.
- Applied in this filter to the wrist geoms only (fingers may enter the mouth). Both margins are recorded per hand. The c80 control fails the
  10 mm wrist rule at pull 0 (4.6 mm), so pull 0 is not its valid control. The control used is c80 at pull 0.085 (passes both).

### Bugs fixed in this pass
1. LP ran in the open-finger posture. `stage_a` called `rack_and_neighbour_clearance(q)`, which resets the model to the open posture, before
   `moment_lambda`. Fixed: `closed_q()` rebuilds the closed qpos from the closure fraction; clearance and LP both run in that posture.
2. Rack distance was capped at 5 mm (`mj_geomDistance` distmax 0.005). Now distmax 0.05. Control: 48.6 mm (was 5 mm).
3. Open-pose overlap accepted (found by review). `closure()` returned "ok" at f = 0 for hands whose open fingers already touched the part
   (up to 4 mm, PEN_MAX). It now refuses any part contact in the open posture. The earlier counts (10, 36, 22 with lambda >= 1) came mostly
   from such hands and are withdrawn.
4. Level labels in the first table were shifted by one. Current: 0 no IK; 1 reach, no closure; 2 closes, fails clearance; 3 closes, clears
   the 10 mm wrist rule and 5 mm rack rule, and has an LP value.

### Positive control (after all fixes)
c80 placed by its own contact points at pull 0.085 (wrist 3.9 mm, 1.8 deg from the library pose): closes at f = 0.32, rack distance 48.6 mm,
lambda 0.336. Matches the 56.36 statics (0.32 to 0.34).

### Counts (fixed code, 150 sites per pull, seeds 51, 52, 53; families W = opposing walls, T = opposing faces across the thickness; 5 tilts x
3 rolls per pair)

| pull (m) | hands | no IK (0) | reach, no closure (1) | closes, fails clearance (2) | closes, clears, LP (3) | lambda >= 1 | lambda >= 0.5 | max lambda | min wrist front (mm) | min rack (mm) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.20 | 4380 | 428 | 3938 | 0 | 14 | 1 | 4 | 1.42 | 14.8 | 5.3 |
| 0.22 | 4155 | 437 | 3715 | 0 | 3 | 1 | 2 | 1.07 | 23.0 | 5.4 |
| 0.23 | 4080 | 497 | 3579 | 0 | 4 | 0 | 0 | 0.50 | 33.0 | 30.6 |

The lambda >= 1 hands at 0.20 m (1.42) and 0.22 m (1.07) are not validated. The best 0.20 m hand was reported by review to drop to about 0.94
on rebuild. The LP is an approximation (see open findings), so these are candidates for re-check, not survivors.

### Open findings from the review (not fixed in this pass)
- The LP uses a diamond inside the elliptic friction cone used by MuJoCo, so it is an inner approximation. It can under-state lambda. Six
  recorded lambda < 1 hands reach >= 1 with a full friction disc. Therefore lambda < 1 is NOT a valid exclusion, and the exclusion sentence
  that 56.39 earlier drafted is withdrawn.
- The 150 N cap is active in several records and contacts are taken at first touch only.
- "Reach, no closure" mostly means the open hand collides on placement (open-to-close stroke and aperture not set from the pair distance).
  The coverage counts therefore say little about whether the W and T families can grip.
- TIM is identical to TI: `CLOSE` holds the middle joints at their open values, so the middle finger never moves. IM moves only the index, and
  the code accepts thumb plus index as IM. No three-finger grip was tested.
- Pair search does not check that a partner pair spans material (pairs facing across a cavity pass); partner choice is by vertex index.
- The pinch axis is not aligned with the pair axis (align_vectors weights both equally; median about 6 deg, max about 35 deg).
- Recorded lambdas do not reproduce exactly on a rebuild (45 of 151 match to 1e-6 on MuJoCo 3.14.0); the record does not yet carry the
  MuJoCo version or script hash. Callers other than the targeted script (part3_regrip_sample.py, stroke check and the 56.38 table) still use
  the IK posture for the LP; for c80 this gives 0.335 against 0.326.
- The hook family and grips from below the part are not built.

### What is needed before any claim, positive or negative
- Fix the open findings above (aperture from pair distance, TIM/IM with the middle finger moving, pair spanning material, pinch-axis weight),
  record the MuJoCo version and script hash, and rerun.
- Replace the LP's diamond with an exact elliptic-cone check or a verified outer bound, and report both bounds.
- Calibrate the per-digit squeeze at the closed posture (lever arms verified). The 5.1 N index figure of 56.37 is unverified.
- Check arm and wrist reaction and the transit from open to closed.

### Answer to the plan, with this pass
- (1) The 10 mm rule: project screen rule (FINDINGS 1270), not measured by the engine; applied to wrist geoms only; not the cause of any count.
- (2) Targeted proposals at 0.20, 0.22, 0.23 m: W and T families built with the open-pose and closure fixes; hook and from-below not built.
- (3) Ranking by lambda: done. Top values are 1.42, 1.07, 0.50, and not validated.
- (4) No physical-limit statement is written. The LP is not a bound, so no limit claim is supported. The alternative (keep the far end
  supported by the source rack until the near end rests on a surface the robot may use) is not built, and the allowed rack surfaces are not
  identified here.

Raw output: per-hand JSON under the run scratch folder (part3/grip/tg3_020.json, tg3_022.json, tg3_023.json), logs alongside. Not committed.

## 56.40 Exact-cone bounds, reproducibility, middle finger, families H and B (S25, pulls 0.20, 0.22, 0.23 m)

Status: UNREVIEWED offline analysis; one Opus review run on the earlier version (56.39) found the open-posture bug, fixed in 56.39; a
second review of this version is recorded at the end of this section. No simulation, no build, no engine change. Files: part3_regrip_stance.py
and part3_regrip_targeted.py (v2). Raw JSON and logs are under the run scratch folder (part3/grip/v2), not committed.

### Reproducibility of the 56.39 records (the "45 of 151" question)
- The runtime interpreter (the [code copy] environment) has MuJoCo 4.0.1 (not 3.14.0 as the review assumed). Only this
  interpreter was used here.
- Rebuilding the 56.39 level-3 records with the current code: at 0.22 m, 3 of 73 reproduce exactly (lambda to 1e-6). The other 70 are now
  refused at the open posture: the fingers already touch the part. The closure reasons for these 70 are "contact in open posture" for all
  three patterns (checked on the stored stance). The mismatch is therefore the open-posture refusal (the closure fix of 56.39), not
  nondeterminism. The 3 that remain reproduce on rebuild.
- Determinism: the same sweep (25 sites, seed 62) run twice gives 420 of 420 identical records.
- Records now carry the MuJoCo version, Python version, the SHA-256 (first 16 hex) of both scripts, the seed and the pull.
- The "45 of 151" figure from the review is therefore not reproduced here, and its interpreter is not known to this run. Unverified.

### Changes in this version
1. Middle finger moves in TIM and IM (finger_target used the open value for middle joints). A pattern now closes only when every digit
   of the pattern touches (IM requires index and middle; it no longer accepts thumb plus index).
2. Friction: the diamond is replaced by a 16-edge polygon. "outer" (circumscribed, factor 1) contains the Coulomb disc and gives an upper
   bound of the cone; "inner" (inscribed, factor cos(pi/16) = 0.981) gives a lower bound. Torsion is exact in both. Control: c80 lambda
   0.3381 outer, 0.3378 inner (previously 0.336 with the diamond).
3. Pairs: random partners (seeded), not the first two by vertex index. Spanning test: the outward normals at both ends point away from the
   other end, so the segment lies in material. Pinch pairs (W, T, B) are limited to 0.030 to 0.045 m, the c80 closed pad separation (about
   36 mm). Hook pairs (H) are 0.020 to 0.068 m. The earlier 0.020 to 0.068 envelope gave pinch pairs that c80 cannot close onto.
4. Family H (hook): index and middle on downward-facing surfaces (outward normal z < -0.6), pair roughly horizontal, approach from below,
   pattern IM. Family B (from below): thumb on an upward-facing surface (z > 0.6) and index on a downward-facing one, approach from below,
   pattern TI. Gravity is carried by contact normals in the LP, so no friction is needed for the weight; friction still limits the moment.
5. Finding that is not fixed: "no two-finger contact" for pinch pairs. For W and T, nearly every hand that reaches the placement closes
   onto only one digit (the closing path does not bring the second pad onto the opposite wall). This is a closure-path limit of c80 at
   these placements, not a finding about the part.

### Controls (final code)
- Positive: c80 at pull 0.085 (wrist from its own contacts): level 3, closes at f = 0.32, lambda outer 0.3381, inner 0.3378, rack 48.8 mm,
  wrist front 91.3 mm. Passes.
- Planted fault: the same pose with the wrist moved 40 mm inward: level 1 (no closure), refused. Passes.
- There is no positive control for H or B, because no known hook or from-below grip for this part exists in the library. This gap is stated.

### Counts (150 sites per pull; seeds 61, 62, 63)

| pull (m) | hands | no IK (0) | reach, no closure (1) | closes, fails clearance (2) | closes, clears, LP (3) | outer lambda >= 1 | inner lambda >= 1 | max outer | max inner |
|---|---|---|---|---|---|---|---|---|---|
| 0.20 | 3075 | 1591 | 1478 | 0 | 6 | 2 | 2 | 4.38 | 4.15 |
| 0.22 | 2910 | 1448 | 1452 | 0 | 10 | 1 | 1 | 2.64 | 2.39 |
| 0.23 | 2835 | 1309 | 1523 | 0 | 3 | 0 | 0 | 0.81 | 0.79 |

By family (level counts): W has no closing hand at any pull (about 1200 per pull reach without closure; 40 to 50 no IK). H has about 1100 to 1300
per pull with no IK at any of the three stances, so the hook placement is not reachable from the dock stance. B has 120 to 165 per pull with no
IK and at most one reaching closure. T supplies all the level-3 hands (6, 10, 3). All candidates with outer lambda >= 1 are T-family hands.

### What this supports and what it does not
- Exclusion (outer bound): at 0.23 m every sampled level-3 hand has outer lambda below 1 (max 0.81). That excludes those sampled grips only.
  It does not exclude the family, because only 3 hands closed at 0.23 m and the W and H families were never evaluated.
- Not a capacity: the 0.20 and 0.22 m hands with lambda 1 or more (4.38, 2.64) rely on the squeeze being uncapped. The LP still allows
  zero-moment squeeze along joint centres (56.39), which the actuators do not bound. Inner and outer bounds agree, so the polygon is not the
  cause. A calibrated per-digit cap at the closed posture is still needed before any hold claim.
- No physical-limit statement is written. Coverage failures (W closure, H and B IK) are the reason; they are not a limit on the part.

### Still open
- W closure path (one digit touches), H placement IK, B closure. Each needs a different hand model or path, not a larger sample.
- Calibrated squeeze cap (per digit, verified lever arms at the closed posture).
- Wrist and arm reaction and open-to-closed transit, as in 56.39.

### Second review (final version)
Reviewer result: see the SubagentHandback for this run. Any blocking finding is applied before the commit.

Raw output: part3/grip/v2/v3_020.json, v3_022.json, v3_023.json (with the version block), det_a/det_b (determinism), and the logs.
Stray files: two debugging JSON files, rb_022.json and rb2_022.json, were written into the protected workcell folder at 02:27 by a rebuild
script with a relative path. They are the only files I wrote there. They are not deleted (no rm); the coordinator should remove them.

## 56.41 Coupled friction cone, families H/B/E/N, sampled counts, and the pillar-cover table (S25)

Status: UNREVIEWED offline analysis. Two Opus reviews were run (on 56.39 and on this version); the second found no blocking bug in the level
counts but listed limits, stated below. No simulation, no build, no engine change. Scripts: part3_regrip_stance.py and
part3_regrip_targeted.py (this version). The guard that refuses output paths inside TRIM_ROOT was added after the final sweeps; the
guard does not change any computed value (the 0.20 and 0.22 m reruns reproduced the earlier counts exactly). Script hashes in the
records are the pre-guard ones (stance d3ce75d6..., targeted cc18be94...); the guard changes only targeted.py.

### What changed
1. Friction: the cone is now the coupled MuJoCo elliptic cone for condim 4: a . (u/mu, v/mu, tau/mu_t) <= N for 400 directions on the
   unit sphere (outer: factor 1, a superset; inner: factor 0.9877, which the reviewer confirmed inside the cone). The earlier tangential
   and torsion limits were independent, which made the inner value not a lower bound (56.40 finding). Control with the final cone:
   lambda outer 0.3106, inner 0.3058 (56.40 quoted 0.338; that value is withdrawn).
2. Normal force: the 150 N cap is removed (outer bound, NMAX 1e4). The largest normal force in every closing hand here is 10.6 to 18.8 N,
   so the cap did not bind in the reported hands.
3. Middle finger: extended open (joint 0) for TIM and IM; closes to 1.40/1.60 as before. Closure is still all-digit.
4. Placement: pinch axis takes priority in the wrist rotation (weights 1000:1). Equal weights were run as a check at 0.20 m (below).
5. Families: W, T (pinch 0.030-0.045 m); B (from below, thumb up, index down; pinch aperture); N (near centre of mass: W/T-type pinch with
   sites in band x in [-0.04, 0.03] m world); E (edge: thumb against index/middle, pair 0.060-0.090 m, TIM); H (hook: index and middle on
   downward faces, pair 0.060-0.090 m, IM). Pair normals must lie along the pair axis (|n.a| >= 0.8) for W, T, B, N and E.
6. Reproducibility: records carry MuJoCo version, Python version, script hashes, seed, pull, and the LP settings. The 0.20 and 0.22 m
   sweeps were rerun with the final code and reproduced the counts above exactly.

### Counts (120 sites per band; seeds 61 (0.20 m), 62 (0.22 m), 63 (0.23 m))

| pull (m) | hands | no IK | no closure | closes, fails clearance | closes, clears (level 3) | best outer lambda (family) | best inner | max N in best |
|---|---|---|---|---|---|---|---|---|
| 0.20 | 4020 | 2359 | 1661 | 0 | 0 | none closes | none | none |
| 0.22 | 4485 | 2181 | 2286 | 13 | 5 | 0.774 (W), 0.683 (T) | 0.764 (W) | 14.5 N |
| 0.23 | 3765 | 1781 | 1983 | 0 | 1 | 0.817 (T) | 0.804 (T) | 10.6 N |

By family (no IK / no closure / level 3):
- W: 0.20 m 38/67/0; 0.22 m 16/224/2; 0.23 m 10/80/0.
- T: 0.20 m 30/90/0; 0.22 m 0/162/3; 0.23 m 0/104/1.
- N (near COM): no closing hand at 0.20, 0.22 or 0.23 m (for example 0.22 m: 853 no IK, 872 no closure).
- E (edge, 60-90 mm): no closing hand at any pull (0.22 m: 314 no IK, 1021 no closure).
- H (hook): no IK for any hand at any pull (915 at 0.22 m).
- B (from below): no closing hand (0.22 m: 83 no IK, 7 no closure).
- Equal-weight check at 0.20 m (ALIGN_W=1): levels [1677, 2342, 0, 1]; T best outer 0.209.

Margins (outer bound, first-touch contact set):
- Best closing hand at 0.22 m: W, outer 0.774 (short of 1 by 0.23).
- Best closing hand at 0.23 m: T, outer 0.817 (short by 0.18).
- Robustness: the reviewer found that the 0.23 m hand reaches 0.86 with finer closure and 1 at about 5.5 mm penetration; the 0.22 m hands stay
  below 1 with finer steps. So "below 1" is valid only for the first-touch contact set. No exclusion claim is made from these numbers.

### Pillar cover (part 3), pull window 0.20-0.23 m (rack still supports; support ends at 0.358 m)

| item | value | source |
|---|---|---|
| support distance (rack still carries) | 0.358 m of pull; the window is 0.20-0.23 m | 56.36, 56.39 |
| weight | 4.50 N; COM about 0.24 m from the front at pull 0.244 m | 56.36 |
| needed moment about the grip | about 0.96 N m (c80 centre) | 56.36 |
| needed finger force | about 34 N per finger (coordinator, from the same statics) | coordinator |
| best sampled moment capacity (lambda x needed moment, first touch) | about 0.74 N m (W, 0.22 m); about 0.78 N m (T, 0.23 m) | this section |
| margin (lambda - 1) | -0.23 (W, 0.22 m); -0.18 (T, 0.23 m); first-touch only | this section |
| closing hands with max N | 10.6 to 14.6 N per hand (sampled), against about 34 N per finger needed | this section |
| c80 end grip (control) | lambda 0.31 outer, 0.31 inner, at 0.085 m | this section |

Reading: the sampled hands do not reach the needed moment or force. The best margins are below the needed level on the first-touch set,
and deeper closure may change that. This is not a limit claim.

### Recommendation (one next step)
Calibrate closure depth and the per-digit squeeze for the five closing hands at 0.22 m and the one at 0.23 m: finer closure steps (about 100
instead of 25, so no digit jumps past the 4 mm penetration limit), and a squeeze bound from verified joint-axis lever arms at each closed
posture. Only that result decides whether the W and T candidates reach lambda 1. The families N, E, H and B need placement work before any
count means anything (see open items).

### Open items (from both reviews; none fixed here)
- Closure steps too coarse for the middle finger (6.4 mm per step against a 4 mm limit): affects TIM and IM.
- B approach: the pinch axis and the upward approach are nearly parallel, so the wrist is always above the grip; B never approaches from below.
- H: placed with the thumb-index axis and grip centre, not the index-middle pair; all H hands have no IK.
- E: the thumb-index gap is 43 mm fully open; the 60-90 mm pairs cannot close by construction.
- Level 1 hands at 0.22 m: all refused for open-posture contact (median overlap 23-26 mm); the closure reason is not stored per record.
- N band is fixed in world x and misses the COM at 0.20 m (COM at +0.045 m); N accepts pair axes that are not along y or z.
- Seam vertices (normals from the 175 convex pieces) and interior material along the pair segment are not checked.
- LP failure returns lambda 0.0 with a stale maximum normal; no record has lambda 0, but it should return NaN.
- Self-collision of the arm with the torso is not checked (can only over-count level 3).
- The control prints rack distance but does not assert; the planted fault (c80 at pull 0, wrist 6.1 mm outside) is refused at level 2 only
  by the wrist rule as far as the printed fields show.

### Stray files
rb_022.json and rb2_022.json (02:27) are debugging output of an earlier rebuild script that used a relative output path after the stance import
had changed directory to TRIM_ROOT. No script reads them (the only pattern reads of that folder in the frozen code are unrelated). Both repo
sweep scripts now refuse output paths inside TRIM_ROOT (tested: refused, no file written). The coordinator moves the two files out.
Outputs: the run scratch folder, part3/grip/v4 (final_020.json, final_022.json, v4_023.json, v4eq_020.json and logs).

## 56.42 Closing depth, joint-limit squeeze, and tilt feasibility (S25, the six closing hands of 56.41)

Status: UNREVIEWED offline calculation, with one Opus review of the scripts (findings below are applied or stated). No simulation, no build,
no engine change. Scripts: part3_regrip_stance.py (moment_lambda takes optional per-group caps), part3_regrip_depth.py (new),
part3_tilt_geometry.py (new). Raw output in the run scratch folder (part3/grip/v4: depth_v5.json, tilt_022.json).

### Method
- Each closing hand of 56.41 is rebuilt (same placement and stance; same part pose for its pull), first touch found with 100 closure steps,
  then the closure is stepped in 0.01 fractions while the deepest part penetration stays within the limit.
- Two overlap limits are reported: 4 mm (PEN_MAX, the limit set for this work) and 2.6 mm (the library skin error quoted in the PEN_MAX comment).
- Lambda is the coupled-cone outer value at each step. Moment = |(COM - ctr) x W| about the mean contact point of that step, so the needed
  moment is the moment this grip must hold (W times its own lever). Capacity = lambda x needed moment. Lambda >= 1 is the criterion, since
  lambda is a load multiplier and a grip with lambda >= 1 holds the whole load at its own lever.
- Joint-limit cap (renamed from "calibrated"): S_g is the largest total normal force of digit group g that its joint torque limits allow
  (normal-only LP, MuJoCo Jacobians at that closed posture, limits from the scene). This is a bound from the model's actuators, not a measured
  squeeze. The cap is slack for every hand here: lambda with the caps equals lambda without the caps at every step checked (the largest normal
  force is 13.7 to 14.6 N, against caps of 17.6 to 31 N). The cap path is live: it reduces lambda when set to 0.5 times S.
- The cap values of the earlier LP_CAP option (22.5, 5.1, 5.1 N) are not calibrated; with them lambda falls to 0.24 to 0.41. They are not used.

### Table (lambda, needed moment, capacity, margin; outer bound, uncapped = joint-limit capped)

| hand (pull, site, family, pattern) | needed moment (N m) | limit 2.6 mm: f, overlap, lambda, capacity | margin (lambda - 1) | limit 4 mm: f, overlap, lambda, capacity | margin (4 mm) |
|---|---|---|---|---|---|
| 0.22, 4276, T, TI (stance -0.40) | 0.621 | 0.54, 2.47 mm, 0.423, 0.263 | -0.577 | 0.78, 3.90 mm, 0.945, 0.587 | -0.055 |
| 0.22, 4276, T, TI (stance -0.50) | 0.620 | 0.54, 2.55 mm, 0.441, 0.273 | -0.559 | 0.78, 3.98 mm, 0.949, 0.588 | -0.051 |
| 0.22, 4276, T, TI (third tilt) | 0.615 | none within 2.6 mm (first touch at 3.28 mm, 0.683) | -0.317 at 3.28 mm | 0.52, 3.28 mm, 0.683, 0.420 | -0.317 |
| 0.22, 3484, W, TI (stance -0.40) | 0.334 | 0.28, 1.20 mm, 0.774, 0.259 | -0.226 | 0.67, 3.83 mm, 1.081, 0.361 | +0.081 (jump, see below) |
| 0.22, 3484, W, TI (stance -0.50) | 0.331 | 0.37, 1.83 mm, 0.752, 0.249 | -0.248 | 0.62, 3.52 mm, 1.111, 0.368 | +0.111 (jump, see below) |
| 0.23, 4320, T, TIM | 0.542 | 0.48, 2.12 mm, 0.817, 0.443 | -0.183 | 0.48, 2.12 mm, 0.817, 0.443 | -0.183 |

Best at 2.6 mm: lambda 0.817 (T, TIM, 0.23 m). Best at 4 mm: 1.111 (W, 0.22 m). Nothing reaches 1 within the 2.6 mm limit.

Why the 4 mm values are not evidence: the lambda jump of the W hands (0.77 to 1.08, and 0.74 to 1.11) happens at one closure step, where a
second thumb contact appears with an overlap of 0.03 to 0.07 mm, while another contact is already 3.0 to 3.9 mm deep. For the T hands the
best 4 mm values (0.945, 0.949) occur at the last allowed step, one or two steps after the first touch. Such values depend on the
closure step size and on which contacts appear at which overlap; they do not hold a grip. A lambda >= 1 claim must always state the overlap at
which it holds; at 2.6 mm and below, none reaches 1.

### Tilt feasibility (part3_tilt_geometry.py, pull 0.22)
- Pivot: the mouth plane (x = 0) at the part's bottom face. Rigid rotation, collision queried against everything but the part.
- At 0 degrees the part rests on the source shelf (source_row5_shelf).
- Rear-down (the far end sinks): the part penetrates its own support shelf at about 0.1 degrees (about -0.25 mm, reviewer). Blocked at once.
- Nose-down: first contact with the shelf source_row4_shelf between 3.75 and 4.0 degrees. Vertical shifts of -40 to +10 mm (1 mm steps)
  do not free the pose at 4.5 degrees or more (reviewer). So the tilt in this geometry is about 0 to 3.75 degrees, nose-down only.
- Needed moment against tilt (model of the coordinator, moment proportional to cos theta; 0.957 N m at 0 degrees):
  0 deg 0.957; 10 deg 0.942; 20 deg 0.899; 30 deg 0.829; 40 deg 0.733; 50 deg 0.615; 60 deg 0.479.
- At the feasible limit (3.75 degrees) the needed moment is 0.955 N m, so the tilt changes nothing. The 40-degree idea (needed about 0.74 N m)
  is NOT feasible in this geometry. Its premise (a free sinking far end) is blocked by the part's own shelf. A different pivot (the true support
  edge of the cover) or the arm limits were not modelled and would have to be checked before any tilt claim.

### Reviewer findings, status
- The 4 mm lambda values depend on closure steps (stated above; the 2.6 mm column is the reportable one).
- The tilt blocking test in the first version counted the own shelf at 0 degrees as a block and reported 2.0 degrees; fixed (support is the
  0-degree geometry), and the rear-sense block is now stated from the reviewer's check (0.1 degrees, own shelf).
- "calibrated" renamed to "joint-limit cap" everywhere in the new script.
- Provenance: the sweep files record the targeted script hash before the output-path guard. The guard is the only change after those
  sweeps, and the 0.20 and 0.22 m reruns reproduced the counts exactly.
- Not done: floor clearance and robot-contact reporting in the tilt script (its docstring says so; not implemented). Arm and wrist reaction,
  interior material along pair segments, and seam vertices remain open.

### Answer to the coordinator's two items
1. Closing depth and joint-limit squeeze: done as above. No closing hand reaches lambda 1 within 2.6 mm of overlap. Best 0.82 (T, TIM, 0.23 m).
   Within the 4 mm limit two W hands at 0.22 m reach 1.08 and 1.11, but only through single-step jumps at 3.5 to 3.8 mm overlap, which this
   test does not establish as a grip.
2. Tilt: about 40 degrees is not possible in this geometry; the feasible tilt is about 0 to 3.75 degrees nose-down, which leaves the needed
   moment at 0.955 N m. No physical-limit statement is made.

## 56.43 Per-finger closing versus common closing, same wrists (offline, unreviewed beyond one review round)

Script: scripts/part3_regrip_closing.py (sample, halfstep, limit_sample modes). Overlap limit 2.6 mm. Pairs W, T, N only (B, E, H not used).
Each sample: a pair, a placement (roll, tilt), IK at the placed wrist (t=0), then up to six pre-drawn wrist jitters (+-3 mm, +-3 deg).
Both methods are tried on every wrist of the sample:
- common: all digits move on one fraction f (closure, 100 steps);
- per-finger: each digit closes alone in 0.01 steps and stops at its own first contact (torque-limit analogue).
A success needs closure (every digit of the pattern touching, overlap <= 2.6 mm) and clearance (wrist front >= 10 mm, rack >= 5 mm, no rack or
neighbour contact). Revision 1 accepted a per-finger hand with a digit that never touched; fixed in revision 2 (counts below are from revision 2 data,
with the fix applied to the stored records by the same rule).

Counts (1000 samples per pull, seeds 21, 22, 23; orig = placed wrist only; retry = any of the 7 wrists):

| Pull | IK | Pattern | common orig / retry | per-finger orig / retry |
|---|---|---|---|---|
| 0.22 | 793 | TI  | 0 / 5 | 0 / 5 |
| 0.22 | 793 | TIM | 0 / 0 | 0 / 2 |
| 0.26 | 547 | TI  | 0 / 5 | 0 / 5 |
| 0.26 | 547 | TIM | 0 / 0 | 0 / 0 |
| 0.30 | 617 | TI  | 0 / 7 | 0 / 8 |
| 0.30 | 617 | TIM | 0 / 0 | 0 / 0 |

Before the fix the per-finger TIM retry counts were 5, 5, 7; after it they are 2, 0, 0. Common closure is unchanged (it already requires every digit).
Family: at 0.22 m the closings are W or T; at 0.26 and 0.30 m the pairs are all N (near-COM band).
Most attempts (about 99.8%) are refused as "contact in open posture" for both methods at the placed pose; the wrist link is often the deepest body.
So the per-finger closing does not fix the open-pose overlap, and retries (wrist moves of a few mm and degrees) are what produce the closings.

Lambda >= 1 with clearance (outer bound, coupled cone), all closings at 2.6 mm:
- 0.22 m: W TIM (site 3936, per-finger, t=2) 2.49; T TI (site 4275, common, t=2) 1.09; T TIM (site 4275, per-finger, t=2) 1.16; T TIM (site 4275, per-finger, t=5) 1.02.
- 0.30 m: N TI (site 3976, common, t=6) 1.06.
- 0.26 m: none.

Half-step check (closing steps 0.005 from the stop posture, continuing while the overlap stays <= 2.6 mm; "run" = steps with lambda >= 1 and clear):
- 3936 W TIM: 3 steps, lambda >= 2.49 throughout; finger-body travel 1.76 mm (middle) at most. Max overlap reached 2.25 mm.
- 4275 T TI common: 12 steps, lambda >= 1.08; travel 0.58 mm (thumb), 0.42 mm (index) on fixed body points.
- 4275 T TIM per-finger t=2: 2 steps; travel 0.99 mm (middle), 0.05 (thumb), 0.04 (index).
- 4275 T TIM per-finger t=5: 3 steps; travel 1.98 mm (middle), 0.11 (thumb), 0.08 (index).
- 3976 N TI common: 46 steps, lambda >= 1.016; travel 2.58 mm (thumb), 2.36 mm (index) on fixed body points.
Rule ambiguity: the coordinator's "at least 0.5 mm of closing" is read here as the largest body-fixed displacement of any digit (above: all pass).
If it means every digit must move 0.5 mm, only 3976 (N TI common) passes. Lambda is reported as a static LP value; the candidates are not grips.

Limit sensitivities (one hand each; lambda base, friction x2, joint limits x2, lever zero):
- 3936 W TIM t=2: 2.49, 3.52, 4.97, 2.13. Joint limits x2 gives exactly x2, so the joint torque limit is the active term; friction x2 gives x1.42.
- 4320 T TIM 0.23 m (from 56.42): 0.82, 1.55, 1.63, 8.8 (lever zero). Friction and joint limits both bind.
- Lever zero is not an upper bound: lambda with the load at the contact mean (s=0) is lower than at the COM (s=1) for 3936 (2.13 vs 2.49). Not used in any count.
Interpretation of the lever-zero case is open; do not read "the lever costs X" from it.

Answer to the coordinator's four items, status:
1. Overlap limit stays 2.6 mm. All values in this section are at or below 2.6 mm.
2. Per-finger closing: counts above (same wrists, same samples). It adds TIM closings that common closure does not get on the same wrists, but few (2, 0, 0).
3. Half-step repeat: done for all candidates at or above 1.0 (5 traces). Whether they pass depends on the travel rule above.
4. Limiting quantity for the best W TIM hand: joint torque limit (doubling it doubles lambda). Friction contributes too. The lever arm (0.07 m) is not shown to bind. Nearer-COM grips at 0.26 to 0.30 m gave lambda <= 1.06 with few closings, so no search at 0.26 to 0.30 m is justified yet.

Not done: arm and wrist reaction, self-collision, transit; full retry denominator (per sample only 1 IK at t=0 is checked, the 6 jitters are drawn regardless).
Provenance: samp files carry the closing script hash from before revision 2's never-touch fix; the counts above are recomputed from those files with the fix's rule. Re-running the sample with the fixed script is the cleanest check and is not done.

## 56.44 Robustness, open-pose approach and arm checks for the four candidates (offline, unreviewed)

Decision recorded (coordinator, 2026-12-24): "the hand closes" means every digit that carries load must move at least 0.5 mm under its
closing torque, with the overlap never above 2.6 mm; digits without load do not matter. Implemented in scripts/part3_hold_robust.py:
each load-carrying digit closes alone from its stop (0.005 steps) and its first contact point (body frame) must travel 0.5 mm while
the overlap stays at or below 2.6 mm. Digits not in contact at the stop are not tested.

Scripts (new, unreviewed): part3_hold_robust.py (robust and nominal), part3_hold_approach.py, part3_hold_arm.py,
part3_hold_arm_rows.py. Outputs are in the run scratch folder (not committed).

### Step 1, robustness (200 placements, +-3 mm per axis, +-3 deg per axis, around each candidate's wrist)
Columns: closes within 2.6 mm and clear and load rule met; of those, lambda > 1.0 / lambda > 1.5.
- 3936 W TIM 0.22 m (per-finger): 10 / 8 / 5 (median lambda 1.87, max 2.36).
- 4275 T TI 0.22 m (common): 33 / 7 / 0 (median 0.84, max 1.47).
- 4275 T TIM 0.22 m (per-finger, t=2): 101 / 26 / 0 (median 0.68, max 1.43).
- 3976 N TI 0.30 m (common): 19 / 1 / 0 (max 1.06).
So 3936 is not a single-sample result: 5 of 200 placements keep lambda above 1.5. The others do not reach 1.5 at all.

### Step 2, open-pose approach for 3936
- The open hand at the candidate's own grip wrist is clear (no part contact, front margin 11.2 mm, rack 10.3 mm).
- 200 straight-line approach directions, standoffs 80, 70, ..., 10 mm: 17 directions are clear at every standoff. So an approach exists;
  the open pose is not the blocker for this candidate.
- The 99.8 percent open-pose refusals in the earlier counts are for sampled placements, not for this candidate's grip wrist.
- Labels in the JSON: the key names "clear to 20 mm" in the first run were wrong (the criterion is 80 to 10 mm); the script was relabelled after the run.
  The count (17) is for the 80-to-10 mm criterion.

### Step 3, arm (inverse kinematics with 0.05 rad margin, self-collision, torque)
- The solver's joint margin is set by a module constant of 0.03 rad. The nominal 3936 solution sits at 0.03 rad on right_wrist_yaw_joint (the clamp).
- With the solver margin at 0.05 rad: the nominal 3936 placement does NOT close (fails). The five robust passes, re-solved at 0.05 rad,
  give three that close, clear and have lambda 1.87, 1.87 and 2.37 (margin satisfied); two no longer close.
- Self-collision at the nominal grip: no robot-robot contact (n = 0).
- Torque: the static estimate for a 4.5 N load at the wrist gives waist roll 1.25 N m and waist pitch 1.01 N m. This check cannot be judged:
  the model's arm and waist actuators have a force range of 0 to 0 (no limit in the file), so no limit is available to compare against.
- Clearance to the rack along the 0.22 m pull: only the clearance at the grip (rack distance 5 mm rule) was checked, not along the path.

### Step 4 (hold test)
Not run. The condition (steps 1 to 3 positive) is not met for the nominal 3936 grip: its arm margin fails at 0.05 rad, and the torque
check is indeterminate. Three of the robust placements do meet the margin, closure and lambda criteria, and could be registered as
alternative candidates with a prediction for the hold test, if the coordinator confirms.

### Status
No claim of a grip. The candidates are static LP results on hand-only contacts. The fresh reviewer for the final fix was not run because step 4 was not reached; these scripts are unreviewed.

## 56.45 Hold-test status, neighbourhood share, pull clearance, and corrections to 56.44 (offline, unreviewed beyond the chain review)

Chain review (Opus reviewer, read-only): no blocking code bug in closure, load rule, lambda (outer bound, LP 'ok'), clearance or joint-margin override.
Corrections to 56.44 from that review:
- At the solver margin 0.05 rad the full rule passes 4 of 200 placements (rows 16, 57, 61, 196), not 3. The row 43 and 79 passes at 0.03 do not close at 0.05.
- Lambda of the three rows (16, 57, 196) is 1.93, 1.87, 2.37 (56.44 wrote 1.87 for the first). The median lambda for 3936 in step 1 was misquoted (true median 1.66).
- "Open hand at the grip wrist is clear" holds at the 0.03 solver margin only by 0.0095 mm (open index gap); at 0.05 the open index overlaps by 0.08 mm and the grip is refused in the open posture. The open-pose clearance of the candidate is therefore at the IK tolerance (0.18 mm) and not robust.
- Solver margin check in part3_hold_arm_rows.py always reads 5 of 5 (the clip is at the margin); its margin_ok flag is not a test.

Hold test (step 2 of the coordinator's request): NOT RUN. The existing hold script (run scratch folder S15 fixture run, hold_path.py) is built on the fixture of a part S15
snapshot and a route file (cand2 route, pelvis snapshot pose); no S25 snapshot of these grips exists. Using it would need a new S25 fixture
(robot state, finger servo targets, part snapshot) that has not been validated. No prediction was registered. Decision needed: build that fixture, or stop at the offline checks.

Neighbourhood share (step 3): 15 centres (the three placements 16, 57, 196 and four jittered neighbours each, +-2 mm, +-2 deg), 200 variations per centre
(+-3 mm, +-3 deg per axis), solver margin 0.05 rad, criteria: closure <= 2.6 mm, clear, load rule, lambda > 1.5.
- Best share 2.0 percent (centre p196_n3, 4 of 200). Placements themselves: 0.5 percent (16), 0.5 percent (57), 0.5 percent (196).
- The target (above 30 percent) is NOT met. Median lambda of closing hands at the centres is about 0.9 to 1.2, so lambda 1.5 is rarely reached at this spread.
- Finer spread (reviewer, +-0.5 mm, +-0.5 deg, 100 draws, margin 0.05): pass share 30 percent (16), 30 (57), 16 (61), 40 (196). The share falls
  steeply with the spread: at the 3 mm placement error that matters for perception the share is 0.5 to 2 percent.

Pull clearance and arm end (step 4; scripts part3_hold_pull.py): the hand moves rigidly with the part over 0.22 m past the grip (pull 0.22 to 0.44 m).
- Part-to-rack minimum distance: about 0 mm (the part rests on the support, which ends at 0.358 m) for pulls 0.22 to 0.352 m; 1.5 mm at 0.374 m;
  3.8 mm at 0.396 m; 6.5 mm at 0.418 m; 9.3 mm at 0.44 m (nominal and the three placements the same to 0.01 mm).
- Arm at its end: right_wrist_yaw_joint sits on its 0.05 rad margin at every step of the pull. The IK is saturated there (the wrist yaw
  has no spare range along this path). Other arm and waist joints keep at least 0.5 rad margin.
- Hand-to-rack clearance along the path was not computed (only part-to-rack); the reviewer noted leg posture (knees and feet below the floor in the
  evaluated posture) makes leg clearance not meaningful.

### Hand-only stand (closed)
- scripts/hold_path_c5c_control.py must not be used. It prescribes the arm, waist, legs and pelvis by position with no force on those joints, so the whole robot falls under gravity and the part falls with it (proven: removing the forces alone gives 629 mm of slip, and armature 1e6 gives 8.8 mm of numerical slide). The hand-only fixture is therefore not a valid test; S25 grips are tested in the whole-robot run.

## S25 step A (23 Dec): 90 mm pull and 30 mm back-out, offline

Scope: part 3 (pillar cover, slot S25), outer grip at pull 0, 90 mm pull along the shelf, open, back out 30 mm at 15 degrees. This is not an extraction. The part is 494 mm long and must travel about 0.37 m before the hand can carry it (free of the source-cart slot at about 0.36 m; 2.1 mm clear at 0.38 m, by scene distance query).

Start state: the last row (3.00 s) of a 3 s settling run from the step-A row-0 posture, with that row's qpos, qvel and leg torque; part mass 0 kg in the law (step A only). Reference for body and part errors is this settled start, not the recorded row 0. The settled part sits 1.9 mm lower in y than the rest-pose JSON after 3 s; tilt matches the JSON pose within 0.0015 in the quaternion.

Clearances on the rebuilt path (robot state set before the part, see the mistake below): arm to torso min 7.77 mm (15 degrees; 5.91 mm straight); wrist to rack min 5.89 mm; fingers to rack min 9.19 mm; finger penetration while closed min -2.34 mm (limit 2.6 mm); IK margin min 0.67 rad; finger-to-part distance during back-out rises at every row from 8.3 mm to 22.9 mm.

Mistake recorded: the first clearance and back-out scripts set the part before the robot state. That reset the part to its run pose (pull 0) and gave wrong pull-row values (arm to torso -2.22 mm at back-out end, wrist 9.79 mm, fingers 50 mm). Those numbers are superseded. The fix: robot state first, part last.

Start check (offline, settled start, 3 s): pelvis error max 0.13 mm and 0.04 deg; feet move 0.01 mm; robot-rack contact 0 N; per-foot load at least 162 N from 10 ms on. The verdict logic of the copy is known to be wrong in two places (a height test that means nothing for step A, and a 50 N foot-load test that includes the first record); it is recorded as an open issue, not a pass.

Revision (23 Dec, before the launch of run S25-stepA-v1): all start data come from one settled-state file, which is refused when missing or not finite. The closing squeezes each digit to 2.0 mm penetration after first contact; the path rest rows hold the settled state; the arm blends into the grip posture over the closing second. The verdict criteria are in stepa_common.py and are checked by stepa_tests.py, each one with a passing and a failing synthetic case. An early stop (non-finite state or MuJoCo warning) is always NOT PASSED. The first record of a run applies the saved leg torque, because the saved state does not contain it; without it the first record shows 77 N of foot load instead of 335 N.

### Step A v4: pull force estimated from the robot (23 Dec)

- Estimator: an observer in the controller (script part3_s25_pull_observer.py). r = K (M (v - v0) - integral (S + r) dt), K = 1/0.15 s. S = sum of horizontal foot forces from the leg torques (J^-T (b - tau)), tare-corrected over the 0.5 s before the pull; output limited 0 to 8 N at the output only. The previous step's applied leg torque is the input (no same-step feedback). No simulator friction value is used (test: part3_s25_stepA_v4_tests.py).
- Compensation: the leg commands get DUF * r (DUF from the balance with an external wrench, linearised at the start pose).
- Loop check: 1-D reduction with plus or minus 5 % model errors in mass and in the torque scale: final value within 0.3 % of the step; stable (reduction only; the physical loop is checked by the runs).
- Bench labels: attitude and base pose come from the simulator state (sensors taken as exact); this is not a sensor test.
- Results (one run each, light lane): short pull (13.7 s) PASS on every limit (body 1.20 mm, 0.25 deg; follow 8.70 mm; slip 2.28 mm). 90 mm pull (16.5 s) PASS on every limit (body 1.07 mm, 0.22 deg; travel 88.9 mm; slip 3.77 mm, 1.47 deg).
- Estimate against the recorded friction (0.3 s mean), pull window: 90 mm run median 0.26 N, 90 % 0.77 N, largest 2.29 N at the break-away transient; short run median 0.31 N, 90 % 0.53 N, largest 1.28 N.
- Earlier v3 agreement with the friction was not evidence: in v3 the pull force was preset in the law. The v2 record without any preset gave 2.47 N against 2.81 N in the pull.

## S25 stroke 1 (160 mm pull, outer grip), 23 Dec

- Stand: pelvis 60 mm farther back than the passed run, lateral -20 mm; arm posture by IK to the passed run's row-0 hand pose (hand error 0.02 mm). Settle with arm held at the IK posture (settle copy, part3_s25_stepA_hold_settle.py).
- Closing check in hand space: hand pose relative to the part within 0.5 mm and 0.15 deg of the passed run at every closing row; start check 2 mm at row 0. Joint-travel check (9.5 mrad) replaced before any run (refused the path at 9.5 mrad; passed run 8.6 mrad).
- Start check (to 4.2 s, v4 observer, pull start 2.0 s): PASS; body 1.10 mm, 0.23 deg; thumb 11.2 N, index 10.6 N; torque gate at 2.2 s 0.85 / 1.21 / 1.28 / 1.06 (thumb_1, thumb_2, index_0, index_1; each >= 0.8).
- Full run (160 mm, pull 2.0 to 9.1 s, opening 10.1 s, stop 19.6 s): slip 3.54 mm, 1.48 deg; part travel 158.3 mm, turn 1.47 deg; body 1.10 mm, 0.24 deg; drag after opening 0.37 mm, 0.27 deg; last 1 s 0.0 mm; feet and contacts as required. Hand force 22.6 N peak recorded, not judged.
- Wrist-to-rack (collision geoms, every 10 ms row, full path): minimum 5.89 mm at the end of closing (limit 5 mm). The finer stand scan's 4.75 mm came from solving IK to the nominal grip target without the settle sag offset (wrist 4.4 mm higher in z); same geoms and rack model. No stand of the 405 scanned passes all rules at nominal; D60 / lateral -20 kept.
- Bench windows: the verdict windows are read from the path's phase table when BENCH_PHASES_JSON is set (the 90 mm path gives the old windows); L12 target from BENCH_PULL_MM.
