# Part3 (pillar cover, 0.459 kg): can the right hand alone carry it? Notes

Simulation only. Right hand only, friction, solver (impratio 50) and contact masks as in the released model.
Truth lives only in the bench and in evaluation. No markers on parts. Reserved seeds not used
(569, 611-615, 641-645, 701-759, 763). Scratch scripts: job tmp folder part3/ (not in the repo).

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
