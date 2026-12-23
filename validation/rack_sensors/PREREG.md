# Rack-mounted sensors for destination insertion: pre-registration

Status: written before any comparison number exists (only the visibility geometry and the Jacobians were computed).
Scope: simulation only, geometry and error propagation. No physics run, no registration on rendered images
in this pass. Figures are conditional on the assumed magnitudes below.

## 1. Need (per axis, part relative to slot)

Binding figure (pre-registered, from the stance study): lateral 4.6 mm and yaw 0.53 deg at the 95th percentile,
with part-point lateral error e_part = ey + 0.50 * eyaw(rad). Derivation (assumed): 8 mm mouth clearance minus a
3.4 mm in-hand budget. Caveat: the stance study notes say the base and in-hand budgets double-count.

Looser bound (reported, not binding): 26.9 mm lateral per side at D01 to D12, from the insert phase 1 closure
analysis (includes in-hand closure drift). Reported as a second row.

Other axes (assumed, not in the notes): depth and height at 10 mm p95; pitch and roll at 1 deg p95.

## 2. Sensor sets (identical draws, identical case table)

S0  head only. Head camera error: 0.39 deg / 4.1 mm (the one accepted calibration of the store, read only; size
    only, nothing fitted). Joint encoder zero offset 0.2 deg per joint, ASSUMED (the same for all arm chains).
S1  head + tag board on the front faces. Visibility at the release stance: none (see section 4).
S2  right wrist + tag board. Visibility at the release stance: none.
S3  rack camera on a standoff bracket (direct measurement, part and slot in one image). Extrinsic error does not
    enter the direct estimate. Measurement noise ASSUMED: 1.5 mm per axis, 0.3 deg yaw, plus 1 mm systematic.
S4  S3 as the indirect variant (camera gives the slot pose; arm and base give the part pose). This is the planted
    negative: extrinsic error of the camera ASSUMED 2 mm / 0.5 deg (start_tag placement assumption) enters.
S5  best combination: S3 plus S0 (head adds no visibility at release; reported as the same numbers).

Rule for sets with no visibility at the release stance: the error is still propagated and reported "if visible",
but the set is marked NOT EVALUABLE at insertion. A set cannot pass with coverage 0.

## 3. Error chains

Head and wrist chains: part relative to slot = (base error from the measuring camera) + (encoder offsets through
the arm and waist Jacobian of the part centroid and long-axis yaw) minus (slot pose error seen by the camera).
Jacobians are computed by finite differences in MuJoCo (g1_free.xml, route row 78, right arm and waist 3 joints).
Base error from a head or wrist measurement equals its camera error (lever 0.6 m for rotation, assumed).

Direct camera chain: part relative to slot from the same image; extrinsic error cancels; error = measurement noise.

## 4. Visibility (gating; geometry only, mj_ray, robot at route pose or home pose as stated)

- Head and wrist: release row (D01, in-hand transform ASSUMED rigid). Head fov 42 deg vertical. Wrist at
  right_wrist_yaw_link +40 mm y.
- Tags: candidate faces at header front, posts, side panel, base panel, cheek; two 60 mm tags each.

## 5. Metrics

Per axis (x, y, z, yaw, pitch, roll if simulated), per set: p50, p95, max of |error|.
Refusal rate (estimator declines), wrong-solution count (accepted error above 10 mm or 1 deg), coverage.
Latency reported separately (analytic, 0.11 to 0.17 s, sway 0.6 Hz and 1.6 Hz from the notes), same for all.

## 6. Pass limits

Set passes insertion if: coverage at D01 release is at least 16 of 18 openings at 50 percent mouth visibility (all
openings), AND p95 e_part <= 4.6 mm, AND p95 |yaw| <= 0.53 deg, AND wrong-solution count 0.
Second bound: p95 lateral <= 26.9 mm (reported only).

## 7. Seeds

Development draws: 2101 to 2140. Report draws: 2201 to 2300 (100 draws per set; 1000 per set only if run time allows).
No use of seeds 569, 611 to 615, 641 to 645, 701 to 759, 763.

## 8. Planted negative controls

- Indirect camera variant (S4) must show extrinsic error; if it does not, the chain model is wrong.
- A start value one lattice pitch (141 mm) off in a registration is not run in this pass (no registration).
  Stated as a limit.
- Visibility: a camera placed behind the back panel must show 0 (verified).

## 9. Disclosure of order and deviations (added before the review)

- Before this file was written, the following were computed and are not registered outcomes: the visibility survey
  (visibility by ray casting for candidate rack mounts and head and wrist cameras), the covariance probe at the
  release row, and a bracket-standoff search with clearance. These set the candidate list in section 2.
- The analysis is analytic: point-to-plane Fisher information and linear error propagation (1.96 sigma as p95,
  Gaussian assumption). No Monte Carlo draws were run in this pass, so section 7 seeds were not used. Refusal and
  wrong-solution counts are therefore NOT measured; they are reported as not evaluated.
- The in-hand transform is the planner INH (not assumed); its origin at the last route row reproduces the
  coordinator's value to 0.05 mm.
- The point noise (1.5 mm), dropout (15%), encoder offset (0.2 deg), head calibration size (0.39 deg, 4.1 mm),
  mount (2 mm, 0.5 deg), in-hand (2.2 mm, 0.31 deg) and base (3 mm, 0.2 deg) are ASSUMED magnitudes.
- Head camera: the notes' rack-fit posture was not reproduced (its logs were not available here). The head sees rack
  structure at the release stance but not the D01 mouth or the part, and this is stated as a geometry result only.
- The need in section 1 is kept as the binding 4.6 mm / 0.53 deg. The 26.9 mm bound is reported as a second row.

## 10. Clearance limit (added before the review; was used in the search and pairs but missing here)

Camera and bracket clearance to the robot and part: at least 30 mm over the whole route, using a conservative
bounding-sphere bound (a lower bound on the true distance). Reviewer note: the bound is loose; a bracket excluded by
this bound (for example -0.3, -0.25, 1.42) may be admissible with an exact mesh distance. Not yet checked.

## 11. Status of the analysis at this point (not results)

- Done: pixel-footprint weighting and a correlated bias term (assumed 1 mm and 0.3 deg per surface group);
  sampling-count invariance shown (p95 e_part 7.80 to 7.81 mm across rack grid 3 to 12 and part stride 40 to 3).
- Done: all terms moved to the part centre; insertion rows are 14 to 60; release rows 61 to 78.
- Not done: the rendered depth reality check (point 4 of the coordinator's list); the head calibration distribution
  (24 accepted calibrations, rotation median 0.56 deg, translation median 3.4 mm) is not yet in the model; the stance
  sweep (heading 0, 10, 20 deg; range 0.40 and 0.54 m); tag-board placement for the head at those stances; coverage
  of all 18 openings; seeded draws, refusals and wrong-solution counts. No pass or recommendation is claimed.
- Chains that share the camera error (rack tags and part seen in the same view) are not yet modelled with the
  correlation the coordinator asked for.
