# Rack-render pass: notes (written before each step's run)

Scope: simulation only. Offline MuJoCo rendering and registration. No physics run, no downloads.
Truth is used only to render and to score. Gates use the start value and the fit only.

## Orientation facts (measured, not assumed)

- Route index is 0-based, 78 rows (0..77). Index 77 (the last row) reproduces the part origin
  [0.2317, -0.2575, 1.11892] to 0.01 mm. The task's "rows 25 and 70" are taken as 0-based indices as
  written; the 1-based alternative (24, 69) is recorded and not run separately.
- D01 opening, from target_cart geoms of the release model (read only): mouth plane x = 0 (post fronts),
  y in (-0.318, -0.177) (135 mm clear, centre -0.2475), z in (1.030, 1.310) (centre 1.17). Pitch 141 mm.
- Rack back at x = 0.83. Destination camera exists in the release model (-2.1, -0.6, 0.9), vertical fovy 32.
- Noise model: trimstack/inhand_raised_study.py exists only in git history (commit 919c08961), not in this
  worktree. Read from there into scratch. Constants: floor 0.6 mm, disparity 0.08 px, baseline 0.07 m,
  dropout 5 percent, edge step 20 mm (1 px dilation). Applied to the rack camera with its own focal length
  (540 rows, fovy 42 deg: f = 1410 px, ASSUMED raster); baseline kept at 0.07 m (ASSUMED).
- Tag code: trimstack/start_tag.py (AprilTag 36h11, board_object_points, estimate_body_pose) is for the
  source base panel only. A destination layout must be defined before step 3 (not done yet).
- In-hand gate constants (trimstack/inhand.py GATE): inliers >= 60, band 10 mm, residual <= 2.5 mm,
  inlier fraction >= 0.15, sigma_t <= 2.5 mm, sigma_r <= 1.5 deg, prior 120 mm / 40 deg. The estimator
  in inhand.py is wrist-camera-only (CAMERAS fixed), so the rack-camera fit is a new function in
  validation/rack_sensors/rack_fit.py using the same gate thresholds.

## Step 1: positive and negative controls

Prediction (written before the run): noise-free render, registration from 2 mm / 0.3 deg: leading-end error
below 0.3 mm in the opening frame. Start 141 mm away: refused (too few points inside the start-pose window
and residual above gate). Image without the part: refused (no inliers at the start pose).

Evaluation rule (fixed now):
- Leading end = part-frame extreme of the CAD along its longest principal axis, on the +x side (the
  insertion direction), expressed in the D01 opening frame (origin at mouth centre, x into the rack).
- Pass positive control: all of lateral, vertical, depth error < 0.3 mm and yaw < 0.3 deg.
- Refusal rule (pre-registered from inhand.GATE): refuse if inliers < 60, inlier fraction < 0.15, residual
  > 2.5 mm, or correction from start > 120 mm. Refusal is a result, not a failure.
- Points used: depth pixels within 10 mm of the start-pose part surface (prior window, no mask from truth).

## Step 1 result (run after the rules above were written)

Method change made during the step, before the reported run: depth from ray casting (mj_ray per pixel,
540 x 960, f = 1410 px) instead of the GL depth buffer, whose pixel mapping did not match the scene camera
(checked by projecting the CAD: GL-based median |dz| 86 mm; ray-cast 16 mm, with occlusion). The free camera
position was corrected by read-back (7e-8 m). ICP was corrected to the standard point-to-plane linearisation.
Both changes were made on the truth-free registration and rendering path, not on the gate or on any error value.
Start magnitudes below are measured at the part origin; the 2 mm / 0.3 deg start includes the lever of the
rotation about the body origin (2 to 6 mm in practice). Not retuned after seeing errors.

| case | row | start (mm at origin) | accepted | inliers | fraction | residual mm | depth mm | lateral mm | vertical mm | yaw deg |
|---|---|---|---|---|---|---|---|---|---|---|
| pos (5 draws) | 25 | 2.1 to 6.0 | 5/5 | 9466 | 0.222 | 0.098 | 0.045 | 0.026 | 0.056 | 0.002 |
| pos (5 draws) | 70 | 3.4 to 6.1 | 0/5 (fraction 0.149 < 0.15) | 6412 | 0.149 | 0.060 | 0.015 | 0.047 | 0.033 | 0.010 |
| pos (5 draws) | 77 | 2.6 to 5.1 | 5/5 | 6442 | 0.150 | 0.062 | 0.014 | 0.010 | 0.012 | 0.002 |
| neg 141 mm | 25, 70, 77 | 141 | refused (0 points in window) | 0 | 0 | - | - | - | - | - |
| neg no part | 25, 70, 77 | 2 mm / 0.3 deg | refused (0 points in window) | 0 | 0 | - | - | - | - | - |

Reading: the noise-free positive control is well under the 0.3 mm limit at every row where the gate accepts
(max 0.06 mm). Row 70 is refused by the inlier-fraction gate (0.149 against 0.15): a real refusal under the
pre-registered gate, not a tuning result; its errors are still 0.05 mm. Both negatives are refused by coverage:
no observed point lies in the start window. The window test does not itself prove a wrong-solution refusal;
that needs the noisy step 2 runs.

## Step 2 (revised by coordinator, small first): rules written before the run

Rows 25, 50, 77 (0-based), 10 draws each (seeds 2201 to 2210, banned seeds not used). One process.
Everything realistic at once in each draw:
- Depth: stereo model of inhand_raised_study (floor 0.6 mm, disparity 0.08 px, baseline 0.07 m ASSUMED,
  focal 1410 px), 5 percent dropout, edge dropout (1 px around steps above 20 mm). Missing pixels = depth 0.
- Mount error after calibration: 2 mm / 0.2 deg (1 sigma per axis, drawn), and once 5 mm / 0.5 deg (also
  drawn; reported as a second row). The registration uses the perturbed camera pose; the render uses the true one.
- Start value: 15 mm and 5 deg (at the part origin), same directions in every config.
- Part model: stride-4 CAD vertices (speed), no mesh error in this small run.
- Focal error: not in the combined case (kept for the one-factor follow-up only if needed).

Limits as registered: wrong accept = accepted with any axis error above 5 mm or yaw above 3 deg. No pass limit is
invented; the 0.3 mm claim is the step 1 sanity check only (noise-free, same geometry both sides).

Gate: the 0.15 inlier-fraction gate is kept as registered for step 1. Step 2 uses the same gate, unchanged.

Extra measurements requested: CPU time per estimate; delay error at 40 mm/s for 50, 100, 200 ms (kinematic:
40 mm/s times delay, stated analytically, not simulated); whether estimate plus arm encoders give the hand in
the rack frame between two images (not run in this step, stated as not evaluated); part visibility from the
bracket camera at 0, 50, 100, 150 mm in front of the mouth (ray visibility of the part centre).

Prediction (before the run): realistic combined case, 2 mm mount, 15 mm / 5 deg start: a fraction of starts
refused (the start is larger than the 10 mm prior window); accepted errors below 1 mm; the 5 mm mount case
shows about 5 mm bias in the lateral or depth direction if the camera error is not absorbed.

## Corrections (found after step 1, before the step 2 numbers were used)

- Focal length: F_PX = (540/2)/tan(21 deg) = 703 px, not 1410 px as written above in the orientation notes.
  The code uses 703 px everywhere (rendering checked against the CAD at this value). The 1410 figure was wrong;
  the stereo baseline and disparity values are unchanged.
- Pivot: perturb() in step 1 rotated about the world origin, so step 1 starts were 2.1 to 6.1 mm at the part
  origin, not 2 mm / 0.3 deg. The step 1 results therefore come from larger starts than specified (conservative).
  step 2 uses perturb_about() (pivot at the part origin) and mount_err() (pivot at the camera centre).
  The first step 2 attempt pivoted at the world origin, gave start 92 mm median, and was discarded (not reported).

## Step 2 result (small run: rows 25, 50, 77; 10 draws; realistic depth noise; start 15 mm / 5 deg)

Run time: one process, median 14.7 s per registration on 2 threads (stride-4 model, 60 ICP iterations), plus about
10 s per ray-cast depth image. The 90-registration design (with a nominal config) and a 30-minute budget were not
both met; the nominal config was dropped to 60 registrations, which still ran about 40 minutes wall time.

| case | rows | accepted | refused | inlier fraction (median) | errors (accepted) |
|---|---|---|---|---|---|
| mount 2 mm / 0.2 deg, start 15 mm / 5 deg | 25, 50, 77 | 0 of 30 | 30 of 30 | 0.02 to 0.09 | none |
| mount 5 mm / 0.5 deg, start 15 mm / 5 deg | 25, 50, 77 | 0 of 30 | 30 of 30 | 0.02 to 0.07 | none |

All 60 refused by the inlier-fraction gate (0.15) or residual. The combined case misses the registered limit
(no accepted estimate). Wrong accepts: 0 (none accepted).

One-factor follow-up (row 25, 10 draws, same depth noise and draws, run because the combined case refused):

| factor | accepted | median / p95 |abs| lateral | vertical | depth | yaw |
|---|---|---|---|---|---|---|
| (a) start 2.2 mm / 0.3 deg, mount 2 mm / 0.2 deg | 10 of 10 | 0.9 / 2.7 | 1.8 / 3.4 | 1.4 / 2.8 mm | 0.12 / 0.42 deg |
| (b) start 15 mm / 5 deg, no mount error | 0 of 10 | - | - | - | - |

Reading: with a realistic start the mount error after calibration alone gives 1 to 3.4 mm, and the leading end
is not sub-millimetre. The 2 mm mount error enters the direct registration (camera error is not absorbed).
A 15 mm / 5 deg start is refused even without mount error (inlier fraction 0.03 to 0.13). Those accepted
draws were at 2.2 mm starts; the 15 mm start is outside the 10 mm prior window (WINDOW_MM), so it lacks the
overlap to converge. The inlier-fraction gate is not retuned here.
Not run: the 5 mm / 0.5 deg mount case with the 2.2 mm start (not requested as a separate row).

## Visibility from the bracket camera (leading end moved to 0, 50, 100, 150 mm in front of the mouth)

Part keeps row orientation; only x moves. In-frustum and visible share were 0 at all four distances for rows
25, 50 and 77 (visibility.py, results in scratch). With the leading end at the mouth, the rest of the part lies
0.2 m or more in front of the camera's field, outside the 42 deg vertical field. The camera aimed at
(0.25, -0.60, 1.12) does not see the part while it is outside the mouth. Inside the mouth (rows 25 to 77) the part
is in frame. A position that sees the part before the mouth was not searched in this run.

## Not evaluated in this run

- Fusion of the estimate with arm encoders into the rack frame between two images.
- Estimate delay: 40 mm/s times 0.05, 0.10, 0.20 s gives 2, 4 and 8 mm of motion (arithmetic, not simulated).
- Head camera with rack tags (step 3), step 4 and step 5 (not started).

## Review fixes and reruns (supersede the earlier step 1 and step 2 tables)

Reviewer (read only) found four defects in the earlier code. Fixed, then both steps were rerun unchanged otherwise:
1. Part model included 146 invisible collision hulls (12k of 84k vertices). Now only the visual skin geom (group 1).
2. Inlier fraction divided by front-facing model points. Now inhand-style: observed window points matched to the
   visible surface (1.5 mm) divided by observed window points. The 0.15 gate is unchanged.
3. Residual gate could not fire (inliers cut at 1.5 mm). Now a MAD over a 5 mm band (1.4826 x median |r|), gate 2.5 mm.
4. The wrong-accept rule is computed by script (any of lateral, vertical, depth above 5 mm, or yaw above 3 deg).

Step 1 rerun (rows 25, 70, 77; 5 starts each; starts 2.1 to 6.1 mm at the part origin, see pivot note):
- Accepted 15 of 15 positive draws; leading-end error at most 0.09 mm (row 70: 0.064 lateral, 0.084 vertical).
  Row 70 is now accepted (fraction 1.0). The earlier row-70 refusal was caused by defect 2 and the hull vertices.
- Both negative controls (141 mm start; image without the part) are refused by coverage (0 points in window).

Step 2 rerun (rows 25, 50, 77; 10 draws; start 15 mm / 5 deg; stereo noise; mount 2 mm / 0.2 deg and 5 mm / 0.5 deg):

| row | mount | accepted | wrong accepts | lateral median / p95 mm | vertical median / p95 mm | depth median / p95 mm |
|---|---|---|---|---|---|---|
| 25 | 2 / 0.2 | 7 of 10 | 4 | 2.5 / 23.3 | 6.9 / 29.7 | 2.4 / 8.9 |
| 25 | 5 / 0.5 | 5 of 10 | 4 | 6.0 / 18.9 | 4.1 / 24.1 | 4.3 / 5.9 |
| 50 | 2 / 0.2 | 6 of 10 | 4 | 17.0 / 24.9 | 4.2 / 18.1 | 1.5 / 3.7 |
| 50 | 5 / 0.5 | 4 of 10 | 4 | 20.3 / 75.3 | 8.9 / 80.3 | 7.1 / 17.5 |
| 77 | 2 / 0.2 | 7 of 10 | 5 | 6.6 / 16.2 | 9.2 / 16.1 | 2.7 / 7.8 |
| 77 | 5 / 0.5 | 9 of 10 | 8 | 3.9 / 16.9 | 12.7 / 35.8 | 6.4 / 7.4 |

Reading: with the corrected definitions the 15 mm / 5 deg start is not refused; the gate accepts wrong fits.
The earlier "0 wrong accepts" and "all refused" results in this file came from the defective fraction and the
hull vertices and are superseded. The earlier realistic-start result (2.2 mm / 0.3 deg, mount 2 mm, row 25,
10 draws: 10 of 10 accepted, p95 lateral 2.7 mm, vertical 3.4 mm, depth 2.8 mm) was produced before the fixes
and was not rerun. It must be rerun before it is used.
The gate as registered does not prevent wrong accepts at a 15 mm start. This is a finding, not a tuning target:
the 0.15 gate was not changed. The capture-range requirement (every wrong accept counted, none acceptable) is
not met by this estimator at 15 mm / 5 deg.

## Not done in this pass (requested by coordinator)

- Start grid (2/5/10/15 mm x 0.3/2/3/5 deg): not run.
- Capture range with rack subtraction and coarse search: not implemented.
- Camera placement for the leading end from 150 mm before to 100 mm behind the mouth: not run.
- Speed target below 0.5 s per update: profiled by reasoning only. The 0.1 to 0.2 s render, the ICP and the
  518k-point KD tree dominate; not measured in this pass. Per estimate on the CPU was 15.6 s median in the rerun.
- Part orientation 8.6 to 8.8 deg and recgrip occlusion: not used.
- Steps 3 to 5 of the original plan: not started.

## Factor follow-up rerun (v2 definitions) and hand occlusion check

Factor rerun: step2_factor.py was run again with the v2 definitions on seeds 2201 to 2210. These seeds were already
used by step 2, so this is a diagnostic on spent seeds, not a registered report.
- (a) start 2.2 mm / 0.3 deg, mount 2 mm / 0.2 deg: 10 of 10 accepted; leading-end |error| median and maximum
  lateral 0.6 and 2.8 mm, vertical 1.9 and 3.4 mm, depth 1.3 and 2.8 mm, yaw 0.1 and 0.4 deg. No wrong accepts.
  (The earlier 2.2 mm result was produced before the fixes; this rerun agrees with it.)
- (b) start 15 mm / 5 deg, no mount error: 6 of 10 accepted, of which 3 are wrong (lateral up to 21.5 mm,
  vertical up to 18.5 mm, yaw up to 7 deg). A 15 mm / 5 deg start is not safe under the v2 gate.

Hand occlusion check (mj_ray on a 1/3-stride grid of the bracket image, robot geoms by body name): the
robot share of pixels was 0.000 at rows 25 and 50, and 0.002 at row 77 (right_hand_thumb_2_link). The rack
(target_cart) fills about 92 percent of the frame and the part about 2.5 percent. The hand is not in the
bracket camera's frame at these rows, so step 2 had no hand occlusion. The no-part control was therefore not
a test of hand occlusion.

## Standing findings for the coordinator

- The 0.15 inlier-fraction gate under the v2 (inhand-style) denominator accepts noise-free fits at 1.0; under the
  earlier denominator it sat at its ceiling (0.149 to 0.222). Neither definition was checked against inhand.py's
  sigma and ambiguity tests. Those tests are the candidate protection against wrong fits and were not used.
- The capture range is not established: wrong fits are accepted at 15 mm / 5 deg under the registered gate.
