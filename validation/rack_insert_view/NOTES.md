# Rack insert view: notes (simulation only, unreviewed until the reviewer pass is recorded)

Question: can a camera on the destination rack, or the right wrist camera with tag boards on the rack, measure the
held part relative to its slot during insertion? Offline rendering only. No contact simulation, no hardware.
Nothing is placed on the parts. Truth (recorded hand-to-part relation, rack CAD) is used for rendering and scoring.

## Frames and scene (step 0, checked)

- Route: recorded npz (1515 samples, 100 Hz, arm 7 joints + waist yaw), stance pelvis x -0.38, y 0.02, yaw 0.
- Part pose = wrist pose @ wrist_T_part (recorded relation, planner Workcell from dev/route2, read only).
- Posture: legs and left arm from the recorded encoders at 45 s (planner data dir enc_dock4_45.npz), fingers from the
  npz (names checked against FINGER_JOINTS), waist pitch 0.005 and pelvis height 0.775 as in the planner.
- Check: route end part origin (0.2317, -0.2575, 1.1189) reproduces the notes to 0.1 mm.
- Minimum part-to-rack distance over the route (rack and source geoms, collision): 3.71 mm (v3 and v4, 1515 samples),
  3.75 mm (v2), 3.83 mm (v1). The 4.4 mm clearance quoted in FINDINGS is not reproduced by this geometry. The planner
  rule for part_rack is 0 mm (touch allowed). Open: source of the 4.4 mm figure.
- Turn about the grip (recorded, FINDINGS 22 Dec 23:07, seed 9312 bench): axis [0.78, -0.61, -0.13] in the wrist
  frame through the part origin, 0.14 to 0.17 deg/s (0.15 used). Far end 405 mm from the grip: about 1 mm/s.

## Render (step 1, checked)

- Ray casting with mj_multiRay (MuJoCo 4.0.1), cutoff 1e6. Cutoff 0 or -1 silently drops near geoms (found and fixed).
  Agreement with mj_ray on 200 random pixels: 0 geom mismatches, 0 depth difference. Full 540 x 960 image: about 1.5 s.
- Camera: pinhole, f = 703 px (540/2 / tan 21 deg), depth = z along the optical axis.
- Part model: visual skin part1_skin (group 1, the repaired mesh in the release model). Collision hulls (group 4,
  alpha 0) are not drawn. Robot and rack: visible groups 0 to 2. Invisible geoms (alpha 0) moved to group 5 in the
  in-memory copy used by this study.

## Question 1, pre-registration (written before the counted run)

Run: q1_visibility.py, every 10th route sample (152 samples), stride-2 pixels scaled x4, one process, no noise.
Mounts (fixed, cameras aimed at slot centre (0.25, -0.2475, 1.17)):
- M1_header: camera (-0.06, -0.2475, 1.36), 40 mm body, 20 mm arm (modelled 60 mm long, not clamped to the rack).
- M2_post: camera (-0.06, -0.10, 1.17).
- M3_sill: camera (-0.06, -0.2475, 0.98).
Wrist tags: two 60 mm plates on the header front (x = 0), at y -0.2475 and -0.3885, z 1.355 (above openings
column 1 and 2, row 1). Wrist camera at the right wrist + 0.04 m in y, looking along the wrist x axis.
Openings for coverage: 18 = 6 columns (y centres -0.2475 ... -0.9525, pitch 141 mm, from the divider pattern) x
3 rows (z centres 1.17, 0.884, 0.598). ASSUMED layout of rows 2 and 3 (the divider pattern is not regular below
row 1). Coverage criterion (geometric): opening covered if at least 50 percent of its 18 probe points (3x3 at the mouth
and 3x3 at 0.10 m) are in frame and have a clear line of sight to the probe point.
"Enough" for the part (pre-registered, three levels reported): visible part pixels at full resolution of at least
200, 1000 and 3000.
Surface class: normal from mj_multiRay; end face |n_x| > 0.7, top or bottom |n_z| > 0.7, other side.
Clearance: minimum mj_geomDistance (collision geoms) of each mount body and arm to rack, robot and part over the
route. Limit stated in advance: a mount must not be closer than 10 mm to the robot or part at any sample.
Not done in this step: the bracket clamp, the rack attachment, fingers occluding in the full route (fingers are posed),
the source rack.

## Question 1 correction: approved layout (replaces the assumed grid above)

The 18 openings are taken from the approved workcell: site target_cellNN_mouth in the release model (read only).
Twelve full openings (6 columns x 2 rows, 135 mm wide, 280 mm tall) and six lower openings (2 columns x 3 rows,
395 mm wide, 90 mm tall). The assumed 6 x 3 grid above was wrong and is superseded. The row labels in
q1_summary.json ("z low to high") are wrong: the rows are z 1.17, 0.884, 0.598 (top to bottom).
Result (q1b_coverage.py, rack-only occluders, 50 percent probe rule): fixed M1 covers 1 of 18 (D01), M3 1, M2 0.
One camera 1.0 m in front of column 6 at 42 deg vertical covers 16 of 18 (not D17, D18); at 20 deg the best single
camera covers 10 and two cameras cover 12. Outside-rack camera positions are geometric only: their clearance to the
robot route is not checked.

## Question 2: estimator and registration (written before the counted run)

Mount: M3_sill (camera (-0.06, -0.2475, 0.98), aim (0.25, -0.2475, 1.17)); chosen from q1 for the earliest
visibility (about 4.5k part pixels at lead end 0.00 to 0.05 m, 40k at 0.05 to 0.10 m).
Cases: route samples nearest to lead-end depths 0.02, 0.05 and 0.10 m (sample indices printed by the run).
Truth: recorded hand-to-part relation at the sample. Robot visible in the image, part skin rendered by ray casting.
Start (real): translation 3-D normal with p95 norm 3 mm, rotation vector normal with p95 angle 1.2 deg (checked,
3.00 and 1.20 mm/deg), plus a turn about the grip with far-end displacement uniform in 0 to 8 mm (far vertex
about 405 mm from the grip; recorded axis, sign random).
Mount error (estimator camera = calibrated camera with error): per-axis normal, config 1 mm / 0.1 deg and config
2 mm / 0.2 deg (the convention of the earlier step 2; this is a per-axis sigma, the brief's figure is read that way).
Noise: stereo model (floor 0.6 mm, disparity 0.08 px, baseline 0.07 m, 5 percent dropout, 20 mm edge dilation).
Empty-rack reference: same mount, same noise, robot removed from the render (ASSUMED: the rack is fixed and a
reference image of the empty rack is available from calibration; not checked against a physical procedure).
Estimator (fit.py): foreground = valid observed and valid reference pixels more than 5 mm nearer than the
reference; window 15 mm around the start surface, at most 4000 points; dense part samples at 0.8 mm (ICP uses
every 4th sample, visible only); point-to-plane ICP with symmetric observation term (each observed window point
within the cut also needs a model point), rotations about the part origin, Gaussian prior on the total deviation
from the start (3 mm per axis, 1 deg), data rows weighted at 1 mm per point; cuts 12, 8, 5, 3, 2, 1.5 mm; 30
iterations. Normals are flipped to face the camera (release skin normals are not consistently oriented).
Acceptance gates (fixed for the counted run; tuned only on dev seeds 3001 to 3008): inliers >= 60, inlier
fraction >= 0.5, residual (MAD) <= 2.5 mm, render support >= 0.6 (predicted part pixels that have a valid observed
return within 4 mm), free-space violation <= 0.15 (predicted part pixels where the observed return is more than
4 mm behind the model), far-end correction from the start <= 12 mm, origin correction <= 120 mm.
Render support uses the splatted samples (7 x 7 pixel discs, nearest depth) and excludes predicted pixels behind
the empty-rack reference.
Counted seeds: 4001 onward (SEED0 = 4001), N = 100 draws per case x mount config for real starts; planted wrong
starts with the same seeds and N = 100 per case and config: 15 mm / 5 deg start (wrong15), 10 mm shift along the
slot axis (shiftx10), 5 deg yaw about the part origin (yaw5).
Scoring (truth, not used by the estimator): origin error, far-end point error (3-D, far vertex about 405 mm from the
grip), full rotation angle. WRONG = accepted and far-end error above 3 mm. WRONG is counted separately for real and
planted draws. Bound for zero WRONG in N = 100: 3 / N = 3 percent (95 percent).
Timing: wall time of the estimator call (fit only, excluding rendering), 2 threads.
Not done: variant B (rack fitted in the same image, part relative to the fitted slot), the hand is not modelled
in the estimator, no rack-tag or start-pose fix (question 4 is only checked as a visibility note).
Dev history (not counted): the estimator changed several times on seeds 3001 to 3008 (foreground validity, normal
flip, disc splat, prior, pivot, symmetric term). The counted run uses the final version committed with this note.

## Results: question 2 counted run: INVALID (reviewer, 23 Dec; do not use the numbers below)

Review found: visible_mask wrote one pixel per sparse sample (hidden faces counted as visible; 7.2 mm drift from a
true start); mount_error pivots at the world origin (not the camera centre, as the step 2 convention); the far-end
vertex is 232 mm from the part origin, not 405 mm from the grip, and the turn axis is not perpendicular to it.
Coverage recount q1b: the first version ran without kinematics; corrected (mj_forward) the fixed brackets cover 0 of 18
(the q1 coverage in the earlier table is also void). Outside camera at x -1.0 m, y -0.8115, z 0.7 at 42 deg covers
16 of 18 (not D17, D18); at 20 deg the best single covers 6 and two cameras 12. The q1 pixel counts and wrist tag counts
use kinematics and stand.
The tables below are kept for the record only.

## Results: question 2 counted run (UNREVIEWED; commit 1d2491d51 for code and registration)

Run: q2_run.py count (seeds 4001 on, N = 100 per case and mount config), and q2_run.py planted (same seeds, N = 100
per case, kind and config). Cases: lead-end 0.021, 0.050 and 0.100 m (route samples 685, 750, 865).
Counted once. Results only; no tuning after these numbers.

Real starts (accepted / refused; WRONG = accepted with far-end error above 3 mm; errors of accepted fits, median / p95 / max):

| lead end | mount | accepted | WRONG | origin mm | far end mm | rotation deg (median) |
|---|---|---|---|---|---|---|
| 0.021 m | 1 mm / 0.1 deg | 79 / 100 | 33 | 2.5 / 5.9 / 7.6 | 2.7 / 5.1 / 7.5 | 1.1 |
| 0.021 m | 2 mm / 0.2 deg | 75 / 100 | 61 | 4.6 / 7.8 / 10.3 | 5.2 / 9.2 / 13.6 | 1.2 |
| 0.050 m | 1 mm / 0.1 deg | 15 / 100 | 10 | 6.7 / 9.6 / 9.7 | 3.4 / 4.7 / 5.1 | 2.5 |
| 0.050 m | 2 mm / 0.2 deg | 14 / 100 | 12 | 6.9 / 11.8 / 13.2 | 5.1 / 8.0 / 8.5 | 2.4 |
| 0.100 m | 1 mm / 0.1 deg | 99 / 100 | 73 | 6.0 / 9.0 / 10.5 | 3.7 / 7.3 / 7.9 | 1.7 |
| 0.100 m | 2 mm / 0.2 deg | 89 / 100 | 79 | 7.6 / 13.3 / 16.5 | 6.0 / 10.5 / 12.2 | 1.7 |

Refusal reasons (real): free space dominates at 0.050 m (169 of 172 refusals there, all configs); correction limits at 0.100 m.

Planted wrong starts (accepted of 100 per case and config; WRONG among accepted):

| lead end | kind | mount 1 accepted (WRONG) | mount 2 accepted (WRONG) |
|---|---|---|---|
| 0.021 m | 15 mm / 5 deg | 35 (12) | 41 (32) |
| 0.021 m | 10 mm shift along slot axis | 68 (15) | 47 (35) |
| 0.021 m | 5 deg yaw | 0 (0) | 3 (3) |
| 0.050 m | 15 mm / 5 deg | 10 (5) | 9 (9) |
| 0.050 m | 10 mm shift | 13 (8) | 6 (5) |
| 0.050 m | 5 deg yaw | 0 (0) | 0 (0) |
| 0.100 m | 15 mm / 5 deg | 43 (31) | 37 (32) |
| 0.100 m | 10 mm shift | 45 (8) | 35 (27) |
| 0.100 m | 5 deg yaw | 1 (1) | 3 (3) |

Reading: the acceptance check refuses planted starts in many draws but not reliably. Wrong fits are accepted at all
three depths (see WRONG columns). The requirement that the check must refuse planted wrong starts is not met.
Zero WRONG is not shown in any configuration, so the bound 3/N does not apply.

Timing (question 3): median fit time 0.84 s (p95 1.6 s, max 5.3 s) in the counted run, measured while two processes ran
on the machine. A single-process measurement on the same case gave about 0.5 s. The target of 0.3 s is not met. No
reduced-cost variant was tested. Rendering is excluded.

Not done: variant B (rack fitted in the same image), a good-start-only timing run, a hand model in the estimator.
Question 4 (tags at the route start): the wrist camera sees a tag in 3 of 20 samples at lead -0.2 to -0.1 m, and the tag
window at lead -0.10 to -0.05 m is 4 samples (0.3 s). A hand-to-rack fix at the start pose is not supported by this geometry.

Known limits of the estimator as built: the empty-rack reference is an assumption; the render-support check and the
prior together do not separate shifts along the view ray within 4 mm tolerance; the far-end error uses the CAD far
vertex, which is outside the visible patch at 0.02 to 0.05 m.

## Round 3 (23 Dec): fixes and acceptance check (no counted run; results not valid for any claim)
Fixes made: (a) visibility z-buffer from all dense samples (hidden-face test, 2 mm); (b) camera error is a rotation about
the camera centre; (c) NOT DONE: far end still the farthest skin vertex (232 mm from origin); the grip point in the part
frame is not in the code or route data, so the 405 mm far end and perpendicular turn axis are open; (d) gate changes:
splat radius 0 (the 7x7 disc widened silhouettes 1.7 to 8.5 mm, which made the rack and free-space gates fire); occluded
predicted pixels (observation closer than model) excluded from the gate; inlier fraction denominator restricted to
observed points within 20 mm of the fitted part (robot foreground diluted it).
Acceptance check (acc_check.py, no noise, true camera): see the numbers in the handback.
Outside camera clearance: min camera-to-robot collision distance over the route 0.70 m (right_wrist_pitch_link).
