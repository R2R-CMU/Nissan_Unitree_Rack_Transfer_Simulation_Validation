# In-hand pose in the raised, settled posture: existing wrist-camera estimator

Status: DEVELOPMENT. Simulator only (MuJoCo), no hardware. Gate not met (no gate claim is made by this file).
Pre-registration written 2026-12-22 08:55 EST, before any estimate of this study is scored. Scores below were
produced after this section was written and are marked as results.

## Question

Can the existing wrist-camera in-hand estimator (trimstack/inhand.py estimate_in_hand, through
trimstack/reestimate.py estimate_from_sample; grasp-time path in insert_bench.py grasp_time_estimate) replace the
simulator stand-in for the part-in-hand pose in the raised, settled hold, and how accurate is it there? The new
module trimstack/raised_inhand.py only wraps this estimator. No new estimator is written unless the existing one
demonstrably fails in this posture.

## Data (seed numbers only; the store locations are kept out of this file)

- Seed 9312: the recorded hold run of the round 3 combined batch (trajectory: 25 fps, 260-dim qpos, phase column). The raise
  reference is 6.901 s (in_hand.reference_t of the seed 9312 records). Settled window: reference + 4 s = 10.9 s up to
  the end of the hold phase (18.0 s). The phase column has "hold for visual check" at 11.04 to 18.0 s.
- Seeds 7 and 9001: their recorded hold runs (trajectory.npz, wrist_root, inhand_calibration.json, library.json).
  The settled window is reference_t + 4 s from each seed's own record, clipped to the hold phase.
- Truth: the part free-joint pose in the trajectory qpos (wrist-to-part), used only to render and to score.
- The 26 s record (seed 9312, the time-course record with evaluator truth fields qpos50 and part7) is NOT used to
  render in this entry. Its full 260-dim state is not stored; a rebuild from the rack log would need the validation
  described in the advisor note. The creep time course below uses the trajectory qpos (25 fps), which carries the
  full state. The 26 s record is reported only as a cross-check of its part7 truth, if time allows.

## Sensor and render (fixed before scoring)

- The wrist_cam depth is rendered from the hold run's own wrist root (WristSensor, the same path as
  reestimate.WristSensor and insert_bench make_reestimate / grasp_time_estimate). The render background is the wrist
  root model of that run. The destination rack is in that model only if the wrist root contains it; the render is
  checked for part pixels (39ca gives about 3250 to 3650 part pixels at the raised hold) and for opening pixels. The
  wrong-cluster and acceptance figures are reported with that background stated.
- Noise N0 (existing model): hold_noise, sigma 0.6 mm and 5 percent dropout.
- Noise N1 (stereo, pre-registered here): per-pixel sigma = sqrt(0.6 mm^2 + (z^2 * 0.08 px / (f_px * 0.07 m))^2), the
  stereo model of navigation._sensor_depth with the wrist camera focal length f_px; 5 percent random dropout; edge
  dropout: pixels within 1 pixel of a depth step larger than 20 mm are set to zero. The edge width (1 px) and step
  (20 mm) are chosen here and are not from any file. This is the only added model in this entry.
- Calibration arms: C0 = the run's inhand_calibration.json as it is (QA median about 0.65 mm, so it already carries
  error). C1 = C0 with an added rigid error of 0.1 deg rotation and 1 mm translation. C2 = C0 with an added error of
  0.5 deg and 3 mm. Each draw uses a random direction for the rotation axis and the translation (seeded per draw).
- Finger and arm encoder zeros: they enter the estimate through the forward kinematics. They are NOT included in
  this entry (not run, stated here as a limit).

## Prior (pre-registered)

- Primary prior: the grasp-time estimate. The mean pose (mean_pose) of the accepted grasp-time frames recorded in the
  seed's record (grasp_estimate.frames[*].registration.pose). It is the policy's own estimate, not truth. The
  wrist-to-part transform does not change during the hold except by creep (measured separately below), so this
  estimate is used unchanged at every instant of the window.
- Secondary prior (to show prior dependence, not a result on its own): the library prior inv(T_part_hand) of the
  candidate. This is the planner's in-hand assumption (about 6 mm and 4.4 deg from the settled truth for seed 9312).
- Every refusal is reported with the prior-to-truth distance at that instant.

## Estimator arms

- A (default): estimate_from_sample with dense_assoc False (sparse 800-sample association).
- B: estimate_from_sample with dense_assoc True (selection 4l, dense CAD association).
- Remedy arm, only if acceptance or accuracy fails: consistent_estimate with seeds (sparse and dense).

## Frames, instants and fusion

- Frames: five consecutive recorded frames at 25 fps (0.04 s spacing) starting at each instant. The 1, 3 and 5 frame
  results are nested: 1 = first frame, 3 = first three frames, 5 = all five. Each frame gets its own sensor noise.
- Fusion: the accepted frames are fused by mean_pose (as in grasp_time_estimate). No accepted frame means refusal.
- Instants: seed 9312 every 1.0 s from 10.9 s to 17.9 s (8 instants). Seeds 7 and 9001: four instants each, spaced
  across their settled window.
- One draw per cell (noise arm x calibration arm x association arm x instant). The noise seed is fixed per
  (seed, instant, noise arm, calibration arm) so the arms can be compared.

## Metrics (pre-registered)

- Errors, from the estimate T_e and the truth T_t (wrist-to-part), at three points on the part: the part origin, and
  the two ends of the part's long axis (the CAD bounding-box extremes along the longest principal axis, in the part
  frame).
  - Per-axis position error of each point in the part frame and in the rack directions (sideways = y, lengthways = x,
    height = z, taken in the simulator world frame at the hold; this naming is an assumption that the world frame
    is aligned with the rack, stated here and to be checked).
  - Rotation error per part axis (rotation vector of R_t^T R_e, in degrees).
  - p50, p95 and max, over accepted frames, with the acceptance share.
- Wrong cluster: an accepted estimate whose pose is outside 5 mm or 3 deg of the truth (the held-out criterion of
  the existing study).
- Refusal reasons: counted per reason.
- Compute time: wall and process CPU time per estimator call (time.perf_counter and time.process_time).

## Comparison with insertion needs (TOLERANCE_NOTES, seed 9312, shift -10 mm)

- Height z up: 1.0 mm for the part on the shelf, 2.0 mm for the hand at release (height is critical unless a
  set-down to contact is added).
- Pitch: +0.2 to +0.3 deg.
- Sideways: 12 to 17 mm.
- Yaw: 1.7 to 2.4 deg.

## Pass rule for this entry (registered; a result under it is development only)

Pass (development, not a gate claim) only if, at 5 frames, under N1 and C2 (the harder arms), at the part origin and
both ends: height p95 at most 1.0 mm, pitch p95 at most 0.2 deg, sideways p95 at most 12 mm, yaw p95 at most 1.7 deg,
acceptance at least 95 percent, and zero wrong clusters. Any failure is reported with the weak direction and the
remedy list in order (dense association, 3 to 5 frames, adding the head camera depth to the same fit, finger contact
as a constraint). Only the first remedy is tested first.

## Creep (pre-registered)

- Truth creep: the part origin displacement in the wrist frame per second, from the trajectory qpos in the settled
  window (seed 9312).
- Repeated estimates every 0.5 s on the same window, with the fixed grasp-time prior and with a causal prior (the last
  accepted estimate). Report whether the estimate's track follows the truth displacement, as the difference in
  displacement over 0.5 s, and the residual drift.

## Amendment 1 (2026-12-22 09:06 EST, before any scored output of the rerun)

A first collect run of seed 9312 was stopped after 45 log lines (about 4 instants of the first setting, not analysed).
A review (read-only) found the following problems in the script, which are corrected here and the run is restarted from
scratch:

1. The window start is clipped to the first hold-phase sample of the recording (phase "hold for visual check"). For seed
   9312 this moves the first instant from 10.9 s to 11.04 s (the phase starts at 11.04 s; 10.9 s lies in the turn trim),
   so seed 9312 has 7 instants (1 s spacing, 11.04 to 17.04 s), not 8. Seeds 7 and 9001 are clipped the same way (9001 would otherwise
   start in the withdraw phase).
2. The creep track uses the dense association (arm B). The sparse arm refuses at the hold, so the causal prior would
   never update.
3. Stereo depth is clamped at zero (far or sky pixels could otherwise give negative depth, which the sensor contract
   rejects).
4. The analysis reports per-frame wrong clusters (a frame that is wrong but averaged away is still counted), and it takes
   several row files.

Known and not changed: edge dropout uses np.roll, so a step at the image border creates a wrapped edge (border pixels
only); the edge set is the step pixels plus their 4-neighbours, i.e. wider than "1 px" in one reading. The calibration
noise seed omits the calibration arm (it is shared across the association arms only). Library-prior arm, part and opening
pixel check, and world-to-rack alignment check are NOT done in this entry.

## Results

(Results are appended below this line after the study has been run.)
Results written 2026-12-22 (after the scored run; development; gate not met). Data: 3 seeds, 15 settled instants (seed 9312
7 instants at 1 s; seeds 7 and 9001 4 instants each; the amended window starts at the first hold-phase sample), 5 frames
per instant, 2 noise arms, 3 calibration arms, 2 association arms. Numbers are p50 / p95 / max over the 15 instants
(fused over the first k frames unless stated). Errors are |mm| or |deg|. Positions are at the part origin; "end" points
are the CAD extremes along the longest principal axis. "Rack" = world-aligned directions (x lengthways, y sideways,
z height), an assumption that the world frame is aligned with the rack. Pitch = world y rotation, yaw = world z.

### Acceptance and wrong clusters (wrong = accepted, > 5 mm at origin or > 3 deg)

| arm | 5 frames: accepted | wrong (fused) | wrong frames / frames |
|---|---|---|---|
| sparse (A), N0 C0 | 4 / 15 | 0 | 0 / 6 |
| sparse (A), N1 C0 | 7 / 15 | 0 | 0 / 18 |
| sparse (A), N1 C2 | 7 / 15 | 1 | 3 / 17 |
| dense (B), N0 C0 | 15 / 15 | 0 | 1 / 75 |
| dense (B), N0 C1 | 15 / 15 | 0 | 1 / 75 |
| dense (B), N0 C2 | 15 / 15 | 6 | 31 / 75 |
| dense (B), N1 C0 | 15 / 15 | 0 | 1 / 75 |
| dense (B), N1 C1 | 15 / 15 | 0 | 0 / 75 |
| dense (B), N1 C2 | 15 / 15 | 7 | 32 / 75 |

The sparse arm's refusal reason is "low explanation" for almost every frame (69 of 75 at N0 C0). Refusals of the dense arm: none.

### Error, dense arm, 5 frames, stereo noise N1 (rack directions in mm; rotation in deg)

| calibration | origin x (lengthways) | origin y (sideways) | origin z (height) | world pitch (y) | world yaw (z) |
|---|---|---|---|---|---|
| C0 (run calibration, median QA 0.65 mm) | 0.54 / 0.82 / 0.85 | 0.61 / 1.54 / 1.96 | 1.30 / 1.49 / 1.58 | 0.19 / 0.50 / 0.54 | 0.08 / 0.39 / 0.46 |
| C1 (+0.1 deg / 1 mm) | 0.98 / 1.78 / 1.82 | 0.80 / 2.02 / 2.10 | 1.67 / 2.14 / 2.16 | 0.20 / 0.43 / 0.63 | 0.16 / 0.27 / 0.27 |
| C2 (+0.5 deg / 3 mm) | 2.00 / 4.74 / 4.91 | 2.87 / 4.12 / 4.72 | 2.53 / 3.75 / 3.96 | 0.35 / 1.15 / 1.21 | 0.37 / 0.59 / 0.64 |

The part-end points and the part-frame components are in the scratch analysis (analysis_all.json); the ends show the same
pattern (end_hi rack z p95 1.42 at C0; end_hi part y p95 1.48). Rotation per part axis at C0 (p95): x 0.40, y 0.38, z 0.49 deg.

### Frames 1 / 3 / 5 (dense, N1, origin, rack directions, p95 mm)

| calibration | 1 frame x / y / z | 3 frames x / y / z | 5 frames x / y / z |
|---|---|---|---|
| C0 | 1.74 / 3.64 / 1.73 | 0.85 / 1.65 / 1.61 | 0.82 / 1.54 / 1.49 |
| C1 | 1.97 / 3.17 / 2.60 | 1.85 / 2.08 / 2.19 | 1.78 / 2.02 / 2.14 |
| C2 | 4.41 / 5.09 / 3.69 | 4.66 / 4.26 / 3.65 | 4.74 / 4.12 / 3.75 |

Fusion of frames narrows the sideways and lengthways spread but not the height: the height error is a bias (p50 1.3 mm at C0
at every frame count), not noise. The information-limited bound (below) confirms that the sensor noise alone is far smaller.

### Pass rule (N1 and C2, 5 frames, origin and both ends): NOT MET

Height p95 at C0 is 1.5 mm (limit 1.0); world pitch p95 is 0.5 deg (limit 0.2); sideways p95 is 1.5 mm (limit 12, met);
yaw p95 is 0.4 deg (limit 1.7, met); acceptance is 15 / 15 (met); wrong clusters at C2 are 7 / 15 (limit 0, not met).
The pitch and height limits fail at the run's own calibration, so the first remedy is needed: dense association is already
on (arm B), so the next remedies (3 to 5 frames, which only narrows the sideways error; head-camera depth in the same fit;
finger contact as a constraint) are not tested here.

### Information-limited covariance (point-to-plane Jacobian, seed 9312, 11.5 / 14 / 17 s)

About 53,700 of 110,000 CAD samples are visible at each instant. Treating them as independent 0.6 mm to stereo depth
samples gives a single-frame 1 sigma of about 0.01 mm (position) and 0.003 deg (rotation) in world directions. The weakest
translation direction is world z (height), (-0.20, 0.20, 0.96). The observed 1 to 2 mm errors are therefore not noise
limited: they are systematic (calibration, model and association errors; the estimator also uses stride 2 and 4000
points, so the independence assumption overstates the information).

### Creep (seed 9312, 11.54 to 17.54 s, 0.5 s steps, 3 frames per step, dense arm)

- Truth creep: 0.375 mm/s mean; 2.1 mm over the window; 0.19 mm per 0.5 s step.
- Fixed grasp-time prior: track error RMS 1.06 mm (max 1.58 mm on y); rotation track error RMS 0.62 deg.
- Causal prior (last accepted estimate): track error RMS 0.96 mm (max 1.78 mm on y); rotation RMS 0.71 deg.
- The repeated estimates follow the displacement in the sense that the estimate's change over the window tracks the truth
  change, but the per-step track error (about 1 mm) is larger than the per-step creep (0.19 mm). Per-step tracking is not
  resolved at this error level; the causal prior does not improve on the fixed prior.

### Prior and compute

- Prior (grasp-time registration mean) to truth, origin: 29.6 mm p50 and 35.0 mm max over 15 instants (seed 9312 alone 34.3
  mm p50). Rotation magnitude: 11.3 deg p50 and 12.1 deg max. The grasp-time prior is therefore far from the hold truth;
  this is measured, not explained (see the stance-study exchange; the static-offset question is open).
- Estimator compute per call, 900 calls in total: sparse arm 8.5 s wall (p95 10.6 s), 8.3 s CPU; dense arm 9.3 s wall (p95
  11.5 s), 9.1 s CPU. One process, OMP_NUM_THREADS=1, machine load 20 to 35 on 32 cores.

### Not done (stated)

- Encoder zeros (finger and arm) are not in the error budget. The library-prior arm, the part and opening pixel check, and
  the world-to-rack alignment check are not run. The 26 s record's truth fields were not used (no full state to render); the
  creep track uses the 25 fps trajectory. The remedy arms (consistent_estimate, head-camera depth, finger contact) are not
  run. Seed 9001 and seed 7 are at four instants each.
- The reviewer round was run once on the first version; the findings were fixed (window clip, dense creep, clamp, per-frame
  wrong counts, pairwise agreement, 4-frame age limit, tests). Module tests: 18 pass.

## Follow-up pre-registration (2026-12-22 11:38 EST, before any run of this section; development; gate not met)

Requested by the coordinator after the results above: (1) find the cause of the height bias (p50 1.3 mm at C0, all frame
counts), (2) state the capture range of the registration (the prior can be 15 deg and 45 mm off, per the coordinator's
pivot finding), (3) a default-off settle hook. The coordinator's note that the offset at the hold is a pivot about the
grip (seed 9312: 1 mm at the grip, 18 mm at the part origin at 18 s) is taken as given; it is not re-tested here.

### Bias cause tests (seed 9312, instants 11.54, 14.04, 17.04 s, one noise-free frame each, dense association)

- T0 baseline: noise-free depth, run calibration C0 (as in the results table).
- T1 true camera: noise-free depth, calibration X replaced by the render camera pose taken from the simulator model
  (evaluation-only diagnostic; the policy never has this). If T1 removes the bias, the run calibration is the cause.
- T2 true prior: as T1, prior replaced by the simulator truth (diagnostic only). If the bias disappears, the bias comes from
  the convergence from the 34 mm / 12 deg prior, not from the sensor chain.
- T3 principal point: as T1, with the intrinsics principal point shifted by +0.5 px in both axes (MuJoCo pixel-centre
  convention against the (w-1)/2 convention in inhand.intrinsics), by monkeypatching the intrinsics call in the test
  process only. Expected effect: lateral, not height; reported either way.
- Decision rule: a cause is named if removing it (T1, T2 or T3) reduces the rack-z origin p50 by at least 1.0 mm while
  leaving the wrong-cluster count at zero. No empirical constant is subtracted anywhere. Stereo clamp and sparse association
  are not in these tests (noise-free, and sparse refuses).
- Not tested here (stated in advance): CAD sheet thickness (outer against inner sheet) and asymmetric visibility; they are
  reported as candidates only, unless T1-T3 are all negative.

### Capture range (seed 9312, instant 14.04 s, noise-free frame, dense association, run calibration)

- Perturb the prior about its origin (the prior translation, i.e. the part origin in the wrist frame; this is NOT a grip pivot, which was not tested) by rotations of 5, 10, 15, 20 and 25 deg about each wrist axis, and
  by translations of 15, 30 and 45 mm along each wrist axis. 24 perturbations in total.
- Capture range = the largest perturbation level (rotation deg, translation mm, per axis) for which the estimate is accepted
  and within 5 mm origin and 3 deg of the truth. Reported per axis and in the combined sense.

### Fast variant (cycle time)

- estimate_in_hand(..., fast=True) (same decisions by its docstring): on the T1 frames, compare the decision and the pose with
  the reference path, and the wall time per call. Report what a cheaper setting costs in accuracy, if any.

### Settle hook

- trimstack/raised_inhand.py: settle_hook(option, ...) returns None without any call when option is not 'wrist' (default off).
  With option 'wrist' it calls estimate(). insert_bench.py is not edited here (it is shared; the wiring needs the coordinator's
  go). Leakage test on the hook as on estimate().

Results of this section are appended below, after the runs.

### Results of the follow-up (2026-12-22, after the runs above; development; gate not met)

Script: validation/insert_tail_study/inhand_raised_bias.py (noise-free depth, dense association, seed 9312 hold). Rack
errors are estimate minus truth, mm, at the part origin.

**Bias cause (1), noise-free, three instants**

| arm | 11.54 s origin / rack z | 14.04 s origin / rack z | 17.04 s origin / rack z |
|---|---|---|---|
| T0 run calibration C0 | 2.22 / -1.88 | 2.13 / -1.83 | 1.88 / -1.70 |
| T1 true camera (diagnostic) | 0.10 / +0.02 | 1.07 / -0.48 | 0.18 / -0.02 |
| T2 true camera and true prior (diagnostic) | 0.10 / +0.02 | 1.07 / -0.48 | 0.18 / -0.02 |
| T3 principal point +0.5 px (with C0; DEVIATION: pre-registered as with the true camera, run with the run calibration, so it compares the principal point alone against T0) | 3.65 / -2.85 | 1.86 / -1.63 | 2.39 / -2.07 |

- Cause named: the run's wrist-to-camera calibration X. Replacing it with the render camera pose removes the rack-z bias at
  all three instants (-1.8 to -1.9 mm becomes 0.0 to -0.5 mm), which passes the registered decision rule (at least 1.0 mm
  reduction, zero wrong clusters).
- Not the cause: the principal point (+0.5 px) makes the origin error larger at two of three instants and does not change
  the height sign. The prior is not the cause: with the true camera, the true prior and the 34 mm prior give identical poses
  (T1 and T2 agree to the digit), so the registration does not depend on the prior from 34 mm away here.
- Not corrected: the calibration itself. Correcting it needs a new wrist-camera calibration with poses that cover the raised
  posture (the QA median of 0.65 mm is over the calibration's own poses and does not show this posture's bias). That is a new
  calibration run in simulation, not a constant subtraction, and it was not run. So step (2), the repeat of the table, is NOT
  run; no corrected result is reported.
- Residual with the true camera: origin 0.1 to 1.1 mm, not explained here (candidates: CAD sheet thickness, asymmetric
  visibility; both untested).

**Capture range (2), noise-free frame at 14.04 s, perturbed prior (24 cases; baseline origin 2.13 mm, prior 34.3 mm off)**

- Translation along each wrist axis: 15, 30 and 45 mm all registered, origin 2.13 mm each (the prior then 27 to 72 mm from truth).
- Rotation about wrist x: 5, 10, 15 deg fine (2.13 mm); 20 deg 4.46 mm (2.5 deg); 25 deg 7.37 mm (5.1 deg, outside 5 mm / 3 deg).
- Rotation about wrist y: 5 deg 7.37 mm (outside); 10 deg refused (ambiguous fit); 15 and 20 deg 4.46 mm (in); 25 deg 2.13 mm (in). Non-monotonic.
- Rotation about wrist z: 5 deg fine; 10 deg 7.37 mm (outside); 15 deg 4.46 mm (in); 20 and 25 deg refused (low explanation).
- Capture range, as registered: translation 45 mm along each axis; rotation about x up to 20 deg (4.5 mm, 2.5 deg, inside the limit); about y 15 and 20 deg (25 deg also in, but 5 and 10 deg out or refused); about z only 5 deg is inside, 10 deg is out and 15 deg is inside at 4.5 mm, with 20 and 25 deg refused. No axis is reliable at 25 deg. The coordinator's 25 deg requirement is NOT met. The registration is not a monotone basin in rotation: the accept and error pattern changes with the axis and level.

**Fast variant (cycle time)**

- estimate_in_hand(..., fast=True) against the reference on the same three frames: same decision and identical pose on 3 of 3
  (agreement to 1e-9 m), wall 1.6 to 3.6 s against 11.8 to 12.6 s for the reference path. This is a speed-up of about 3 to 7 times
  at no measured accuracy cost on these frames (not tested on the 15-instant set).
- Cycle time per call on the reference path is 9 to 12 s wall here (one process, machine load 20 to 35), which is the cost the
  settle hook would pay per frame set of 4 or 5 frames (about 40 to 60 s on the reference path, about 6 to 15 s with fast=True).

**Settle hook (3)**

- FLAG COLLISION (coordinator decision needed): --settle-inhand off|wrist collides with the existing insert_bench flag with values standin|library (trimstack/insert_bench.py, around line 3987). Use another flag name or a merged choice list before wiring.
- Hook uses the reference (slow) path. fast=True gives the same decisions and poses on the three frames tested, about 3 to 7 times faster; the choice is for the coordinator before wiring.
- trimstack/raised_inhand.py: settle_hook(option, vroot, frames, prior, calibration, cad_file, now_s=None). Option 'off' or
  None returns None without any call; 'wrist' runs estimate(); other values raise. insert_bench.py is not edited: wiring
  --settle-inhand wrist into it needs the coordinator's go (the file is shared and was off limits in the original brief).
- Tests: 22 pass (unit and leakage tests, default-off and no-call check, option refusal).

## Follow-up 2 pre-registration (2026-12-22, before the runs; development; gate not met)

Confirmed first: three of the earlier capture cases were ACCEPTED (ok=True) and wrong (7.37 mm): rotation 25 deg about x,
5 deg about y, 10 deg about z. The statement "0 of 15 wrong" held only for the unperturbed grasp-time prior. This is a
silent wrong answer under a prior error of 25 deg and must be stated as such.

(1) Robustness, remedy (pre-registered): multi-start about the grip pivot G = [-175, -30, -3] mm in the part frame (the
policy's grasp-library grip point, a legitimate prior). Grip point in the wrist frame is prior @ G (grasp-time prior).
Starts per case: the case prior, then the case prior rotated about the grip point by 0 and by plus/minus 15 deg about each
wrist axis (7 starts). Each start is one estimator call (dense association, run calibration, frame N1, one frame).
Selection: the accepted start with the most inliers ("explained surface"). Refuse ("pivot_ambiguous") if another accepted
start with at least 90 percent of the best inliers differs from it by more than 2 mm or 1 deg.
Capture cases: the 24 perturbations of the capture test, now rotations about G (5 to 25 deg about each wrist axis) and
translations 15, 30, 45 mm along each axis; applied to the grasp-time prior of each of the 15 settled instants.
Register: accepted AND wrong (more than 5 mm or 3 deg from truth) must be 0 of all accepted outcomes. Refusals are reported.
Remedy compute: 15 instants x 24 cases x 7 starts = 2520 estimator calls.

(1b) Fast path (coordinator's condition): the fast variant is used for the remedy only if it gives the same decision and a pose
within 0.2 mm and 0.05 deg of the reference on all 15 instants (checked first on the grasp prior, frame N1).

(2) Calibration (offline, no calibration run): compare the run's X with the simulator's true camera (evaluation only):
translation and rotation error; the fraction of the 1.8 mm rack-z bias that this X error explains. Design: which poses the run
used (procedure of inhand_calibration.produce: 30 greedy poses, perturbation 0.8 rad around the S13 observation posture) and
their distance to the raised posture in joint space; then synthetic board observations (existing handeye_sim.simulate_board
and noise) with 5, 10 and 20 extra poses near the raised posture: the X error at the raised posture (the calibration's
truth error). Hand over the design with runs and duration; no calibration run is started.

(3) Residual with the true camera: only if (1) and (2) are done. Not planned in this entry.

## Follow-up 2b pre-registration (2026-12-22 13:40, before any new scoring)

Result of the registered remedy (rule R0: refuse when another accepted start with at least 90 percent of the best inliers is
more than 2 mm or 1 deg away), fast path, 360 cases (15 instants x 24): accepted 116 (32 percent), wrong accepted 1 (seed
9001, rotz 20 deg about G, one start of seven accepted, 9.4 mm / 6.3 deg). Refused 244, all "pivot_ambiguous".
Diagnosis on seed 9312 (stored solutions, evaluation only): the competing solutions of the refused cases lie 1 to 4 mm and
1 to 2 deg from the chosen one, both with about 4000 inliers (the subsample cap), both 1 to 8.5 mm from truth. So R0 compares
the end points of one flat minimum, not two solutions. The inlier count saturates at the 4000-point cap and cannot rank them.

Rule R1 (to be scored once, with the limits): the estimator's truth-free refinement, refine_clusters (dense point-to-plane
from each start to convergence, merge within 1 mm and 0.5 deg, choose by tight-band support with the margin of 80 points).
It is applied to the 7 starts of each case. Accept only status 'single' (all starts merge to one solution) or 'picked';
refuse otherwise. Requirement check: a single accepted start is NOT accepted (at least 2 of 7 starts must refine to the
same solution, otherwise refuse 'lone_start').

Limits: 0 accepted wrong answers (more than 5 mm or 3 deg from truth) across all three seeds; at least 95 percent of the
capture cases accepted (of the 360). R1 is tuned on seed 9312 only (merge and margin constants fixed a priori as above, no
tuning on seeds 7 and 9001). Seeds 7 and 9001 are scored once, after R1 is frozen. The result is reported in full whether
it meets the limits or not.

## Follow-up 2b results (2026-12-22, development; fast path; N1 noise; 15 settled instants x 24 capture cases)

Registered remedy R0 (run unchanged, all 360 cases, fast path): accepted 116 of 360 (32 percent); accepted and wrong 1 (seed
9001, rotz 20 deg about G, one of seven starts accepted, origin 9.36 mm, 6.32 deg); refused 244, all "pivot_ambiguous".
Fast path versus reference on all 15 settled instants: same decision, pose within 0.2 mm and 0.05 deg (differences at 1e-13
deg; 0.0 mm). Fast wall time 0.7 to 3.5 s versus 7.7 to 12.5 s reference.

Diagnosis of the refusals (seed 9312, stored solutions, evaluation only): the competing solutions are 1 to 4 mm and 1 to 2 deg
from the chosen one, each with about 4000 inliers (the 4000-point subsample cap), each 1 to 8.5 mm from truth. The rule compared
end points of one flat minimum. Inliers saturate and cannot separate the solutions.

Rule R1 (registered above; frozen before scoring): dense refinement of each accepted start to convergence, clustering of the
refined solutions (merge 1 mm / 0.5 deg), accept only a cluster of at least two starts that beats any other two-start cluster by
80 support points; otherwise refuse ('lone_start', 'ambiguous').

| set | cases | accepted | wrong (>5 mm or >3 deg) | max origin mm | max deg | refused (lone_start) |
|---|---|---|---|---|---|---|
| seed 9312 (tuning) | 168 | 160 (95.2 %) | 0 | 2.08 | 0.25 | 8 |
| seed 7 (scored once) | 96 | 92 (95.8 %) | 0 | 2.05 | 0.26 | 4 |
| seed 9001 (scored once) | 96 | 93 (96.9 %) | 0 | 2.34 | 0.42 | 3 |
| all | 360 | 345 (95.8 %) | 0 | 2.34 | 0.42 | 15 |

Both registered limits are met on all seeds: 0 accepted wrong answers and at least 95 percent accepted. Caveats: the limits are
on the 2 mm-class capture errors of the settled instants with N1 noise, one frame per start; the remaining error is the
calibration bias of about 1.8 mm rack z (follow-up 1, not corrected here). The 360 cases use the grip pivot prior only (no
stance or grasp-library variation). The rule R1 uses the estimator's dense refinement and its support margin; the tuning seed
had no constant changes after registration.

Calibration design (item 2): the script is written (inhand_raised_calib.py) but was not run in this entry. No calibration run was
started and the 50 head-camera calibrations were not touched.

## Follow-up 2c correction and result (2026-12-22, after review a84f6ffd)

Review found two deviations in the first scored code (the table in 2b above is superseded for R1):
(a) a start whose dense refinement fails was skipped; the registered rule refuses ('start_failed').
(b) a lone cluster with equal or higher support was dropped before the margin test; the registered rule compares the winner with
every other cluster (margin 80 points); a winner with fewer than two member starts is refused ('lone_start').
Both are now corrected in inhand_raised_refine.py. The 2b figures (345 of 360 accepted) came from the uncorrected code and are
withdrawn. Seeds 7 and 9001 are no longer clean held-out seeds: they were scored under R0 and under the uncorrected R1.

Corrected R1 (registered rule), all 360 cases, fast path, N1:

| set | cases | accepted | wrong | max origin mm | max deg | refused |
|---|---|---|---|---|---|---|
| seed 9312 (tuning) | 168 | 160 (95.2 %) | 0 | 2.08 | 0.25 | lone_start 8 |
| seed 7 | 96 | 92 (95.8 %) | 0 | 2.05 | 0.26 | lone_start 4 |
| seed 9001 | 96 | 89 (92.7 %) | 0 | 2.34 | 0.42 | start_failed 4, lone_start 3 |
| all | 360 | 341 (94.7 %) | 0 | 2.34 | 0.42 | 19 |

Limits: 0 accepted wrong answers is met (0 of 341). The at-least-95 percent acceptance limit is NOT met (94.7 percent overall;
seed 9001 92.7 percent). The rule is not accepted as passing. No constant was changed after the correction.

Start values: the starts are the grasp-time prior (policy estimate, never truth) and the case perturbations about the grip pivot
G (synthetic, in the capture test). The grasp-time prior itself has a real 30 to 35 mm and about 11 deg error against truth (the
baseline case): it produced 0 wrong. Real non-synthetic start errors beyond the grasp prior were not tested.

Not done in this entry: images of the raised hold after the walk (no render of a post-walk frame was produced). Run time: the refine
run takes about 2 s per case (7 dense refinements) on this machine, including the frame render per instant (192 cases in about 6
minutes). Two known minor issues (review, non-blocking, not changed): the pivot start and the point crop use the grasp prior, not
the case prior, for translation cases; R1 does not apply the estimate_in_hand gates. The 360 cases share 15 frames and are not
independent (15 frame-level images).

## Follow-up 3 pre-registration (2026-12-22, before any new scoring; development; gate not met)

Scope set by the coordinator. Item 1 (images at the dock point): finished docked runs in the development stores whose
record holds the policy's own dock estimate (inhand_dock.json, written by the policy at dock_ready) and a trajectory. Eight
such runs were found (run labels kept in the local run index, not here). One further finished run has no dock estimate (its
approach timed out before dock; inhand_dock.json absent), so it cannot be tested with a policy start and is reported as not
testable.

Start value: the policy's stored dock estimate T_wrist_part (inhand_dock.json), never truth. The 7 remedy starts are the
start value and the six perturbations about G = [-175, -30, -3] mm (part frame), +/-15 deg about each wrist axis, as in the
capture test. Truth is used only to render the frame (the recorded state, qpos at the dock instant, with the part free joint in
the state) and to score.

Frame: rendered at the dock instant of each run (the policy's own dock time, nearest trajectory sample), stereo noise N1 with
the existing model; the run's own wrist calibration (inhand_calibration.json); the wrist root of the run.

Rule: R1 unchanged (refine_dense on each accepted start; clusters within 1 mm / 0.5 deg; margin 80 support points against every
other cluster; refuse start_failed, ambiguous, lone_start). Fast path (checked equal on the 15 earlier instants).

Limits (registered before scoring, same as follow-up 2c): 0 accepted wrong answers (more than 5 mm or 3 deg from truth); at least
95 percent accepted. The limits stay as they are. The eight runs carry one frame each (8 images).

Item 2 (refusals) is design only, from stored solutions: the direction of the difference between competing solutions in the
refused cases is reported (world z, wrist axes), and the view change that would separate them is named. No new estimator run for
item 2 in this entry.

Item 3: inhand_raised_calib.py is not run and is not rebuilt under another name. The 50 head-camera calibrations are not touched.

Resource rules: one process at a time, at most 2 threads per process, and only while less than 22 GB is available.

## Follow-up 3 results (2026-12-22, development; N1 noise; fast path)

Item 1 (dock images). Eight finished docked runs were listed. Only one holds an accepted policy dock estimate
(the policy's own in-hand estimate accepted at dock; the run that reached the dock and failed at placement). The other seven
were refused by the policy at dock ('ambiguous consistent clusters' or 'low explanation'), so they have no policy start and are
not testable under this rule. One further finished run has no dock estimate (its approach timed out) and is not testable.

Result for the one testable run (one image, N1): R1 accepted, 7 of 7 starts, origin error 1.80 mm, rotation 0.15 deg, not wrong.
The policy's own dock estimate for the same frame had 3.17 mm / 0.87 deg. One image is not a statistic; the 0-wrong and 95 percent
limits are not evaluated on one case.

Item 2 (refusals; design only, from the stored seed-9312 solutions; no estimator run). Among the refused cases, competitor
solutions within 10 mm of truth (276 pairs, each differing by at least 2 mm from the chosen solution, median 5.4 mm, max 9.8 mm)
differ mainly along one direction in the part frame, about (0.32, 0.62, 0.72). The first singular direction carries 91 percent of
the difference variance. So the refusals are a one-dimensional slide, not a set of unrelated minima. A second view resolves a slide
only if its depth constrains that direction. Proposed design (not run): from the dock posture, rotate the wrist 10 to 15 deg about
each wrist axis for a second frame; compute the point-to-plane information along the slide direction for each candidate (offline,
stored CAD and states); the candidate with the largest information along that direction is the one to test. Acceptance of the
two-view rule (per-image R1 plus agreement) is to be registered before any scoring.

Item 3: inhand_raised_calib.py was not run and not rebuilt under another name. The head-camera calibrations were not touched.

## Follow-up 3b pre-registration (2026-12-22, before rerun; corrects Follow-up 3 results)

The Follow-up 3 result above is withdrawn as incomplete. Review found: (a) the enumeration missed runs; (b) the noise seed was derived
from the run label, so one run was a single draw; (c) a refused dock estimate crashed the batch.

Selection rule (registered now): every run directory in the development stores that holds a dock record (inhand_dock.json)
with in_hand.ok true, a trajectory and a dock frame. States (review or error) are recorded but do not exclude a run, because all
such runs reached the dock. Enumeration: 78 dock records, 35 accepted, all 35 have trajectory and frame.

Draws: each image is rendered with 3 numeric noise draws (seeds 1001, 1002, 1003, N1 model, same frame instant). Each draw is one
measurement. Reported per image: acceptance fraction over draws and errors; per run and overall.

Start value unchanged: the policy's stored dock estimate. Refused dock records are recorded as no_policy_start and skipped.
Limits stay as registered in Follow-up 2c: 0 accepted wrong answers and at least 95 percent accepted, now over measurements.
Known limit: the trajectory is sampled at 25 fps, so the rendered state is the nearest sample (up to 20 ms from the policy's dock
time). This is reported, not corrected.

## Follow-up 3b results (2026-12-22, development; N1; 3 numeric draws per image; fast path)

Selected runs: 35 dock records with an accepted policy estimate (of 78 dock records). Each image rendered with draws 1001, 1002,
1003 at the nearest trajectory sample to the policy's dock time. Start value: the policy's stored dock estimate. Rule R1 unchanged.

Measurements: 105. Accepted 83 (79.0 %). Refused 22, all 'lone_start' (no two starts agreed). Accepted and wrong: 0 of 83.
Accepted errors: p50 origin 1.88 mm, max 2.17 mm, max rotation 0.31 deg. Images: 35; accepted on all three draws 13; at least one
draw refused 22.

Limits (registered): 0 accepted wrong answers is met; at least 95 percent accepted is NOT met (79.0 %). The Follow-up 3 result above
(one run, seven of seven) is withdrawn as a single draw. Known limits: the state is the nearest 25 fps sample (up to 20 ms from the
policy's dock time); the policy's frame used another noise draw; the starts surround an accepted estimate, so this does not test
recovery from a bad prior. No run identifiers are recorded here.

## Follow-up 3c pre-registration (2026-12-22, before any new scoring)

Facts checked before registering (stored records, no new estimator run):
- Follow-up 3b: 22 images had exactly one refused draw; 13 had none; none refused all three draws (verified).
- The 35 selected runs come from 6 seeds, 1 slot, 2 distinct grasp poses: 7 distinct (seed, slot, grasp) groups. Results are
  therefore reported over the 7 groups (and over the 35 images as a secondary count), never over draws.
- Classification of the 78 dock records (43 refused by the policy): part lost per the audit (carry.lost_part) 4 (no consistent
  registration 2, no visible surface 2); ambiguous consistent clusters 24; low explanation 15 (of which 2 have no dock frame
  recorded: test configuration); no estimator error class appears.
- Library in-hand pose (the carry event 'inhand' with source library): pos in metres, quat in xyzw. On one accepted run it lies
  43 mm and 15.1 deg from the dock estimate, inside the drift range.

Condition A (retry). For each of the 35 selected images, up to three new frames with noise seeds 1011, 1012, 1013 in that order;
the start is the policy's stored dock estimate; R1 unchanged; the first accepted frame counts; an image with no accepted frame is
refused. Pass: at least 95 percent of the 35 images accepted AND 0 accepted wrong (more than 5 mm or 3 deg from truth). The
interval is reported over the 7 distinct groups.

Condition B (fixed pattern, same size). As condition A, but every frame of an image carries a fixed depth bias of +0.6 mm on valid
pixels (the per-frame noise sigma, constant across that image's frames), with noise seeds 1014, 1015, 1016. Pass as in A.

Condition C (library start for part-held refusals). For the 39 part-held refusals (24 ambiguous, 15 low explanation), the frame is
the same dock render as the policy's test (noise seed 1001); the start is the library in-hand pose (pos, quat xyzw) and the six
perturbations of 15 deg about the grip pivot G, as in the remedy (7 starts). R1 unchanged. Pass: at least 95 percent accepted AND 0
accepted wrong. Truth is used only for scoring. Reported over the distinct groups.

Limits: the fallback is the two-view design (Follow-up 3, design only) if A and B both fail. Nothing here changes calibration.
One process, 2 threads.

## Follow-up 3c results (2026-12-22; development; R1 unchanged; registered above)

Condition A (retry, noise seeds 1011 to 1013, first accepted frame counts): 35 of 35 images accepted (100 %); 29 on the first new
frame, 6 on the second, none needed a third; accepted and wrong 0; worst 2.17 mm / 0.26 deg. Over the 7 distinct (seed, slot,
grasp) groups: all 7 accepted. The exact 95 % lower bound for 7 of 7 groups is about 59 %, so 7 groups cannot establish the 95 %
limit on their own; the result is reported as all images accepted in all groups, not as a confirmed rate.

Condition B (fixed +0.6 mm depth bias on valid pixels, constant per image; noise seeds 1014 to 1016): 35 of 35 accepted on the
first frame; accepted and wrong 0; worst 2.36 mm / 0.34 deg. The bias is only the per-frame noise scale, so this tests the
constant-error direction weakly; a larger bias was not registered and is not tested.

[WITHDRAWN: computed with the wrong quaternion order (xyzw); see the amendment and the corrected result below.] Condition C (library start for the 39 part-held refusals, one frame, noise seed 1001): 0 of 39 accepted; every case
'no_accepted_start'. The recorded library in-hand pose is 42 to 48 mm from truth in 38 cases (inside the drift range) but its
rotation is 135 to 139 deg from truth in 37 of 39 cases (one case 64 deg; one outlier 1.3 m). The estimator refuses all seven
starts with 'weak CAD match' or 'low explanation'. Checked: the convention 'quat as xyzw' fits the accepted run (15 deg from its
dock estimate); transposed rotations and wxyz do not fit the refusals (109 to 137 deg). So the library pose does not describe the
in-hand pose of these refusals as recorded. The library start route is not usable for these cases; its cause is not established
here (the part may have been re-grasped or the library frame differs). Not tested further in this entry.

Refusal classes (78 dock records, 43 refused): part lost per audit 4; ambiguous consistent clusters 24; low explanation 15 (2 of
them without a stored dock frame); estimator error class none.

Run identifiers are not recorded here (see the local run index). No calibration run; the 50 head-camera calibrations untouched.

## Follow-up 3c amendment (2026-12-22, before the condition C rerun)

Error found by review (a7ac77ad): the library in-hand quaternion is wxyz (MuJoCo order, written by carry_plan.inhand_from_library
with mju_mat2Quat), not xyzw. The earlier claim that xyzw fits the accepted run was a misreading (the 15 deg fit was a coincidence
of that run's frame). With wxyz, 38 of 43 refused runs are 13.6 to 16.0 deg from truth, not 136 to 139 deg. Condition C is
therefore re-run on the same 39 part-held refusals with the wxyz convention, same frame (seed 1001), same starts, same R1, same
criteria. The earlier 0 of 39 is withdrawn as an invalid-convention result. Conditions A and B used the dock estimate and are not
affected. The statement that wxyz does not fit is withdrawn.

Lib mode now rejects a nonzero bias (it was recorded but ignored before).

Condition C, corrected (quaternion wxyz, same 39 refusals, frame seed 1001, same starts and R1; scored after the amendment):
37 of 39 accepted (94.9 %); 2 accepted and WRONG; 2 refused 'lone_start'. The pass rule (at least 95 % accepted AND 0 wrong) is
NOT met: 94.9 % is below 95 % and there are 2 wrong accepted answers.
- Wrong 1: the library pose 1.28 m from truth. The estimator accepted a pose 1.27 m from truth: the output lies within the
  120 mm prior gate of the library start (the gate measures distance from the prior, not from truth), so the gate does not catch
  it. The audit records this part as not lost; the library pose for this record is not a valid start. A library start more than
  the gate away from truth can be silently accepted.
- Wrong 2: a library pose 46 mm from truth; the accepted pose is 5.5 mm and 2.5 deg from truth (5 mm limit).
- The other 35 accepted cases: origin within 2.27 mm and rotation within 0.38 deg of truth.
Conclusion: the library start route (condition C) does not meet the registered limits. The gate alone is not a safeguard against
a start far outside capture; a validity check on the start (for example, a library pose versus the policy's own grasp record) is
needed before R1 is trusted on library starts.

## Correction 2026-12-22 (slot error in the condition C scoring; supersedes the wrong-case statements of the amendment)

What was wrong. The study scripts fix the part to slot S15 (inhand_raised_study: SLOT, PART_BODY). The one refusal from another
slot (a run whose config slot is S13, not lost per audit, 'low explanation') was therefore scored, and its CAD was taken, from the
S15 part that stayed in the rack, 1.27 m away. Condition C's first 'wrong' case (1.28 m, accepted) was this artifact. The statement
"a library start 1.28 m off is silently accepted" is WITHDRAWN.

What was done. inhand_raised_retry.py now takes the part slot from the run's config, uses its CAD and its part body (part_<slot>)
for truth and scoring, and asserts that a part-held run (audit carry.lost_part false) has the wrist within 0.6 m of its part
(otherwise it stops). The S13 run was re-scored: wrist-to-part 0.33 m (assert passed); library start 46.9 mm from truth; R1
accepted 4 of 7 starts; origin 1.61 mm, rotation 0.25 deg; not wrong.

Condition C after correction (39 part-held refusals, frame seed 1001, same starts and R1): 37 of 39 accepted (94.9 %); accepted and
wrong 1 (the S15 case at 5.5 mm / 2.5 deg, correctly scored); 2 lone_start. The pass rule (at least 95 % AND 0 wrong) is NOT met.
The remaining wrong case is 5.5 mm from a 5 mm limit with a 46 mm library start; this is weak evidence for a validity check on
library starts, so no further claim is made.

Other results and slots. Checked from the run records: all 36 accepted dock runs (the 35 of the Follow-up 3b selection plus one run
recorded later, ctl-s9312-off, not in any test) have config slot S15 and order source S15; all 38 part-held refusals other than the
S13 case are S15. The retry results (conditions A and B) and the Follow-up 3b selection therefore used only S15 runs. The S13 case
was used only in condition C; its earlier 'wrong' score and the 136 to 139 deg rotation diagnostics that included it are withdrawn.
The earlier 3c paragraph on rotation offsets is valid for the 38 S15 runs only. The 3b selection list was frozen at 35; the later
36th run is recorded here and is not in the 3b or 3c result counts.

Retry rule in policy code. Not present. The only in-hand hook is raised_inhand.settle_hook (options off and wrist), default off and
not wired to insert_bench. Smallest proposal (not built): a third option 'retry' that takes frames in order, runs estimate_in_hand
with the R1 rule per frame, and returns the first accepted frame, at most three frames, default off.

Review fixes (same day). Reading audit.json no longer crashes runs without an audit (five accepted runs have none): a run is
treated as part-held unless the audit says lost_part true, and the 0.6 m check then applies. The grip pivot G used for starts is the
same for S13 and S15 (both part1); it is not checked for other parts and is a limit of the start construction.

## Follow-up 4 (2026-12-22): option 'retry' built offline (not wired)

Built in trimstack/raised_inhand.py: settle_hook option 'retry' (SETTLE_OPTIONS off, wrist, retry). Frames are live wrist_cam frames in
order, each (t, depth, joints, joint_rate_rad_s), the rate being the largest arm encoder rate. At most three frames are tried. A frame is
tried only if its rate is at most 0.02 rad/s (REST_RAD_S). Each tried frame runs rule R1 (seven starts: the last accepted estimate and six
15 deg rotations about the grip pivot; fast estimator path; dense refinement; cluster rule with margin 80 and two members). The first
accepted frame counts if its pose is within 60 mm and 25 deg of the last accepted estimate and the part surface is visible (at least
the estimator's point gate of 150 points near the prior). After three refusals the outcome is 'in-hand pose unknown' with no pose and no
insertion. Every try is logged with its time and reason. The off path is unchanged (returns None without any call; test kept).
Start value: the policy's last accepted estimate (the dock estimate), never a library pose. No truth, no simulator, no stored state.

Tests: 41 unit tests pass (one replay test is skipped unless TRIM_REPLAY_DIR is set). Replay is deterministic on recorded frames; the
rest-frame replay registers on the first try, 2.0 mm and 0.7 deg from the dock estimate, with a covariance (diagonal 2e-6 to 2e-5); the
moving-frame replay is refused by the rest gate.

CORRECTION of the earlier retry statement. The encoder rate at the dock instant of the 36 accepted dock records (the 35 plus one
later record) is at or below 0.02 rad/s in only 9 records; the other 27 are moving (0.14 or about 2.1 rad/s). So the images behind
conditions A and B were NOT taken at rest. The rest gate did not exist then.

What the 35 images support (answer to item 3). They show that R1 with the dock estimate as start and the 60/25 sanity check accepts
the policy's own dock frames within about 2.3 mm of their estimates. They do not support any at-rest claim, any false-accept rate, or
the 95 % limit on a rest-only sample. For a rest-only claim a new set of at-rest frames is needed; the 9 at-rest records are too few.

Insertion interface (item 5). The result is a dict: ok, reason, pose (wrist-to-part 4x4, list), time_s (time stamp of the accepted
frame), tries_used, attempts (time and reason of each try), sanity_offset_mm and sanity_offset_deg, covariance (6x6, the estimator
covariance of the accepted start closest to the R1 pose; no fusion credit). Refusal: ok False, reason 'in-hand pose unknown', pose None.
Where the planner takes its in-hand pose today: (a) planning posture uses the library grasp pose (carry.py, the set_inhand call from
inhand_from_library, around the carry-plan block); (b) insertion uses self.inhand_est, set at the dock by estimate_in_hand (carry.py, the
dock in-hand block, around the line 'self.inhand_est = est'), read in the place block as est = self.inhand_est and passed as
est['T_wrist_part'] to tplace.plan_insert (around 'segs, rep = tplace.plan_insert').

Exact call (proposed, not wired; for the place block, replacing the read of self.inhand_est, after the hold and before the checks):

    from .raised_inhand import settle_hook
    r = settle_hook(INHAND_REMEASURE, self.root, live_frames, np.asarray(self.inhand_est['T_wrist_part'], float),
                    self.dock_inhand['calibration'], cad_path(self.root, self.slot), now_s=obs.t,
                    pivot_part_m=GRIP_PIVOT_PART_M)
    est = dict(ok=r['ok'], T_wrist_part=r['pose'], reason=r['reason'], time_s=r['time_s'], covariance=r.get('covariance'))

where INHAND_REMEASURE is 'off' by default and 'retry' when enabled; live_frames is a list of up to three (t, obs.wrist_depth, obs.joints,
joint_rate) captured from the live stream while the hand is at rest (the joint rate is the largest arm encoder difference over the frame
interval, computed by the caller); GRIP_PIVOT_PART_M is the grip point of the grasp library for the part (for part1 the value used by the
study is [-0.175, -0.030, -0.003] m). No planner input other than the est dict changes; the posture planner keeps the library pose
until a separate decision. Nothing in carry.py was edited.

Open items: the live frame capture (three frames at rest with rates) is not written in the policy; it needs the caller. The grip pivot
is taken as the study's constant (part1 only). The default remains off.

## Follow-up 4b: first test of rule A on a new walk, prediction written before any run (2026-12-22)

Record: one walk (the newest record, not among the 78 dock records of the earlier selection). It docked at 54.0 s, phase 'Carry walk',
part in hand (audit: not lost), left arm folded in this walk. The policy's dock estimate was REFUSED ('ambiguous consistent clusters',
7 registered, cluster 5). Encoder rate at the dock instant: 0.081 rad/s (not at rest, above the 0.02 gate). Image pose: at the dock
instant (dock_ready), not in the raised hold. The 35 earlier images were also at the dock instant, but they were selected because the
policy ACCEPTED their dock estimate; this walk was selected because the policy refused it. The comparison is therefore not fair on
selection, and the 35 images do not describe refused docks.

Rule A as registered needs a start: the policy's last accepted estimate. This walk has none (the dock estimate was refused). So rule A
cannot be run unchanged on it, and no run is made here. Predictions, written before any run:
- P1 (certain by construction): rule A cannot start; any run would need a start the policy does not have.
- P2 (if the library pose were used as a start, which is not rule A): refused or wrong, as for the 39 part-held refusals in Follow-up 3c,
  because the library start is not a valid start without a check. Low confidence; no run.
- P3 (retry gate at this instant): refused as 'not at rest' at 0.081 rad/s, so the rest gate would prevent any frame from being used here
  until the hand is still.
Finger contact with the folded left arm is a possible new class; not tested here.
