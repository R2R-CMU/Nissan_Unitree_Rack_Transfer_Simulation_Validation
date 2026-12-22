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
