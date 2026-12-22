# Hold-state fusion: leg odometry, rack-camera tracking, and the hand change (39bv)

Development; offline; simulation only. No engine run, no insert_bench run, no head_cal_study run. No pass claimed; gate pending. One recorded hold is a development fit; the two other records are test records; one seed is not a reliability figure. Every error figure is labelled development unless a line says otherwise. Sensor errors marked ASSUMED are not measured on this robot.

## 39bv. Pre-registration: fusion of the planted-foot leg estimate with the rack camera (written by `date` at the heading time, before any estimator, study or error number of this entry)

### Question

Can the hand's change relative to the destination rack over a 4.3 s window, starting in 0 to 5 s of the hold, be held to p95 at most 1.0 mm (norm and per axis) and yaw change p95 at most 0.25 deg, under ASSUMED sensor errors, at 100 Hz with a small delay? Inputs are policy-side only. Target is registered in this entry and not loosened. Statistics per arm and record: median, p95 and max per axis and norm; rotation; coverage (excluded windows, refused frames, longest gap) next to every error.

### Records and roles (paths are in the scratch area; the repository holds no store names)

- Dev record (development only, may be read for design, tuning of R and Q, and the rank check): the hold run with the policy log, seed 9312, the 20 s hold without correction. Cached for this study from the policy log (100 Hz rows, raise and hold).
- Camera dev runs: the review-fixed 39bq camera study outputs (head and wrist, seed 9312 hold), used for the dev statistics only.
- Test record 1 and test record 2: the 10 s hold runs with correction (larger body motion). NOT opened, cached or rendered until the freeze commit named below. Truth rows are used only to score; the estimator never reads them.

### Estimator F (the fused path; default off; reusable for any rack CAD)

1. Leg estimate: `trimstack/planted_base.py` variant V3 (PLANTED_VARIANTS['V3']: no foot-pair yaw, smooth contact weight 2 mm, right-foot load share), from policy-side leg, waist and IMU quaternion only. Output T_leg(t) (pelvis pose in the leg frame), 100 Hz.
2. Odom-to-rack offset T_off (6 DoF): the state of an error-state EKF. Initialised causally from the key frame: the key base pose from the camera key frame (rack_register.register_base on the head, 3 frames at hold start) gives T_off(t0) with T_off(t0) T_leg(t0) = T_key. The key frame is not a leg quantity: it is the only absolute reference.
3. Gyro yaw-rate bias b (1 state): the leg yaw is integrated from the IMU; a yaw-rate bias enters as yaw_off(t) = yaw_off(t0) + b (t - t0). b is observable from camera yaw over the hold lever arm. Initial b = 0, sigma 0.1 deg/s (prior, ASSUMED).
4. Measurement: the camera hand pose in the rack frame (from the camera estimator; per-frame hand pose T_hand_cam, 10 Hz), stamped at exposure t_e. The prediction at t_e is T_pred = T_off(t_e) T_leg(t_e) H(t_e), where H(t_e) is the hand in the base frame from the sensed right-arm and waist encoders (nominal kinematics). Innovation: position (3) and rotation vector (3).
5. Delay handling (fixed-lag buffer): the leg poses, the offset state and its covariance are buffered at 100 Hz. A measurement is released at t_e + D, with D = 0.10 s fixed (one camera frame; ASSUMED camera-to-estimator latency) plus a stated compute time C = 0.02 s (ASSUMED; measured times are not used). At release the update is applied to the offset at t_e from the buffer, and the correction is carried forward to the current time (the offset is a random walk, so the carried correction is exact for the state dynamics used).
6. Process model: offset translation random walk with spectral density q_p = 2.5 mm^2/s per axis (from the 39bu truth floor: 7 mm over 20 s; ASSUMED from that floor, not from a sensor); offset yaw and roll/pitch random walk density q_r = (0.01 deg)^2/s; yaw bias b random walk density q_b = (0.002 deg/s)^2/s.
7. Measurement noise R: per axis position variance (s_p)^2 and rotation variance (s_r)^2, with s_p and s_r fixed on the dev record by the rule: s = sd of the camera error in the dev run, multiplied by sqrt(1 + 2 sum of lag-1 to lag-k autocorrelations) of that error (k up to 5), so that correlated camera error is not treated as independent. Values are written in the freeze commit. If the error is pose-correlated, the result is reported as such: averaging will not give sqrt(N).
8. Gates (applied in this order; each rejection is counted with its reason):
   a. Key missing: no output until the key is accepted. If the key is refused, the draw reports 'key_refused', is kept in the counts, and contributes no windows. Nothing is dropped silently.
   b. Absolute innovation cap: position innovation norm at most 10 mm and rotation at most 1 deg (both from the registered arm error budget, not from the truth).
   c. Mahalanobis: d^2 = r^T S^-1 r at most chi2(6, 0.999) = 22.5, with S = H P H^T + R.
   d. Cumulative offset bound: translation of T_off relative to its key value at most D_max = pitch/2 = 70.5 mm, where the pitch 141 mm is a parameter read from the rack CAD (not hard-coded in the filter).
   e. Sustained rejection: if 10 consecutive measurements (1.0 s) are rejected, the output is flagged 'invalid' and the offset covariance is inflated, but nothing is re-accepted silently. Re-acquisition is a separate, not built, rule.
9. What the gates are designed to catch: single-frame spikes up to 44 mm (cap 8 and 6), the 141 mm alias (cap 8, bound d), a walk of 30 mm steps (each step is compared with the leg-predicted pose, not with the last accepted camera pose, so the walk cannot re-anchor itself; the cumulative bound d stops a slow walk).
10. What the gates do NOT catch (to be shown in the results, not assumed away): (i) an alias already present in the key frame (the gates are relative; the key's own alias test is the only guard; the commanded-stand prior is noted but not tested here); (ii) a bias or drift smaller than the gate and the bound, e.g. up to 10 mm, which the offset state simply absorbs; (iii) foot slip of the leg estimate that looks like a camera fault in the other direction, handled only by the sustained-rejection flag; (iv) a common-mode camera error (mount) that is identical in every frame.
11. Encoder zeros: the arm chain from torso to hand is shared by both routes and is not observable by the fusion; leg zeros may appear as a low-rank linear term along excited leg motion. Pre-registered analysis (not a filter variant): the rank and smallest singular value of the Jacobian of the hand change over the 0 to 5 s windows with respect to the 12 leg zeros, on the dev record. Result on/off decides whether a leg-zero state is built. If the smallest singular value gives less than 0.2 mm of hand change per 0.2 deg of zero, the state is declared not observable and is not built.

### Arms (ASSUMED sensor errors, labelled)

Leg arms (leg estimator and gyro; 200 draws, seeds 39001 + k, the same draw seeds as the 39bu Monte Carlo):
- L0 ideal (no sensor error).
- L1 encoder zeros 0.2 deg (N(0, 0.2 deg) per joint, legs 12, waist 3, arm 7; the arm value enters the hand chain only) plus encoder noise 0.05 deg per sample.
- L2 L1 plus gyro yaw bias uniform in plus or minus 0.05 deg/s.

Camera arms (camera estimator, rendered and fitted per draw; 40 draws per arm, see the time note; the 39bq camera pipeline with new scenarios added in this pass; the old scenarios are not changed):
- C0 ideal (1 draw, deterministic).
- C1 depth noise only (the 39bq 'noise' model).
- C2 C1 plus encoder zeros 0.2 deg and encoder noise 0.05 deg on the waist and arm joints read by the camera (no leg zero is read by the camera chain).
- C3 C2 plus camera mount error 0.5 deg and 3 mm per axis (both cameras, uniform).
- C4 C2 plus camera mount error 0.1 deg and 1 mm per axis.
- Fused arms: each fused draw pairs camera draw k with leg draw k (k = 1 to 40). Leg and camera encoder draws are independent (not the same numbers), which is stated: the pairing is a stand-in for independent sensors.

Gyro yaw bias enters the leg estimate only (the camera uses roll and pitch from the IMU, not yaw). Camera arms therefore do not vary with the gyro arm.

Draw count note: 200 leg draws, 40 camera draws per arm. Camera time per draw was measured on the 39bq runs at about 20 s (1.9 s render, about 75 ms per fit, 3 s key); 200 camera draws for four arms is about 2.2 h with two processes. If the time allows after the freeze, the camera count is extended and the extension is appended, not replaced.

Reuse of fits across the encoder and gyro arms is NOT done: every camera draw is a full render and fit. The shortcut of right-multiplying a fitted pose by the mount error is not used.

### Scores (identical windows and grid for leg, camera and fused)

- Windows: start t0 in [0, 5] s of the hold, length 4.3 s, starts every 0.05 s, end inside the hold. Change error per window: e(t0 + 4.3) - e(t0), where e is estimate minus truth of the hand pose in the rack frame (hand position, and yaw about rack z for the yaw change). Median, p95 and max per axis and norm, rotation p95 in degrees.
- Coverage: excluded windows (no estimate at either end), refused frames by reason, longest gap, next to every number.
- Controller view: error at the current time, with the delay, for leg, camera and fused. Camera-only is stale by D + C.
- Absolute hand-to-rack error at hold start (the key frame), by arm, with the mount and zero terms, and the number of averaged frames (1 versus 3 at hold start).
- Error budget by source: depth noise, mounts, arm zeros, IMU roll and pitch, and gyro (leg). Calibration needed for 1.5 mm absolute: swept on the cheap leg-free path (key only), reported as a sensitivity, not as a gate.

### Freeze and test records

- The freeze is a commit that contains the estimator (trimstack/hold_fusion.py), the study and score scripts, the parameter table (all values above), and an appended section 39bv-F naming the commit. The test records are opened only after that commit.
- Any bug found after the freeze is disclosed in an appended section with both results kept.
- The dev record is used to choose s_p, s_r (rule 7) and the rank check. Nothing else is tuned on it after the freeze.

### Not claimed (this heading)

No pass and no gate decision. No engine change. No controller change. The verdict against the 1.0 mm and 0.25 deg target is reported per arm and per record, with coverage. Hand-eye or hand-to-camera calibration beyond the registered mounts is not in the arms.

### Renaming note (appended 2026-12-22 05:04 EST; no committed text edited)

This entry is renamed 39bx from now on: the ID 39bv is already used on another branch (hand-correction bounds run). The pre-registration above is unchanged in text and is the same entry under its new ID. Priority from the coordinator (no change of plan): with ideal sensors the planted estimate stayed within 0.94 mm of truth over 0 to 4.3 s on the corrected 80 mm record, so the camera's value lies in the sensor-error arms, foot slip and the absolute pose at hold start. If time is short, tasks 2 (encoder-zero arm) and 4 (absolute pose) take priority over the ideal arm.

### 39bx amendment 1 (appended 2026-12-22 05:08 EST; before any scoring; no committed text edited)

- Camera draws: 32 per camera arm (seeds 1 to 32), not 40. Reason: measured camera run time is about 18 s per run and the 161-run set (ideal plus four scenarios of 40 seeds) needs about 48 minutes on two processes, above the 40-minute budget. The score uses only seeds 1 to 32 by explicit file name. The queue that was started with 40 seeds (PIDs 889529 and 889530, writing to the cam2 folder) is not stopped and is not read beyond seed 32; its files for seeds 33 to 40 are excluded and are not scored.
- Key-frame refusals are reported per arm with reason (frames_disagree, too_few_frames, other), and a refused key counts as no estimate in the coverage, for the fused path and the camera-only path.
- Key-frame remedy (task 4), development record only: several frames before the hold are averaged for the key. This is not a fused-path change until it is pre-registered as one.
- Reproducibility of 39bq numbers after the edit of validation/insert_tail_study/rack_track_study.py: the new scenarios use a separate code path, and the old scenarios draw the same random numbers as before. Checked: the noise scenario, seed 1, re-run with the edited study, gives 200 of 200 identical per-frame errors (maximum difference 0.0 mm) and the same key result as the committed 39bq output. The mount scenarios were checked by reading the code only, not by a re-run.
