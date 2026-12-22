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

## 39bx-S1. Absolute hand-to-rack pose at hold start, from the stored development runs (written 2026-12-22 05:37 EST; development; offline; gate pending)

No new rendering and no estimator change. Source: the 161 camera runs of the development record (ideal: 1 run; four scenarios with 40 seeds each). Only seeds 1 to 32 of the four scenarios are registered for scoring (FUSION_NOTES amendment 1), so the figures below use 129 registered runs: ideal seed 1 plus 32 seeds for each of noise, encn, mount05n and mount01n. Seeds 33 to 40 are not used. The stored record holds the camera estimate minus truth of the hand (rack frame) per frame at 10 Hz, 201 frames per 20 s run; a refused key has no stored pose, so the error statistics are conditional on an accepted key.

Refused keys (of 32 registered seeds per arm; ideal has one run):

| arm | runs | key accepted | refused | refusal reasons (count) |
|---|---|---|---|---|
| ideal | 1 | 0 | 1 | no_converge 1 |
| noise | 32 | 27 | 5 | no_converge 2, no_match 1, frames_disagree 1, too_few_frames 1 |
| encn | 32 | 26 | 6 | no_converge 1, no_match 2, frames_disagree 2, too_few_frames 1 |
| mount05n | 32 | 24 | 8 | no_converge 1, no_match 3, frames_disagree 2, too_few_frames 2 |
| mount01n | 32 | 24 | 8 | no_converge 2, no_match 5, frames_disagree 1 |

Refusals in total: 28 of 129 (22 %). The ideal run (no sensor error) was refused with no_converge, so the ideal arm has no absolute number. This is a finding to be explained, not a sensor result.

Hand-to-rack position error at hold start, one frame (the first 10 Hz frame, t = 0), accepted keys only. Per axis: median and p95 and max of |error| (mm); norm (mm) median, p95, max:

| arm | n | |x| med / p95 / max | |y| med / p95 / max | |z| med / p95 / max | norm med / p95 / max |
|---|---|---|---|---|---|
| noise | 27 | 0.59 / 1.33 / 1.39 | 0.46 / 1.05 / 1.20 | 0.82 / 1.37 / 1.53 | 1.19 / 1.87 / 2.08 |
| encn | 26 | 0.74 / 2.13 / 2.61 | 0.35 / 1.00 / 1.26 | 0.69 / 2.30 / 2.40 | 1.33 / 3.07 / 3.74 |
| mount01n | 24 | 0.61 / 2.59 / 3.47 | 0.70 / 2.02 / 2.29 | 1.17 / 2.31 / 4.13 | 1.77 / 3.98 / 4.75 |
| mount05n | 24 | 2.25 / 4.98 / 7.74 | 1.65 / 2.54 / 3.24 | 1.35 / 4.29 / 5.30 | 3.63 / 6.26 / 8.63 |

Fraction of accepted keys within the absolute thresholds (one frame | mean of first three frames):

| arm | norm <= 1.0 mm | norm <= 1.5 mm |
|---|---|---|
| noise | 0.37 | 0.74 (three frames: 0.67 and 0.93) |
| encn | 0.38 | 0.54 (three frames: 0.35 and 0.65) |
| mount01n | 0.04 | 0.38 (three frames: 0.21 and 0.42) |
| mount05n | 0.04 | 0.08 (three frames: 0.00 and 0.04) |

One frame against averaging (first three and first five 10 Hz frames, mean of the frames, norm, median | p95 | max, mm): noise 0.60 | 1.72 | 1.84 (three) and 0.66 | 1.26 | 1.92 (five); encn 1.24 | 2.49 | 2.86 and 1.37 | 2.32 | 2.69; mount01n 1.69 | 2.82 | 3.41 and 1.73 | 2.88 | 3.37; mount05n 3.40 | 5.91 | 7.52 and 3.53 | 5.75 | 7.79. The one-frame figure is the single frame at t = 0, not the mean.

Averaging gain. The spread across frames of one run is the measure: the std of the three-frame mean over the std of one frame, per axis, is 0.65 to 0.73 for noise (0.58 would be fully independent frames), 0.74 to 0.95 for encn, 0.70 to 0.92 for mount01n and 0.84 to 0.99 for mount05n. So the frame-to-frame error is correlated: averaging three frames does not give sqrt(3). Under mount and zero errors (pose-correlated), averaging before the raise gives almost nothing; the stored frames do not allow a wrist-camera look or an averaged look after the raise to be tested.

Wrong-plate (141 mm) cases. None among the accepted keys: no accepted hold-start frame (first three frames) has an axis within 15 mm of 141 mm, and none has any |error| above 100 mm. Eleven refused keys carry the reason no_match (noise 1, encn 2, mount05n 3, mount01n 5). A refused key stores no pose, so whether any of them was a 141 mm alias cannot be read from the record. Over all 10 Hz frames of the hold (seeds 1 to 40, reported only for the gate design, not registered), the largest single-frame |error| is 51 mm, so isolated outlier frames of 20 to 50 mm exist inside a hold: this is the reason for the gates of 39bx item 8, not an absolute-pose result.

Reading for step 5 (not a conclusion yet): with these sensors the hold-start absolute error is about 1.2 to 1.8 mm median in the noise, encn and mount01n arms, and about 3.6 mm in the 0.5 deg mount arm; a 1.0 mm absolute target is met by fewer than half of the accepted keys even in the noise arm, and the 0.7 to 2.5 mm insertion gaps are not resolved by one absolute key in the encn and mount arms. The mount term dominates and is not reduced by averaging. Development figures only; gate pending.

## 39bx-F. Freeze and amendment 2 before any test record (written 2026-12-22 05:47 EST; development; offline; gate pending)

Freeze commit: fc242caf (estimator trimstack/hold_fusion.py, unit checks, study validation/insert_tail_study/hold_fusion_study.py). No test record has been rendered or scored at or before this commit. The dev record was used for the sigma rule (item 7) and the rank check (item 11) only, as registered.

Parameter table (as in the frozen code):

| parameter | value | source |
|---|---|---|
| chi2 gate (6 dof, 99.9 %) | 22.46 | item 8c |
| position innovation cap | 10 mm | item 8b |
| rotation innovation cap | 1 deg | item 8b |
| offset bound | pitch/2 = 70.5 mm, pitch 141 mm read as a parameter | item 8d |
| invalid after | 10 consecutive rejections, latched | item 8e, amendment 2 |
| invalid covariance inflation | offset block x100 (ASSUMED; no factor in 39bx) | amendment 2 |
| delay / compute | 0.10 s / 0.02 s (ASSUMED) | item 5 |
| process, offset translation | 2.5e-6 m^2/s per axis | item 6 |
| process, offset rotation | (0.01 deg)^2/s | item 6 |
| process, yaw-rate bias | (0.002 deg/s)^2/s | item 6 |
| initial sigmas | 3 mm, 0.3 deg, 0.1 deg/s | not in 39bx; set here |
| measurement sigma, position per axis | 0.531, 0.521, 4.141 mm | item 7 rule, noise arm seeds 1 to 32, inflated |
| measurement sigma, rotation per axis | 0.047, 0.058, 0.040 deg | item 7 rule, noise arm seeds 1 to 32, inflated |
| score windows | start 0 to 5 s every 0.05 s; length 4.3 s | amendment 2 (0.05 s, not 0.1 s) |
| causal start | no fused or camera-only output before 0.32 s of the hold | amendment 2 |

Amendment 2 (appended before test scoring; the dev ladder ran on the frozen code, the test records have not been run):

1. Policy-side encoders of the fused path (the waist and arm used in the hand-to-base chain and in the leg estimate) are the leg draw's own values. The camera chain's zeros are not added to the predictor, because the camera and leg draws are independent by design. Earlier the camera zeros overwrote the leg draw; that was a defect and is removed.
2. Output starts at 0.32 s of the hold (key frames at 0 to 0.2 s, plus 0.10 s delay and 0.02 s compute). Windows starting earlier have no estimate and are excluded and counted in coverage. The camera-only path has the same rule.
3. 'invalid' latches: a later accept does not clear it; the offset covariance is inflated once, and output ticks while invalid are excluded and counted (fused_invalid_ticks).
4. Window starts every 0.05 s (39bx item 9 says 0.05 s; the first study draft used 0.1 s and is not used).
5. Draws per camera arm: 32 (seeds 1 to 32), as amendment 1. Leg draws: 200 per leg arm.
6. Refusals are counted by reason per arm (key_refusal_reasons), and missing camera files are counted (draws_missing_files), not skipped silently.
7. A buffer miss is counted once (late_lookup), not also as a bound rejection.

Known limitations, not changed (disclosed): the gyro-bias rotation is about the rack origin, not the pelvis (a synthetic 0.05 deg/s test gave 0.24 mm peak at a 1 m lever; median key lever about 0.54 m); the sigma rule uses the standard deviation, which for the z axis is dominated by a few outlier frames (lag-1 autocorrelation 0.29; the z sd over the hold is 3.5 mm, the median per-time z sd about 0.6 mm), so the z sigma of 4.1 mm is a conservative choice of the pre-registered rule; the autocorrelation sum counts accepted rows, not time (11 of 27 draws have gaps); the fused path is not tested for the Mahalanobis, bound and invalid paths in unit tests (only in the study).

Test records (not yet scored): record A = planted-v2 hold 10 s (test_a), record B = planted-v3 bounds80 guard hold 10 s (test_b). Same draw scheme as the development record (ideal seed 1; noise, encn, mount05n, mount01n seeds 1 to 32). Rendering started after this freeze.

## 39bx-L. Development ladder (written 2026-12-22 05:59 EST; development record only; offline; gate pending; no pass claimed)

Code: the frozen commit 988428dc (estimator and study as frozen at fc242caf). Output: 200 leg draws per leg arm, 32 camera draws per camera arm (seeds 1 to 32; ideal seed 1). Window change error over 4.3 s, starts 0 to 5 s every 0.05 s, 0.32 s causal start. Per cell: median | p95 | max, mm (yaw deg, p95). Coverage is the fraction of windows with an estimate.

Leg only (planted V3; key aligned to truth, labelled comparator; change errors do not depend on the key):

| arm | draws | x p95 | y p95 | z p95 | norm median / p95 / max | yaw p95 | coverage |
|---|---|---|---|---|---|---|---|
| L0 ideal | 1 | 0.72 | 0.65 | 0.35 | 0.49 / 0.84 / 1.03 | 0.02 | 1.00 |
| L1 zeros 0.2 deg, enc noise | 200 | 2.01 | 2.06 | 0.98 | 1.27 / 2.66 / 7.63 | 0.35 | 1.00 |
| L2 L1 plus gyro bias 0.05 deg/s | 200 | 2.43 | 2.06 | 0.98 | 1.40 / 2.92 / 5.87 | 0.43 | 1.00 |

Camera only (zero-order hold of the released camera frame; no fusion):

| arm | key refused (of 32) | coverage | norm median / p95 / max | x p95 | y p95 | z p95 | yaw p95 |
|---|---|---|---|---|---|---|---|
| A1 noise | 5 | 0.79 | 6.28 / 16.39 / 27.88 | 13.95 | 9.19 | 4.73 | 2.64 |
| A2 encn | 6 | 0.76 | 6.40 / 16.34 / 26.33 | 13.91 | 9.05 | 5.09 | 2.64 |
| A4 mount05n | 8 | 0.70 | 6.44 / 16.53 / 33.74 | 13.88 | 9.07 | 5.10 | 2.62 |
| A5 mount01n | 8 | 0.70 | 6.43 / 16.92 / 34.49 | 14.01 | 9.02 | 5.14 | 2.61 |

Fused (filter with gates, 32 paired draws):

| arm | key refused | coverage | norm median / p95 / max | x p95 | y p95 | z p95 | yaw p95 | gate counts (accepted / pos / rot / maha) | invalid ticks |
|---|---|---|---|---|---|---|---|---|---|
| A0 ideal | 1 (no_converge) | 0 | none | none | none | none | none | none | 0 |
| A1 noise, L0 | 5 | 0.79 | 0.91 / 1.78 / 3.25 | 1.36 | 1.15 | 1.14 | 0.05 | 5238 / 109 / 0 / 9 | 0 |
| A2 encn, L1 | 6 | 0.47 | 1.53 / 3.50 / 8.38 | 2.57 | 1.97 | 2.28 | 0.47 | 2250 / 357 / 609 / 1938 | 18380 |
| A3 encn, L2 | 6 | 0.44 | 1.54 / 3.31 / 8.52 | 2.44 | 1.94 | 2.02 | 0.44 | 2262 / 402 / 601 / 1889 | 20278 |
| A4 mount05n, L2 | 8 | 0.51 | 1.61 / 3.56 / 10.31 | 2.48 | 2.16 | 2.56 | 0.45 | 2376 / 166 / 353 / 1862 | 12256 |
| A5 mount01n, L2 | 8 | 0.44 | 1.70 / 4.18 / 10.21 | 2.44 | 2.19 | 3.73 | 0.51 | 2270 / 331 / 334 / 1818 | 16622 |

Reading (development only):

1. No arm meets the 1.0 mm p95 norm or per-axis target. The closest is A1 (noise camera with ideal leg): norm p95 1.78 mm, per axis 1.36, 1.15, 1.14 mm; yaw p95 0.05 deg meets 0.25 deg. Leg only with the registered encoder errors does not meet it either (norm p95 2.7 to 2.9 mm).
2. The camera-only path is far off (p95 about 16 mm norm, outlier frames up to 34 mm and stale by 0.12 s). It is not a usable controller input on its own.
3. Fusion with encoder zeros in the camera chain (A2 to A5) loses about half of the windows: the Mahalanobis gate rejects about 1,800 to 1,900 measurements per arm, and the consecutive-rejection latch sets 'invalid' in most draws (12,000 to 20,000 invalid ticks). A1, with no zeros, has no invalid tick. This points to a model defect, not a tuning issue: the arm and waist zeros are the same physical encoder offsets for the camera chain and the policy chain, but the pairing with independent draws gives the camera and the predictor different zeros. The offset state cannot absorb a persistent, non-random disagreement, so the innovations stay biased and are rejected. The A2 to A5 fused numbers are therefore an artefact of the independence stand-in, and must not be read as the fused capability under encoder zeros. The correct model has one shared zero per joint (the same draw in both chains), which is a change of the arm definition and is NOT made here, because it would be an amendment of the registered arms after the dev ladder. It is reported for the test records as registered, and the shared-zero version is the next step to be pre-registered.
4. The latch behaves as written (no re-acceptance, invalid output excluded and counted). Its effect is the coverage loss in item 3.
5. Gate counts: the Mahalanobis gate (chi2 22.46) dominates the rejections; the 10 mm position cap and the 1 deg rotation cap reject little; the offset bound never fires (0 in all arms).

Correction to 39bx-F (appended in the same commit as this section): the test-record camera renders started at about 05:50 EST, before the freeze commit 988428dc was written. Rendering runs the camera study only and does not use the estimator; no test-record output has been scored, and none is scored before this section. The rendering start is therefore not a breach of the freeze, but the statement 'Rendering started after this freeze' in 39bx-F is wrong and is corrected here.

## 39bx-A3. Amendment 3 before any test scoring: shared zeros, windows 4 to 5.5 s, absolute look at 4 to 5 s (written 2026-12-22 06:21 EST; development; offline; gate pending)

Reason: the 39bx-L reading (item 3) showed that the independent-zero pairing is not the physical model. The coordinator's instruction is applied: one physical zero per joint, read by both chains.

1. Shared zeros (amendment 3a). In the fused path the waist (3) and arm (7) zeros used by the policy-side chain are the camera draw's zeros (the values the camera chain read, from the camera JSON). The leg draw keeps its own noise on those encoders (camera-side noise samples are not stored, so the two noise sequences remain independent, which is a stated stand-in). The 12 leg zeros stay the leg draw's own, since the camera chain does not read leg zeros (39bx item 11, rank check: not observable).
2. Windows (amendment 3b). Scored windows are unchanged: starts 0 to 5 s. In addition, starts 4 to 5.5 s are reported separately ('stats_late', 'coverage_late'), because the planned insertion starts after about 4 s of hold, when the body moves 6 to 15 mm in 4.3 s (coordinator's fact, from the stored trajectory; not re-derived here).
3. Absolute look at 4 to 5 s (amendment 3c). The absolute hand-to-rack error of a look averaged over the frames at 4.0 to 4.95 s, and of one frame at 4.5 s, from the stored development frames, seeds 1 to 32 (the same accepted keys as 39bx-S1). Not a fused result; the camera alone.

Results (development; the old independent-zero numbers of 39bx-L are kept, not replaced).

Shared-zero ladder (dev_ladder_shared, 200 leg draws not rerun; 32 camera draws; windows 0 to 5 s; mm):

| arm | refused | coverage | norm median / p95 | x p95 | y p95 | z p95 | yaw p95 deg | late 4 to 5.5 s: norm p95 | late x / y / z p95 | invalid ticks | Mahalanobis rejects |
|---|---|---|---|---|---|---|---|---|---|---|---|
| A1 noise, L0 | 5 | 0.79 | 0.91 / 1.78 | 1.36 | 1.15 | 1.14 | 0.05 | 1.55 | 1.27 / 1.20 / 0.55 | 0 | 9 |
| A2 encn, L1 | 6 | 0.73 | 1.57 / 3.29 | 2.38 | 1.94 | 2.23 | 0.45 | 2.61 | 2.13 / 1.90 / 1.22 | 1658 | 2223 |
| A3 encn, L2 | 6 | 0.73 | 1.56 / 3.26 | 2.34 | 2.00 | 2.20 | 0.45 | 2.56 | 2.11 / 1.90 / 1.19 | 1658 | 2226 |
| A4 mount05n, L2 | 8 | 0.63 | 1.57 / 3.21 | 2.32 | 2.06 | 2.10 | 0.44 | 2.76 | 2.26 / 1.98 / 1.26 | 5112 | 2085 |
| A5 mount01n, L2 | 8 | 0.56 | 1.53 / 3.10 | 2.40 | 2.04 | 1.92 | 0.44 | 2.70 | 2.23 / 2.04 / 1.26 | 8250 | 2046 |

Camera only (same draws, shared zeros; zero-order hold): norm p95 16.3 to 16.9 mm over 0 to 5 s; norm p95 11.8 to 11.9 mm over 4 to 5.5 s. The camera on its own does not meet the target at any window.

Diagnostic (development, 26 encn draws, not a registered arm): the same camera draws with the ideal leg (L0) instead of the 0.2 deg leg zeros (L1): invalid ticks 0 (L1: 1658), Mahalanobis rejects 693 (L1: 2223), norm p95 2.10 mm (L1: 3.29). So the rejections and the invalid latch come from the 12 leg zeros, which the camera does not read and the offset state cannot absorb. Shared waist and arm zeros did not remove them (the old independent-zero result and the shared one differ only slightly in the rejections). The leg zeros are the cause of the fused loss in this model, consistent with item 11 (not observable).

Absolute look, averaged over 4.0 to 4.95 s (accepted keys, dev seeds 1 to 32; norm median / p95 mm; axis p95 x, y, z mm); one frame at 4.5 s in brackets:
- noise (27): 0.68 / 1.04; axis 0.60, 0.32, 0.77 [one frame 1.21 / 2.48]
- encn (26): 1.39 / 2.38; axis 1.52, 0.64, 1.92 [1.55 / 3.17]
- mount01n (24): 1.58 / 3.50; axis 2.29, 1.28, 3.28 [1.70 / 3.61]
- mount05n (24): 3.70 / 5.99; axis 4.79, 2.41, 4.82 [3.61 / 6.95]
Averaging over one second helps only in the noise arm; in the mount and zero arms the error is the same constant term at every look.

Reading (development only): fusion (with leg encoder zeros) does not beat the leg estimate alone in the 4 to 5.5 s windows: the leg-only L1 p95 is 2.7 mm norm over 0 to 5 s (39bx-L); the fused A2 late p95 is 2.6 mm; neither meets 1.0 mm. Fusion with the ideal leg (A1, noise camera) is the only arm that is clearly better than the leg alone (1.55 mm late norm p95 against 2.7 mm). Under the registered encoder errors the camera is needed for the absolute pose; for the change over a window it does not add the accuracy the target needs.

Freeze status: amendment 3 is in this commit, before any test scoring. The test records are run after this commit with the amended code (shared zeros, windows 0 to 5 and 4 to 5.5).

## 39bx-T. Test records, once, under the frozen amended code (written 2026-12-22 06:33 EST; test; offline; gate pending; one seed set per record is not a reliability figure)

Code: amendment 3 commit f9a82a2b (study with the --role argument). Test A: planted-v2 hold 10 s; test B: planted-v3 bounds80 guard hold 10 s. Registered draws: leg 200 per leg arm; camera 32 per camera arm (seeds 1 to 32), ideal seed 1. Windows 0 to 5 s (scored) and 4 to 5.5 s (reported separately). Mahalanobis gate and latch as frozen. Results: test_a_result and test_b_result (scratch). Values are norm p95 and per-axis p95 in mm (x depth, y lateral, z height, rack frame); yaw p95 in deg; late = windows starting 4 to 5.5 s.

Leg only (planted V3; key aligned to truth, labelled comparator):

| record | arm | norm p95 | x / y / z p95 | yaw p95 | late norm p95 | late x / y / z p95 |
|---|---|---|---|---|---|---|
| A | L0 ideal (1 draw) | 1.09 | 0.60 / 1.08 / 0.31 | 0.01 | 1.21 | 0.81 / 1.17 / 0.32 |
| A | L1 zeros, 200 draws | 2.71 | 1.90 / 2.26 / 0.94 | 0.35 | 2.89 | 2.02 / 2.43 / 1.00 |
| A | L2 L1 plus gyro, 200 draws | 2.92 | 2.26 / 2.22 / 0.94 | 0.43 | 3.11 | 2.40 / 2.45 / 1.00 |
| B | L0 ideal (1 draw) | 0.72 | 0.51 / 0.62 / 0.27 | 0.01 | 0.55 | 0.49 / 0.27 / 0.10 |
| B | L1 zeros, 200 draws | 2.14 | 1.61 / 1.62 / 0.93 | 0.35 | 2.17 | 1.66 / 1.62 / 0.86 |
| B | L2 L1 plus gyro, 200 draws | 2.43 | 1.98 / 1.73 / 0.93 | 0.43 | 2.57 | 2.13 / 1.78 / 0.86 |

Fused and camera (coverage = fraction of windows with an estimate; refused = key refusals of 32 draws):

| record | arm (camera, leg) | refused | coverage | norm p95 | x / y / z p95 | yaw p95 | late norm p95 | late x / y / z p95 | late coverage |
|---|---|---|---|---|---|---|---|---|---|
| A | A0 ideal, L0 | 0 | 0.93 | 1.50 | 0.70 / 0.91 / 1.24 | 0.02 | 1.24 | 0.84 / 1.15 / 0.39 | 1.00 |
| A | A1 noise, L0 | 3 | 0.84 | 1.81 | 1.20 / 1.26 / 1.27 | 0.04 | 1.66 | 1.26 / 1.31 / 0.63 | 0.91 |
| A | A2 encn, L1 | 10 | 0.55 | 2.94 | 2.05 / 2.10 / 1.90 | 0.40 | 2.75 | 2.06 / 2.01 / 1.24 | 0.59 |
| A | A3 encn, L2 | 10 | 0.55 | 3.05 | 2.12 / 2.14 / 1.89 | 0.40 | 2.79 | 2.15 / 2.15 / 1.23 | 0.59 |
| A | A4 mount05n, L2 | 8 | 0.61 | 3.11 | 2.27 / 2.11 / 1.70 | 0.44 | 2.84 | 2.25 / 2.12 / 1.21 | 0.66 |
| A | A5 mount01n, L2 | 7 | 0.61 | 3.18 | 2.06 / 2.19 / 2.02 | 0.43 | 2.65 | 2.10 / 1.97 / 1.22 | 0.66 |
| B | A0 ideal, L0 | 0 | 0.93 | 1.16 | 0.56 / 0.44 / 1.15 | 0.01 | 0.62 | 0.60 / 0.37 / 0.10 | 1.00 |
| B | A1 noise, L0 | 1 | 0.90 | 1.60 | 1.05 / 1.00 / 1.18 | 0.05 | 1.19 | 0.95 / 0.85 / 0.41 | 0.95 |
| B | A2 encn, L1 | 7 | 0.61 | 3.05 | 2.10 / 1.85 / 2.10 | 0.43 | 2.47 | 2.06 / 1.62 / 1.11 | 0.68 |
| B | A3 encn, L2 | 7 | 0.64 | 3.10 | 2.15 / 1.93 / 2.06 | 0.42 | 2.55 | 2.06 / 1.73 / 1.13 | 0.70 |
| B | A4 mount05n, L2 | 9 | 0.55 | 2.96 | 2.19 / 1.88 / 1.82 | 0.41 | 2.54 | 2.16 / 1.84 / 1.11 | 0.61 |
| B | A5 mount01n, L2 | 5 | 0.70 | 3.01 | 2.14 / 1.94 / 2.03 | 0.42 | 2.59 | 2.12 / 1.80 / 1.16 | 0.75 |

Camera only (zero-order hold, same draws): record A norm p95 11.3 (0 to 5 s) and 12.7 (late); record B norm p95 7.1 and 3.4 (late). Not a usable path alone.

Key refusals (test; reasons in the study JSON): record A A1 3, A2 10, A4 8, A5 7; record B A1 1 (no_converge), A2 7 (no_match 3, no_converge 2, too_few_frames 2), A4 9 (no_match 4, no_converge 3), A5 5 (no_match 3, no_converge 2). Across both records the key is refused for 3 to 31 percent of draws, mostly as no_match (fit score below the floor) and no_converge. This is a mission-stopping rate for any insert plan that needs the key.

Reading (test, under the registered arms):
1. Fusion does not beat the leg estimate alone with the registered encoder errors. Record A late: fused A2 2.75 against leg L1 2.89 (a small gain); record B late: fused A2 2.47 against leg L1 2.17 (a loss). Over 0 to 5 s: A2 2.94 against L1 2.71 (loss); B A2 3.05 against L1 2.14 (loss). With the ideal leg (A1, noise camera) fusion is better than the leg alone (record B late 1.19 against 2.17; record A late 1.66 against 2.89), but no arm meets the 1.0 mm p95 norm target; the ideal leg alone (L0) meets it in record B only (0.72 and 0.55).
2. Yaw meets 0.25 deg p95 in every fused arm (0.01 to 0.44 deg); the yaw target is not the binding one.
3. The 4 to 5.5 s windows are not easier for the fused arms than the 0 to 5 s set (late norm p95 about the same or slightly lower).
4. Gate counts: the Mahalanobis gate dominates the rejections in the zero arms; the latch sets invalid output (up to 2,762 ticks) in the same arms. The camera-side zeros and the leg zeros interact through the leg zeros, as shown in 39bx-A3 (diagnostic).

Answers to the questions in the coordinator's note (39bx-S1 reference point, absolute error at the opening, rotation, +4 to +5 s look):

- Clarification of 39bx-S1. The S1 position error is the camera's hand position estimate minus truth, at the hand reference point (the right wrist-yaw link origin, rack frame). It is not the rack origin, and it is not the rotation. The rotation error is NOT inside it: a rotation error of the hand estimate leaves the origin where it is and moves every point that is rigidly attached to the hand by the rotation error times its lever arm. S1 therefore understates the error at the part and at the opening by that lever arm term.
- Part-point error (proxy for the opening point; the opening coordinates are not in the stored records). The point taken is the part in the hand: the truth lever from the hand origin to the part at hold start is (310, -38, -104) mm, norm 0.33 m (development record). The part-point error for a look is the hand origin error plus the rotation error (rotation vector, rack frame) crossed with the lever (truth lever of that instant). Per arm, development record, accepted keys (27, 26, 24, 24), norm median / p95 mm and axis p95 x, y, z mm:
  - at hold start: noise 0.98 / 1.54 (x 1.18, y 0.81, z 1.08); encn 1.81 / 3.24 (1.92, 1.91, 2.86); mount01n 2.16 / 4.51 (3.00, 2.92, 3.00); mount05n 4.82 / 7.09 (4.90, 5.19, 4.77).
  - averaged look over 4.0 to 4.95 s: noise 0.73 / 0.97 (0.59, 0.35, 0.71); encn 1.82 / 3.18 (1.64, 2.17, 2.59); mount01n 2.32 / 3.98 (2.24, 2.75, 3.04); mount05n 5.16 / 7.70 (4.93, 4.91, 5.75).
- Rotation of the hand estimate against truth, p95 deg (per-look median / per-look p95 in brackets for start; averaged 4 to 5 s): start noise 0.14, encn 0.48, mount01n 0.56, mount05n 0.73; 4 to 5 s noise 0.06, encn 0.43, mount01n 0.49, mount05n 0.78. Axis p95 for start are 0.06 to 0.09 deg (noise) and 0.31 to 0.37 deg (encn).
- Per axis against insertion need (coordinator: y clearance planned 2.45 to 3 mm): at hold start the y p95 of the part point is 0.81 (noise, pass), 1.91 (encn, pass against 2.45), 2.92 (mount01n, fails against 2.45, borderline at 3), 5.19 (mount05n, fails). Averaged 4 to 5 s: y p95 0.35 (noise), 2.17 (encn, marginal), 2.75 (mount01n, fails 2.45), 4.91 (mount05n, fails). The x and z values are above the 4.6 mm per-axis lateral budget only in mount05n at hold start (x 4.90) and about at it in mount05n late (z 5.75).
- Constant versus per-look (development, from the stored frames, seeds 1 to 32): the 10-frame mean over 0 to 0.9 s per run is the constant part. Its rms per axis (x, y, z) is noise 0.45, 0.26, 0.51 mm; encn 0.94, 0.43, 1.06; mount01n 1.15, 0.73, 1.27; mount05n 3.06, 1.76, 2.10. The per-look residual sd is 0.53 to 0.67 mm in all arms. If the constant parts add as independent squares (ASSUMED, not tested), the encoder zeros add about 0.8, 0.4, 0.9 mm and the 0.5 deg / 3 mm mount adds about 2.9, 1.7, 1.8 mm, the 0.1 deg / 1 mm mount about 0.7, 0.6, 0.7 mm. Averaging removes the per-look part only; the constant part is what calibration has to remove.

Recommendation (plain words, development and test, gate pending):
- With these sensors insertion cannot be planned from the camera hold estimate under the registered arms: with the 0.5 deg / 3 mm mount the y clearance is lost (5 mm p95), and with the 0.1 deg / 1 mm mount the y clearance is at the limit (2.9 mm at hold start). In the noise-only arm the planning is feasible in y, and it is not with the leg-only estimate under zeros (2 to 3 mm p95 over 0 to 5 s).
- The fused change estimate does not reach 1.0 mm p95 under any registered encoder error, and it is not better than the leg estimate with the same zeros. The camera is needed for the absolute pose only.
- The smallest addition: calibrate the constant part once before the raise (the head mount and the waist and arm zeros) against a seen reference of known geometry, which is the constant term of 2.9 to 3 mm in the 0.5 deg arm. Averaged looks at 4 to 5 s do not reduce the constant term. Whether a self-view (hand and rack in one image) cancels the mount is not tested here; it requires a render with the hand and the rack in one look.
- Lateral axis (coordinator point 2, not verified here): trimstack/rack_lateral.py exists on another branch (commit ac02a04e, not in this worktree). Its notes claim a wall-face lateral fit at 0.1 to 0.2 mm on real frames; I did not verify that. Fitting the visible faces of the destination opening is the same principle and could give the lateral axis better than whole-rack registration at the raised posture only if the opening faces are in view at that posture; that was not checked here.
- Refusal cause (coordinator point 3): the dominant reason in the mount and zero arms is no_match, meaning the whole-frame fit score is below the floor, which is consistent with a mount or zero error that moves the fit; this is an inference from the reason labels, not tested. The ideal dev refusal (no_converge, seed 1) does not recur on the test records (ideal keys accepted on both), so it is a single-seed event whose cause is not identified from the stored data (per-frame refinement details are not stored).

Not claimed: no pass, no gate decision, no engine or controller change. Development and test figures are offline; one seed set per record is not a reliability figure.

## 39ca. Pre-registration: key retries in 0 to 4.5 s, same-image part-to-opening measurement, and visibility (written 2026-12-22 06:35 EST, before any run of this entry; development and test records; offline; gate pending)

Question. (1) A refused key stops a mission. If the robot waits 4.5 s and attempts the key again on each fresh triplet of 10 Hz frames, what share of draws obtains an accepted key, after how many attempts, and is any accepted key wrong? (2) Can the part-to-opening lateral (y) and height (z) be measured in the same head image, so that the camera mounting and the joint zeros cancel to first order, and with what error? (3) If not visible, which posture change would make it visible?

Method for (1). Attempts at hold-relative times 0, 0.5, 1.0, ..., 4.0 s; attempt at time t uses the triplet of 10 Hz frames starting at t, t+0.1, t+0.2 (the same rack_register.register_base and gates as the 39bx key; the policy-side readings of that triplet). The first accepted attempt is the key. Each attempt logs its reason, best score S against the floor S_FLOOR = 0.10 (unchanged), the number of alias candidates, and the camera position error against the simulator truth (scoring only; the estimator never reads it). A wrong accept is an accepted key whose camera position error is above 5 mm, or whose pose is a 141 mm (pitch) alias. Target: accepted keys with no wrong accept; no floor change unless a wrong-accept test is run first (the floor is not lowered here).

Method for (2). Single-image visibility on stored states at the settled raised posture (no new estimator): part faces visible from the head camera (pixel count per face, self occlusion, occlusion by hand and arm), destination opening faces visible (pixel count, occlusion). Visibility criterion (ASSUMED, fixed here): a face counts as visible with at least 300 pixels and at most 50 percent occluded by hand or arm; the part-to-opening measure needs at least two part faces and two opening faces visible in the same image. No marks on parts; the part is from its CAD.

If enough is visible: a visible-face fit of the part pose and the opening pose in one image; the part-to-opening lateral and height are the differences. Arms (32 draws per arm, development record; then the two test records once): none (ideal), depth noise, encoder zeros 0.2 deg and encoder noise 0.05 deg, mount 0.5 deg / 3 mm, mount 0.1 deg / 1 mm. Target: the part-to-opening lateral and height error at most 1.0 mm p95, per axis (the 39bx change target, reused as ASSUMED; not loosened). A second target is the y clearance (2.45 to 3 mm planned) and is reported, not gated here.

Wrist camera (2). The same visibility question at the stand-off with the right wrist camera (the hand pose is measured by the head camera; the wrist camera may see the opening and the part end from close by). Reported in the same way; no estimate is built for it unless visibility passes.

Posture (3). If the opening or the part is not visible above the criterion, the posture change that would make it visible is named from the render (head pitch or waist yaw, or stand-off distance), and not tested here.

Not allowed in this entry: head-camera calibration batch, seed 569, engine or bench runs. Processes at most 2, nice 10. Results are development or test, offline, gate pending; no pass claimed.

## 39ca-R. Key retries in 0 to 4.5 s, development record (written 2026-12-22 07:04 EST; development; offline; gate pending; no change of the floor or any gate)

Method, as pre-registered: rack_track_study.py --key-retry (opt-in; default runs unchanged). Attempts at 0, 0.5, ..., 4.0 s (the triplet of 10 Hz frames starting there), the same rack_register.register_base and gates, S_FLOOR 0.10 unchanged. Accepted-key error is the camera position error against the simulator truth at the triplet's first frame (scoring only; the estimator does not read it). A wrong accept is a camera position error above 5 mm. No accepted key was at a 141 mm alias (largest accepted error 8.2 mm). Seeds 1 to 32 per scenario; ideal seed 1.

Per draw (32 draws per arm, development record):

| arm | hold-start key accepted | key accepted within 0 to 4.5 s | first accepted key within 5 mm | first accepted key above 5 mm | attempts to first accept (median) | largest accepted error mm |
|---|---|---|---|---|---|---|
| noise | 27 | 32 | 31 | 1 | 1 | 5.6 |
| encn | 26 | 32 | 31 | 1 | 1 | 6.0 |
| mount01n | 24 | 32 | 30 | 2 | 1 | 5.2 |
| mount05n | 24 | 30 | 21 | 9 | 1 | 8.2 |

Refusal reasons over all attempts: frames_disagree dominates (noise 149, encn 110, mount01n 125, mount05n 105), then no_converge (34, 35, 36, 38) and no_match (27, 51, 44, 65). Frame-level reasons: residual 14, 27, 24 and 65 times in the four arms.

Cause evidence (not a defect fix; the floor is unchanged):
- no_match: the best pooled score is below the floor: median best S 0.044 (noise), 0.059 (encn), 0.061 (mount01n), 0.024 (mount05n), against S_FLOOR 0.10. The floor is not lowered: no wrong-accept test was run for a lower floor.
- no_converge: the best candidate did not converge; best S spread (median 0.08 to 0.11, p95 0.21 to 0.27), so the failure is in the optimiser start on some frames.
- frames_disagree: the per-frame poses differ by more than the registered agreement limit. It is the dominant refusal in every arm and grows with the mount and zero size: a sensor limit of the camera chain, not a bug found here.
- The ideal dev seed 1 is refused at hold start (no_converge) and accepted at 1.5 s with 1.9 mm error. Single seed; cause not identified from the record.

Answer to item 1 (dev): with retries in 0 to 4.5 s, 100 percent of noise, encn and mount01n draws and 94 percent of mount05n draws get an accepted key, at a median of one attempt. The first accepted key is above 5 mm in 1 to 2 draws of 32 in the three small arms and in 9 of 32 mount05n draws. Retry recovers the refusal and also accepts wrong keys, so a retry needs a wrong-accept check before it is used for an insert plan.

Visibility (single image, item 2, development record, noise seed 1, simulated depth; head and wrist cameras). Pixel counts per dominant face class (camera axes; threshold 300 px, at most 50 percent occluded, pre-registered):
- Head camera, hold start: part 1148 px, none occluded by the robot (x-lateral 263, y-vertical 515, z-depth 73, oblique 76); opening wall region 7904 px, none occluded (x-lateral 5244, z-depth 1753, y-vertical 197). At 4.5 s: part 1341 px (x 273, y 591, z 104); opening 8480 px (x 6498, z 1056).
- Wrist camera, hold start: part 3246 px (z-depth 2299, y 121, x 45); opening region 41236 px, 153 px occluded (y-vertical 23871, z 7256, x 6259). At 4.5 s: part 3646 px (z 2610, y 132, x 82).
- Criterion: head gives one part face class at 300 px or more (y, 515 to 591 px); wrist gives one (z). The second part face is 263 to 273 px (head) and 45 to 82 px (wrist). The pre-registered criterion (two part faces and two opening faces in the same image) is NOT met at the settled raised posture for either camera. Per the pre-registration no same-image estimator is built and no part-to-opening or part-to-hand accuracy is claimed.
- The opening is well visible from both cameras; the limit is the part.
- The classes are crude (dominant camera-axis normal component above 0.7); the result does not depend on a few hundred pixels.

Posture change (item 3, not tested): the part shows one large face to the head camera at the settled posture, so the view direction must change relative to the part (a head or waist change of tens of degrees, or a stand-off or wrist move that views a second part side). Which change works needs renders at candidate postures.

Mission timing (coordinator item): the stored records cover only stand, settle, raise and hold (no extraction, no carry stops), so the moments after extraction and during carry stops are not checked here. In the hold the part pixels rise slightly (head 1148 to 1341 px, wrist 3246 to 3646 px, 0 to 4.5 s).

## 39ca-C. Causal lock rule for retried keys, and status of the in-hand fit (written 2026-12-22 08:49 EST; development and test; offline; gate pending)

Scope of this entry: item 1 (wrong keys, causal check) done on the development record (mount05n, 32 draws) and on the two test records (all four arms; test A noise re-run with key values logged). Item 2 (part CAD fit to head and wrist depth for the in-hand pose) and item 3 (which motion makes a direction visible) are NOT done in this entry: no fit was written and no in-hand error is reported. The part mesh and the fit are the next work item, and no number for part-to-hand or part-to-opening is claimed here.

Rule (pre-registered here as the causal lock, scored with truth only as a label): an accepted key is LOCKED when a later accepted key (retry at a later 0.5 s step in 0 to 4.5 s) agrees with it after the policy-side leg odometry is applied (PlantedBase V3 between the two attempt times): translation within 5 mm and yaw within 0.5 deg. The first pair that agrees locks; the wait is the time of the later key of that pair. No truth enters the rule.

Scoring: a locked key is a WRONG LOCK if its camera position error (truth, scoring only) is above 5 mm (raw). Because a constant mounting error puts every key 5 to 8 mm off, the raw count mixes wrong locks with ordinary mounting offset. Secondary metric (amendment, disclosed): WRONG LOCK by excess, if the locked key's error exceeds the draw's median accepted error by more than 3 mm. The secondary metric uses truth and the draw median (which includes wrong keys), so it is a weak test and is reported as such.

Results (locked share over 32 draws; wait = time of the agreeing later key, s; raw wrong and excess wrong counts):

| record | arm | locked | wait median / p95 (s) | raw wrong | excess wrong | draw median camera error mm |
|---|---|---|---|---|---|---|
| dev | mount05n | 27 | 1.5 / 2.0 | 9 (of the first accepted key list; 15 on the locking key, see note) | 0 | 4.4 |
| test A | noise | 32 | not logged here | 1 | 0 | 2.7 |
| test A | encn | 32 | not logged here | 3 | 0 | 2.9 |
| test A | mount05n | 29 | not logged here | 8 | 0 | 4.4 |
| test A | mount01n | 30 | not logged here | 0 | 0 | 2.8 |
| test B | noise | 32 | not logged here | 0 | 0 | 2.6 |
| test B | encn | 32 | not logged here | 2 | 0 | 2.7 |
| test B | mount05n | 31 | not logged here | 8 | 0 | 3.9 |
| test B | mount01n | 32 | not logged here | 2 | 0 | 3.0 |

Note on the dev row: the dev mount05n re-run was scored with the locking key counted (15 raw wrong by the later key) and with the first accepted key counted (9); the table gives the first-key figure, the locking-key figure is 15.

Accepted-key share and wrong-key share (no lock rule; first accepted key over 4.5 s, development): noise 32 of 32 accepted, first key above 5 mm in 1 draw; encn 32 of 32, 1 draw; mount01n 32 of 32, 2 draws; mount05n 30 of 32, 9 draws (see 39ca-R). Test A: 32, 32, 32, 31 accepted with first key above 5 mm in 0, 0, 11 and 1 draws (noise, encn, mount05n, mount01n). Test B: 32 of 32 in all four arms; the wrong accepts (above 5 mm) per attempt are 1, 5, 42 and 4 (noise, encn, mount05n, mount01n).

Reading (development and test, one seed set per record, not a reliability figure):
1. The lock rule with leg odometry locks in 27 to 32 of 32 draws per arm, median wait 1.5 s (dev mount05n, p95 2.0 s). The lock gives no wrong lock by the excess criterion in any arm or record. The raw counts (up to 8 per arm) are the ordinary mounting offset of the arm, not wrong keys.
2. The mount05n arm is the one where a first accepted key is wrong (9 to 11 draws), and the lock rule removes that: the first key is replaced by the locked pair (median wait 1.5 s). The rule does not separate a wrong lock from a right one with a 0.5 deg mount, so a lock is not a proof of the right key; the excess test is weak.
3. The rule is causal (no truth in it) but its wrong-lock test is not validated; a wrong lock from two agreeing wrong keys would pass. The agreement limits (5 mm, 0.5 deg) are ASSUMED and were not tuned here.
4. Waiting time: a lock is available by 1.5 s in the median draw, within the 4.5 s retry window. Draws without a lock (1 to 5 per arm) have no agreeing pair in 0 to 4.5 s; those draws stop the mission under this rule.

Item 3 (visibility motion) and item 2 (in-hand fit): not done in this entry (see the 39ca-R visibility result: the head camera shows one part face at 590 px and the wrist camera one at about 2600 px; the second part faces are below 300 px at the settled posture, so the fit has less information than assumed, and the in-hand accuracy must be measured, not inferred).
