# Rack tracking: can the robot's own cameras measure hand-to-rack motion? (39bq)

## 39bq. Pre-registration: camera tracking of the destination rack during the hold (written 2026-12-22 04:23 EST by `date`, before any error statistic)

Status: development; offline; feasibility study; simulation only. No engine run, no insert_bench run, no head_cal_study run. No pass claimed; gate pending. One recorded run is not a reliability figure. Every number below is a development number on one logged run (the hold run) unless a line says otherwise.

### Question and measures

- Can the head camera (g1_head_rgb, on torso_link) or the right wrist camera measure the motion of the right hand relative to the destination rack, over the hold (log t 8.6 to 28.6 s, hold-relative 0 to 20 s), to 1.0 mm (translation, per axis and norm) and 0.25 deg (rotation), p95 of the change over a 4.3 s window? Windows: start t0 in [0, 0.7] s and [10, 15.7] s hold-relative, so each window lies fully inside 0 to 5 s or 10 to 20 s. The change error of a window is e(t0+4.3) - e(t0), where e is the estimate minus truth of the hand pose in the rack frame. Statistics: median, p95, max per axis and norm. Windows overlap heavily; the count is reported with the result.
- Compute time per frame and total delay (sensor latency plus compute).
- Residual following error for sinusoidal sway of 12 mm peak to peak at 0.6 Hz and 24 mm peak to peak at 1.6 Hz (amplitudes 6 mm and 12 mm), with the delay, without and with a prediction step.

### Truth and scoring (labelled; never an estimator input)

- Truth: logged pelvis pose (evaluator_truth_base7), torso and arm joints (encoders are read as truth on the sensor side), hand pose (hand_pos_mm, hand_quat), part pose. Used to render sensor frames and to score only.
- Left arm and leg joints are not in the hold rows as truth; the policy's encoder readings are used as their truth (encoder = joint position in the simulator). Left arm is posed from the logged policy encoder value where present, else held at the hanging zero pose (stated per render).

### Sensor model (sensor side; each value with its source)

- Head depth: sigma_z = sqrt(0.6 mm^2 + (z^2 0.08 px /(f 0.07 m))^2), dropout 5 percent (trimstack/navigation.py SENSOR_FLOOR_M, SENSOR_DISP_PX, SENSOR_BASELINE_M, SENSOR_DROPOUT; the stereo model cited there). Focal length f from fovy 42 at 270 by 480.
- Wrist depth: same model and dropout, same resolution (assumed: the wrist camera is not in the robot model; it is defined as in trimstack/inhand_study.py: body right_wrist_yaw_link, position (0, 0.04, 0) m, looking along the wrist +x, fovy 42 from sensor_variants.build). Wrist depth noise and resolution are ASSUMED to equal the head model.
- Frame rate: 10 Hz for both depth streams (assumed; navigation.py --sensor-latency comment: one frame is 100 ms).
- Latency: one frame (100 ms) on the estimator side, as the project's --sensor-latency model; plus measured compute time. Rolling exposure: not modelled (none in the engine). Camera latency beyond one frame: not modelled.
- IMU roll and pitch: sigma 0.1 deg (trimstack/rack_register_study.py IMU_SIG; assumed). Yaw from IMU: not used.
- Pelvis height: sigma 2 mm (rack_register_study.py HEIGHT_SIG_M; assumed). Height prior is the policy's skill_height (encoder kinematics).
- Encoder zero offset: 0.2 deg per joint, ASSUMED (task), applied on the estimator side only to the joints the estimator reads (waist 3 and right arm 7). Legs are not in the head camera chain (the camera is below torso only through waist). Sign drawn per joint per draw, uniform in +/-0.2 deg (assumed).
- Mounting error (both cameras): ASSUMED task values 0.5 deg and 3 mm per axis (uniform), and 0.1 deg and 1 mm per axis. Applied on the sensor side as a constant error of the camera-to-body transform; the estimator uses the nominal mount.
- Parts and robot masks: the robot-only mask is rendered from the estimator's own encoders (rack_register._masks); the held-part mask uses the in-hand pose with the 39bk budget (3.4 mm, 1 deg per axis, assumed as in rack_register_study.py INHAND_M, INHAND_RAD). No truth in the mask.

### Chain facts (checked from the model, not an error statistic)

- Head camera parent body torso_link; torso_link -> waist_roll -> waist_yaw -> pelvis. The right hand chain (right_wrist_yaw_link) runs through the same torso_link via the right shoulder and elbow. Therefore the camera-to-hand transform depends on the 7 right arm joints only. The waist joints are above torso_link in both chains: they move the camera and the hand together and do not enter the camera-to-hand transform. The task wording (camera to hand goes through waist and arm) is corrected here: only the arm enters it.
- The base (pelvis) pose relative to the rack is what the head camera measures. Its attitude is the IMU attitude composed with the waist; its height is the policy height.

### Estimator (policy side, new module trimstack/rack_track.py, not wired into the engine: default off)

- Input per frame: depth, encoder joints (waist, right arm, with the offsets), IMU roll and pitch, the rack CAD boxes (rack_register_study.rack_boxes), camera intrinsics (vision.intrinsics), the nominal mount. No truth.
- Unknown: 6-DoF camera pose in the rack frame. Rays are camera-frame rays from depth; residual is point-to-plane against the first rack hit (rack_register.raycast, _tau, _tukey; masks by rack_register._masks, _edges).
- Solver: Gauss-Newton with a numeric 6-column Jacobian of the fixed-association residual, re-association each iteration, Tukey IRLS. Prior: roll and pitch of the camera against the IMU-implied attitude with sigma 0.1 deg (IMU prior), yaw and translation free. Warm start from the previous frame's camera pose.
- Key frame: at hold start, one initial pose from the policy's commanded stand (no truth): rack_register.register_base on the first 3 valid frames, height from the policy's skill_height, roll and pitch from IMU, and camera pose from the nominal chain. This is the only use of the 3-DoF base register, and it is not run per frame.
- Hand pose: head route, hand = camera pose composed with the arm chain (right arm encoders, nominal kinematics); wrist route, hand = wrist camera pose composed with the nominal wrist mount inverse (no arm encoders). The change in the hand pose relative to the key frame is reported as the estimate; absolute drift is reported separately.
- Information per axis from the same Jacobian at the solution (sigma per axis = sqrt(diag((J^T W J)^-1)) times the inlier RMS), reported as the visibility measure for task 1.

### Prediction and following (task 3)

- Without prediction: the arm command uses the estimate delayed by the total delay.
- With prediction: constant-velocity extrapolation of the last two camera estimates over the delay, plus an upper bound in which the prediction is ideal (the measurement error alone).
- Following model: x(t) = A sin(2 pi f t), 6 mm amplitude at 0.6 Hz; 12 mm amplitude at 1.6 Hz. Residual = max |x(t) - x_pred(t)| over a period, where x_pred uses the measured sequence. Analytic check: 2 A sin(pi f tau) for the no-prediction case.

### Measures that do not pass or fail a gate

- Targets 1.0 mm and 0.25 deg (p95) are the Question's targets. Met or not met is reported per route, per window set, per draw set. No gate is claimed.

### Tags (task 4, optional)

- AprilTags on the rack only, never on parts. Only if the cameras alone miss the target; the tag model would be ideal size with realistic noise, labelled as a model, not a measurement.

### Not claimed

- No engine, controller or insert change. No pass. One recorded run. Insertion is not in the hold log; if a planned insertion path is needed, it is posed kinematically and labelled as such.
- Latency and rolling exposure beyond the one-frame model are not modelled.
- The overlap of 4.3 s windows inside one 5 s block means the window statistics are not independent.

### 39bq amendment 1 (written 2026-12-22 04:50 EST by `date`, after the first full run of 20 runs and before any rerun; the first-run numbers are kept below as disclosed)

Development smoke and first-run facts (disclosed; the first full run is not a result of the gated estimator):

- Smoke runs (head and wrist, ideal and noise, seed 1; not scored): used to fix bugs in the study only (camera poses need mj_camlight after kinematics; joint index order; key frame must come from the head camera for the wrist route; the hold grid at 10 Hz). No estimator threshold was tuned on them except INLIER_MIN = 60 rays (chosen after the smoke runs, before the first full run; a stated numerical gate).
- First full run (20 runs: head and wrist, ideal, noise (3 draws), mount 0.5 deg/3 mm with 0.2 deg encoder zeros (3 draws), mount 0.1 deg/1 mm with 0.2 deg zeros (3 draws)): the 6-DoF warm-start tracker jumps to a wrong plate column in some frames. The jumps are one destination plate pitch (141 mm, the rack lattice), appear in the head and the wrist routes, and then persist for seconds. Example: wrist ideal, seed 1, log t 6.1 to 12.0 s, y error 0.0 to 141 mm, constant after the jump. Change errors inside a window are small when the jump is constant, so the change statistic alone would hide it; the per-frame error exposes it.

Rule added before any rerun (amendment 1 gate; the same for both cameras and all scenarios):

- G1 jump gate: an accepted fit is kept only if its camera origin differs from the last accepted origin by at most 0.03 m + 0.2 m/s times the time since that accepted frame, and its rotation differs by at most 3 deg. Otherwise the frame is refused with reason 'jump'; the last accepted pose is kept as the warm start (no re-acquisition, no fallback).
- The gate is a plausibility bound on the motion of a 6-DoF camera on a robot: the sway in the task is at most 24 mm peak to peak at 1.6 Hz (about 0.12 m/s peak velocity, so about 12 mm per 0.1 s), and the bound is 2.5 times that. It does not use truth.
- Re-acquisition after a refusal streak is not implemented (not needed to answer the question, and a re-acquisition by a global search would be a new estimator, to be pre-registered separately).

The refusal rate and the number of 'jump' refusals are reported with the results. A refused frame has no estimate; windows that need either end are excluded and the count is reported.

### 39bq amendment 2 (written 2026-12-22 04:44 EST by `date`, after the gated first run (amendment 1 run) and before the rerun; the gated first run is kept as disclosed)

- The gated first run (G1 without a cap) still accepted a jump of one plate pitch (141 mm) in the wrist routes. Cause: the G1 bound grows with the time since the last accepted frame (0.03 m + 0.2 m/s times dt), so after a refusal streak of about 0.6 s the bound exceeds 0.14 m and an alias passes. This is a gap in G1 as written, found by the per-frame error.
- Amendment 2 caps the origin bound at 0.10 m (JUMP_CAP_M), below the 0.141 m plate pitch. Physically, the sway in the task moves the camera by at most about 12 mm per 0.1 s (0.12 m/s), so a 0.7 s refusal streak allows about 84 mm, which the cap does not refuse. The rotation bound stays at 3 deg.
- The rerun with G1 plus the cap is the estimator reported below. The uncapped gated run is disclosed; it is not the result. The cap was chosen after seeing the alias in that run, so it is a post-hoc amendment and is disclosed as such.

### 39bq chronology correction and results (written 2026-12-22 by `date` at the time of writing; the time is in the line below)

- Chronology, from the `date` outputs taken when each step ran: pre-registration 04:23 EST (committed alone, before any error number); the first full run of 20 runs (uncapped gate G1 not yet applied; no gate) was launched 04:31; amendment 1 (gate G1) was written and its gated run launched at 04:36; amendment 2 (cap) was written and its run launched at 04:39. The headings of amendment 1 (stamped 04:50) and amendment 2 (stamped 04:44) in this file were wrong and are corrected here: the order is pre-registration, first run, amendment 1, amendment 2, capped run. Results below are from the capped run only (runs in scratch), plus the first-run and G1-run facts already disclosed above.
- Status of every number below: development fit on ONE recorded hold (seed 9312 log). The gate (G1 and the cap) and the 60-ray inlier rule were chosen after seeing this same hold's failures. The estimator was NOT checked on the other raise/hold records (the dense runs 7, 9001 and 9312 in the other store): not done in this pass (time), so no out-of-sample claim exists.
- Estimator details as run: 6-DoF point-to-plane (Gauss-Newton, Tukey, 900 rays per frame, camera-frame rays), IMU roll and pitch prior sigma 0.1 deg, warm start from the last accepted pose, key frame from rack_register.register_base on the head camera at hold start (3 frames), 10 Hz frames, one frame latency plus compute (median 40 to 65 ms per frame with two processes running on the machine, so the compute times are inflated and not an onboard number).
- Seeds: sensor draws 1, 2, 3 for noise, mount 0.5 deg/3 mm (with 0.2 deg encoder zeros), mount 0.1 deg/1 mm (with 0.2 deg zeros); one ideal run. Key frame refused in one mount-0.5 head draw and two wrist draws (too few inliers at the key frame; the key frame is from the head in all wrist runs).

#### Coverage (shown next to every error; from the capped run, rows at 10 Hz, 201 frames per run)

| route, scenario | refused frames | longest refused gap per run (s) | 4.3 s windows excluded (0 to 5 s; 10 to 20 s) |
|---|---|---|---|
| head ideal | 37 % | 3.1 | 4 of 8; 38 of 58 |
| head noise (3 draws) | 54 % | 3.1, 11.5, 11.5 | 12 of 24; 147 of 174 |
| head mount 0.5 deg (2 draws) | 37 % | 3.1, 3.1 | 8 of 16; 74 of 116 |
| head mount 0.1 deg (3 draws) | 21 % | 0.7, 0.7, 3.1 | 9 of 24; 84 of 174 |
| wrist ideal | 45 % | 2.4 | 4 of 8; 53 of 58 |
| wrist noise (3 draws) | 45 % | 2.4 each | 12 of 24; 142 of 174 |
| wrist mount 0.5 deg (2 draws) | 43 % | 2.4 each | 8 of 16; 94 of 116 |
| wrist mount 0.1 deg (2 draws) | 51 % | 2.4, 2.2 | 8 of 16; 100 of 116 |

Refusal reasons are almost all 'too few inliers' (fewer than 60 rays on the rack), i.e. the rack is out of view or mostly hidden for the camera pose during much of the hold; a few 'jump' and 'singular' refusals. The 10 to 20 s statistics therefore rest on a minority of windows. Excluded windows are not counted as good: every statistic below is over the included windows only, and the coverage above must be read with it.

#### Accuracy, included frames only (rack frame, mm; hold-relative times)

- Per-frame hand error, median and p95 of |error| (x, y, z, norm): head noise 0.5, 0.4, 0.6, 0.9 and 1.4, 1.0, 1.7, 2.3. Head ideal: norm median 0.5. Wrist noise: norm median 0.75, p95 with x and z 0.9 and 1.3 (y, see alias below).
- Change error over 4.3 s windows, norm, p95 (median; max), 0 to 5 s and 10 to 20 s, rotation p95 in deg:
  - head ideal: 0.15 (0.14; 0.15) and 0.21 (0.09; 0.24); rot 0.016 and 0.025.
  - head noise: 2.72 (1.28; 3.10) and 3.13 (0.98; 33.7, one outlier window); rot 0.18 and 0.22.
  - head mount 0.5: 1.97 and 2.80 (one window at 25.2 mm); rot 0.20 and 0.19.
  - head mount 0.1: 6.21 (one window at 14.9) and 2.98 (one at 17.8); rot 0.20 and 0.23.
  - wrist ideal: 0.18 and 8.2 (alias, 5 windows only); wrist noise: 1.92 and 26.1 (alias); wrist mount 0.5: 1.51 and 22.9 (alias); wrist mount 0.1: 1.46 and 22.9 (alias).
- Target: 1.0 mm and 0.25 deg. Met in the ideal case only. With realistic noise the head route does not meet 1.0 mm (p95 about 2 to 3 mm), and the wrist route meets it in 0 to 5 s but has the alias problem in 10 to 20 s. Single-run, small-n results; not a reliability figure.
- Mounting: the head route's change error barely separates the mount draws from the noise draws here (2.0 to 3.1 mm p95 in both), because the draws are few. Mount error enters the head hand estimate as a constant offset of about 5 mm at the 0.5 deg level (analytic: 0.5 deg over a 0.6 m lever); its change over a 6 deg body turn is about 0.5 mm at most.

#### Alias (safety issue for insertion), as found

- The 6-DoF warm-start tracker walked one destination plate pitch (141 mm, the lattice pitch) in the wrist route (ideal, seed 1: y error 0 to 141 mm over 0.6 s, in steps of about 30 mm per 0.1 s). Each step passed the cap, so the cap did not stop it. The uncapped G1 gate did not stop it either. The alias is therefore NOT excluded by the jump gate. The wrist route's 10 to 20 s numbers are dominated by it and are not usable without a fix.
- Head route: the same risk; the head max errors (34 to 38 mm in one frame in noise runs) are alias-like or outliers at a single frame; not separately diagnosed.
- Key frame: register_base at hold start (ideal, one check at the truth-rendered frames 8.6 to 8.8 s): accepted fit with S = 0.316, the two pitch aliases at S = 0.046 and -0.024, margin 0.27 against the rule margin m_alias = 0.05. So for this hold the key frame is not one plate off, and the register's own alias test would refuse a small margin. One plate off cannot be ruled out in general: the test is one hold, and the register's refusal is the only guard. The tracker has no check that would catch a wrong key frame (the jump gate compares only with the key pose).
- Detection that is in the design but not built: cross-check the head and the wrist estimates at the same time (both see the rack; an alias must differ by 141 mm between routes); a per-frame check of the rack-face classes against the predicted hit (a column alias moves the front-face hits); tag or in-hand evidence. None tested here.

#### Delay and prediction (sway 6 mm at 0.6 Hz, 12 mm at 1.6 Hz peak amplitude)

- Total delay (one frame plus compute): about 0.11 to 0.17 s in these runs. Analytic lag 2 A sin(pi f tau): 3.6 mm at 0.6 Hz, 17.4 mm at 1.6 Hz (tau 0.16 s).
- Residual p95 (median over runs; x or y axis):
  - head noise, no prediction: 3.1 / 2.7 mm at 0.6 Hz; 12.0 / 11.7 mm at 1.6 Hz.
  - head noise, constant-velocity prediction: 4.1 / 4.0 mm; 23.6 / 23.7 mm (worse: the velocity from noisy samples).
  - ideal prediction (measurement error only): 1.4 / 1.1 mm.
  - head ideal, no prediction: 4.7 / 4.5 mm and 20.1 / 20.2 mm (the lag alone).
- So a camera-only loop with one frame of delay does not follow the 1.6 Hz sway; the 0.6 Hz sway is followed to about 3 mm only with a prediction that uses a model of the sway. The IMU/encoder prediction tested here is only the constant-velocity form; a proprioceptive (IMU/leg) predictor was not simulated and is the missing piece.

#### Tags (task 4)

- Optional; tags were examined because the cameras miss 1 mm.
- Placement: a 60 mm tag must lie on one flat CAD face. On the robot-facing front face (x = 0, normal -x) 40 candidate centres were flat; none was visible to the head or the wrist camera at any hold frame (reasons: outside the image or not a rack surface at the depth check). Where a tag would be visible at this moment: nowhere on the front face in this hold; a side panel or header inside the robot's view was not checked.
- Tag model (ideal 60 mm size, 0.3 px per corner assumed, cv2 IPPE square PnP, 300 draws, hypothetical placement with the camera 0.5 m away at 35 deg off the tag normal): position error median 9.6 mm, p95 20.8 mm, with about half of the draws on the wrong (IPPE flip) solution; on the good draws the sd is 3.7, 3.1, 4.4 mm. Head-on views are ambiguous (no draw correct). At 0.8 m the good fraction falls to 6 percent. Conclusion: a single tag gives several mm per frame, not 1 mm. Expected gain is therefore small unless many frames and a flip-free view are combined; not built.

#### Recommendation (task 5), development

- Head camera alone: not sufficient in this hold (refused 21 to 54 percent of frames; 1.0 mm not met under realistic noise). Wrist camera alone: sufficient in 0 to 5 s when it is in view but walks to a 141 mm alias in 10 to 20 s; not safe as built.
- Tags: visibility fails on the front face and the per-frame error is several mm; not a route.
- Fusion with the leg estimate: the rack-track measurement is the only one with the rack's absolute frame; a fused estimator would need (i) the alias fix (cross-route consistency and a face-class check), (ii) a re-acquisition rule, and (iii) a proprioceptive predictor for the 1.6 Hz sway. Built: none of these. Main risk: a silent plate alias (141 mm) at insertion, which the present gates do not stop.

#### Not claimed

- No pass, no gate. Development fit on one recorded hold; no out-of-sample run. The other raise/hold records were not checked in this pass. Compute times are inflated by machine load. Rolling exposure and latency beyond one frame are not modelled. Planned insertion is not in the hold log and was not simulated; the visibility is for the hold only.

### 39bq review fixes and rerun (written 2026-12-22 by `date`, 04:54 EST at the rerun; supersedes the results in the previous section)

An independent review (no rendering; ray-cast and kinematics checks) found bugs that change the earlier numbers. Fixed before this rerun, all results below are from the rerun only (runs in scratch):

1. Inlier rule was applied at the stale warm start, before any Gauss-Newton step. This caused most of the earlier refusals. Fixed: the rule is applied at the converged pose. The earlier explanation of refusals as "rack out of view" is WITHDRAWN: it was an artefact of this bug.
2. Constant-velocity prediction delayed the sequence twice. Fixed (continuous delay; prediction from measurements at t-tau and t-tau-dt).
3. Delay was rounded to 0.1 s multiples in the sway residual. Fixed (continuous delay).
4. Compute time included refused frames. Fixed (accepted frames only).
5. Warm-start yaw counted twice in the IMU prior. Fixed (the prior uses the warm-start yaw relative to the level camera yaw once).
6. NOT FIXED: the alias walk (small steps each under the cap) still occurs in the wrist route: 141 mm lattice-pitch drift, see the wrist rows below (95 mm p95 in z). The jump gate does not guard against it. The reviewer's suggested fix (a check against the key pose or per-frame pitch-alternative scoring) is not built in this pass.
7. Mask kinematics: keep_mask now sets the current level kinematics first.
8. Other parts (29 non-rack, non-robot parts) were rendered at the world origin in the sensor scene. Fixed: sensor scene uses the model's default placement. Effect: the head key frame is now refused in 4 of 20 runs (head ideal seed 1, head mount 0.5 seeds 1 and 3, wrist ideal seed 1 which uses the head key). These other parts are not in the rack CAD and the estimator does not mask them; the key register is not robust to them in this scene.
9. Visibility occlusion counted only pixels beyond 0.15 m. Fixed (all valid pixels).
- Not fixed (nit): the key pose is estimated from frames 0 to 2 and applied at frame 0 (non-causal start); the refusal rate excludes key-refused runs (they are listed).

#### Results after the fixes (development fit, one recorded hold, seeds as before; coverage shown with each)

Coverage (refused frames; 4.3 s windows excluded in 0 to 5 s and 10 to 20 s):
- head noise (3 draws): refused 0.2 %; excluded 0 of 24 and 1 of 174.
- head mount 0.5 deg (seeds 2 and 3 tracked; seed 1 key-refused): refused 0.5 %; excluded 0 of 8 and 1 of 58.
- head mount 0.1 deg (3 draws): refused 0.5 %; excluded 0 of 24 and 3 of 174.
- head ideal: key-refused (no track; see item 8).
- wrist noise (3 draws): refused 6 %; excluded 1 of 24 and 33 of 174.
- wrist mount 0.5 deg (2 draws; seed 2 key-refused): refused 6.6 %; excluded 1 of 24 and 39 of 174.
- wrist mount 0.1 deg (2 draws): refused 6.8 %; excluded 3 of 24 and 40 of 174.
- wrist ideal: key-refused.
- Longest refused gap: head 0.2 s or less; wrist up to 1.0 s.

Error and change (mm; norm; included windows; median, p95, max):
- head noise, per-frame hand error norm: median 0.92, p95 2.34 (|x| p95 1.26, |y| 0.98, |z| 1.71). 0 to 5 s change (n 24): median 1.27, p95 2.25, max 2.62; rot p95 0.18 deg. 10 to 20 s change (n 173): median 1.11, p95 20.9, max 44.4; rot p95 0.18 deg. The p95 in 10 to 20 s is driven by single-frame outliers (max error 44 mm in one frame): head route has spike outliers not gated by the jump rule. Not diagnosed.
- head mount 0.5 deg: per-frame norm median 1.87, p95 3.54. Change 0 to 5 s p95 2.35; 10 to 20 s median 1.30, p95 9.7 (outliers).
- head mount 0.1 deg: per-frame norm median 1.20, p95 2.75. Change 0 to 5 s p95 2.03; 10 to 20 s median 1.28, p95 19.0.
- wrist noise: per-frame norm median 0.65, p95 95.5 (alias walk in some frames; |x| p95 0.87, |y| p95 0.67). 0 to 5 s change p95 1.68 (max 18.2); 10 to 20 s median 1.05, p95 97 (alias).
- wrist mount 0.5 and 0.1: similar alias pattern (z p95 52 and 18 mm); 0 to 5 s change p95 13.4 and 19.7 mm (the alias enters 0 to 5 s too in these draws).
- Target 1.0 mm and 0.25 deg: NOT met by head (median change about 1.1 to 1.3 mm; p95 2.0 to 2.3 mm in 0 to 5 s) nor by wrist (alias). Rotation p95 0.18 to 0.22 deg for head (within 0.25 deg).

Following (sway 6 mm at 0.6 Hz, 12 mm at 1.6 Hz; residual p95, median over runs, x or y):
- head noise, no prediction: 4.4 / 4.1 mm (0.6 Hz); 18.7 / 18.5 mm (1.6 Hz). Constant-velocity: 3.6 / 3.2 mm; 25.3 / 24.9 mm. Ideal prediction bound: 1.1 / 0.8 mm.
- head mount 0.5, no prediction: 4.7 / 4.7 mm; 18.5 / 18.4 mm. CV 3.5 / 3.5; 23.6 / 23.7. Ideal bound 1.6 / 1.5.
- wrist noise, no prediction: 3.9 / 3.7 mm; 17.4 / 17.3 mm. CV 2.8 / 2.4; 22.0 / 21.9. Ideal bound 0.8 / 0.5 (the alias is not in the 0.6 Hz residual here because the residual uses the window measurement error at the sway sample; read with care).
- Analytic lag 2A sin(pi f tau) with tau = 0.16 to 0.18 s: 3.5 to 4.0 mm (0.6 Hz), 17 to 19 mm (1.6 Hz).
- Conclusion: one frame of delay without a good predictor does not follow 1.6 Hz sway; with a camera-only constant-velocity predictor it is still about 22 to 25 mm; the 1.6 Hz sway needs a proprioceptive (IMU/leg) predictor, not built.

Compute time: median per accepted frame 59 to 82 ms per run, with two processes and reviewer load on the machine; not an onboard figure.

#### Updated recommendation (development, supersedes the previous one)

- Head camera: tracks the rack through the hold with almost no refusals (after the fixes) and median change error about 1.1 to 1.3 mm, but its p95 is 2 to 2.3 mm in 0 to 5 s and it has single-frame spikes (44 mm max) that must be gated; the 1.0 mm target is not met. The head key frame is fragile with other parts in view (item 8).
- Wrist camera: the alias walk (141 mm) is unresolved: not usable without the cross-route or key-pose check.
- Tags: unchanged conclusion (no front-face tag visible; a 60 mm tag gives several mm per frame with IPPE flips at head-on views).
- Build next: spike and alias gating (key-pose or cross-route check; per-frame pitch-alternative scoring), masking of other parts in the key frame, a proprioceptive predictor for 1.6 Hz, and a second run set on the other raise/hold records.
- Not checked: the other raise/hold records (dense runs). Not done in this pass.
- Chronology note: the earlier amendment headings were corrected in the chronology paragraph above; this rerun is recorded at 04:54 EST by `date`.
