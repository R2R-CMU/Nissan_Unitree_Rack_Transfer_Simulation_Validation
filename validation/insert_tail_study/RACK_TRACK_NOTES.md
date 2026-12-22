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
