# Destination-stance base estimate: notes

## 39bm. Pre-registration: head-camera base estimate against the destination rack with the part raised

Heading: pre-registered 2026-12-21 22:58 EST (`date`), before any estimator number exists. Development; diagnostic; offline; no simulation run beyond rendering; no control change; module default unused; gate pending; no pass claimed. Renders so far were used only to check geometry (destination rack front plane, post face, held-part pose at the posture times); no error statistic has been computed.

### Scope and inputs

- Branch dev/dest-stance, from dev/integ-place 166582ae. Model: the stocked plant model g1_free.xml (engine.scene_for('S15', 'standard', True)), which contains the destination rack (`target*` geoms), all part bodies, and camera `g1_head_rgb` on torso_link (480 by 270 depth, 960 by 540 RGB for tags, fovy 42).
- Postures: encoder and base posture `reestimate.posture_evaluation_only.qpos_0_49` (7 base plus 43 joints) from three bench results, read only:
  - P1 slowraise-policy-9312, t = 10.1 s, base x -0.498 m, y -0.020 m, yaw -20.5 deg, roll and pitch about 2.5 deg.
  - P2 slowraise-oracle-9312, t = 10.1 s, base x -0.500 m, y -0.023 m, yaw -20.2 deg.
  - P3 milestone-yawfix-9312, t = 9.5 s, base x -0.509 m, y -0.044 m, yaw -3.8 deg.
  - The held part pose is the `rack_log` `part_pos_mm` and `part_quat` at the same time (the held body is part_S15; its free joint is set from the log, the robot joints from the posture).
- Stand-offs: the robot base moves along world -x (away from the destination front plane at x = 0) by s in {0, 0.10, 0.15, 0.20} m. s = 0 is the insert stand.
- Destination rack geometry used by the policy side as nominal CAD: front plane x = 0 (posts and header fronts); the DEST_POST geom `target_post1_0` at y = -0.162 with half width 0.012 m, so its robot-facing lateral face is y = -0.150 m; header front (`target_header`) at x = 0, z 1.31 to 1.40 m, y -0.60 to -0.17 m.

### Truth and scoring

- Truth is the base pose of the posture plus the offset, in world axes. Truth is used only to score. Segmentation, when read, is used only for the coverage table and never by an estimator.
- Errors: ex, ey (mm), eyaw (deg), with the sign of the estimate minus truth.

### Noise and error model (engine values, reused from trimstack/navigation.py)

- Depth: sigma(z) = sqrt(0.6 mm^2 + (z^2 * 0.08 / (f * 0.070))^2), 5 percent dropout to zero. The function is navigation._sensor_depth, drawn per draw from a seeded rng.
- Head-camera extrinsic error per draw: rotation U(-0.5, +0.5) deg per axis and translation U(-3, +3) mm per axis (navigation._head_extrinsic applied to a copy of the render model). The estimator is given the nominal extrinsics only.
- Latency: not a grid axis. The stand is quasi-static (the base is held at the posture); the estimate is taken on a frame whose pose is held. The latency error is bounded in the report by the base velocity times 0.1 s from the recorded runs; not simulated.
- Tilt: true pitch and roll are the posture values plus the grid offsets (-4, 0, +4 deg each). The estimator uses an IMU attitude with roll and pitch error sigma 0.1 deg (assumed; not measured), yaw not used.
- Height: the estimator uses the pelvis height from encoders with sigma 2 mm (assumed).
- Part in hand: the estimator's in-hand pose is the truth pose plus an error drawn uniformly per draw, +/-3.4 mm per axis and +/-1 deg per axis (the 39bk in-hand budget). The mask uses that estimate.

### Grid (reduced 5-D, fixed here)

- Full grid at every stand-off: x in {-60, 0, +60} mm, y in {-60, 0, +60} mm, yaw in {-20, 0, +20} deg, pitch in {-4, 0, +4} deg, roll in {-4, 0, +4} deg: 243 cells, each with 10 noise draws (seeds fixed, listed in the output). Full grid on P1 only.
- P2 and P3 at zero offset and all four stand-offs, 10 draws each (posture check).
- Zero-noise sign and scale cells: x, y and yaw at +/-60 mm and +/-20 deg, pitch and roll 0, with depth noise, dropout and extrinsic error all switched off. These are run first and must pass before the noisy grid (see the check below).

### Estimators (all policy-side, no truth input)

- E1, depth fit as-is: navigation.rack_front_gap with the engine's nominal noise spec (NOMINAL_NOISE), last_range = the nominal range 0.50 m, heading seed 0 (the +/-6 deg vote window of rack_front), level attitude from IMU roll and pitch with yaw zero (the same as carry.dest_fit_attitude, default path), a robot-only kinematic model, and the part and robot masks below.
- E1s, depth fit with a seed sweep: the same fit over heading seeds {-0.35, -0.175, 0, +0.175, +0.35} rad (about +/-20 deg). Accepted only if at least two seeds accept and agree within 10 mm and 1 deg; the reported value is the median over accepting seeds; otherwise refused.
- E2, tags only: the tag layout below, detected in the RGB frame, solvePnP (start_tag.estimate_body_pose machinery) with the same level attitude; refused with fewer than one tag.
- E3, both: E1s and E2 together. Accepted only if they agree within 10 mm and 1 deg; the reported value is E1s. Disagreement refuses.

Mapping from the depth fit to the base pose (in world axes, with the level frame whose origin is the base): x = 0 - b, where b is the fitted plane distance in the robot's level frame; y = -0.150 - e, where e is the gap edge; yaw = s * a, where a is the fitted plane angle and s = +1 or -1 is the sign fixed by the zero-noise check. Constants come from the CAD above only. The zero-noise check fails the pre-registration if the recovered slope on x, y or yaw is not within 0.02 of +/-1, or the residual at the zero offset exceeds 1 mm or 0.1 deg. A failure stops the study and is reported as a failed check, not fixed by re-fitting constants.

### Masks (policy side)

- Robot mask: a render of the robot alone (rack and part geometry hidden by geom group) at the encoder pose and the level attitude; pixels whose observed depth is within 20 mm of the robot-only depth are removed.
- Part mask: a render of the held part alone at the in-hand estimate; pixels within 20 mm of the part-only depth are removed, and the 20 mm dilation is the fit's own band.
- Scoring only: the unmasked fit is reported alongside, so the effect of masking is visible (also reported as a false-accept count).

### Tags (the destination board is hypothetical)

- No destination tag exists on any branch (grep of all refs/heads for apriltag, and the layouts in start_tag.py, which are source-side only). The study therefore adds a hypothetical destination board, in the render model only, on the header front face (x = 0, z = 1.355 m): two tags of 80 mm (layout 'dest_pair80', ids 2 and 3) at y = -0.27 and -0.50 m. This is not in the committed scene and is not a design proposal. The placement is an assumption, and the tag result is an upper bound for a board of that size.

### Accuracy requirement (task 3, computed from the existing data, before the study)

- Insert clearance at the mouth: about 8 mm (39bc, 39bg, the 39bi per-stage numbers: 41.8 mm at the mouth, 7.95 mm at insert, 26.2 mm re-aimed).
- In-hand budget: 3.4 mm and 1 deg (reestimate BUDGET_MM and BUDGET_DEG).
- Lever arm: the part sits about 0.50 m from the base along the arm's reach. One degree of base yaw moves the part 8.7 mm. The remaining budget after the in-hand budget is 8 - 3.4 = 4.6 mm, so the base yaw limit is about 4.6 / 500 rad = 0.53 deg, and the lateral limit is 4.6 mm (x, y, each).
- Planner window (39bc and 39bg): the E region at 6/7 is lateral [-0.03, 0] m, forward [0, +0.08] m, yaw [-8, +2] deg. The planner tolerance is therefore not the binding number; the 8 mm clearance is.

### Pass rule (pre-registered)

- An estimator meets the insert need at a cell if the accepted estimates satisfy |ex|, |ey| at most 4.6 mm and |eyaw| at most 0.53 deg at the 95th percentile over the 10 draws.
- Accuracy statements are per estimator and per stand-off. A false accept is an accepted estimate with an error above 10 mm or 1 deg (the false-accept rule in the task brief). The failure rate is the refused fraction.
- Median, p95 and max are reported for x, y and yaw. No all-cells verdict is applied; the cell-wise table is the result.

### Not claimed

- No simulation run, no control change, no bench or engine change.
- The render model's destination board is hypothetical. The rack and part geometry are the stocked model; the policy-side CAD is the same model's geometry.
- Latency is not simulated.

### 39bm amendment 1 (pre-registered before any estimator number; written 2026-12-21 23:20 EST by `date`)

Reason: the coordinator's correction. The end post is usable only for the end column of openings. Lateral must not rest on the end post for interior openings, and the estimator must never fall back to odometry silently.

- Rack model is an input (CAD: lateral plate positions and posts, front plane x = 0, pitch read from the plate list). No slot name is hard-coded in the estimator. The destination has 7 lateral plates at y = -0.177, -0.318, -0.459, -0.600, -0.741, -0.882, -1.023 m (pitch 0.141 m, 6 columns), two end posts at y = -0.162 and -1.038 m, and 3 rows of openings: 18 openings in all.
- Lateral sources, reported per axis: `end_post` (the post face, used only when the lattice match puts the view on an end column), `divider_lattice` (front-plane edges matched to the full CAD lattice of plates and posts), `tags` (the hypothetical board, see above). The estimator reports which one gave y.
- Pitch ambiguity: the observed front-plane edge set is matched to the CAD lattice by translation. The match is accepted only if the best translation residual is at most 5 mm and the second-best candidate (a different lattice index) has residual at least 10 mm worse. Otherwise refuse with reason `pitch_ambiguous`. Odometry is not an input, so there is no odometry fallback.
- Study coverage: lateral stance shifted by whole columns (k pitch, k from 0 to 5) and the robot at each of the 18 openings, at zero noise (one draw per opening and posture, the sign/scale and pitch checks). Full noisy grid at the D01 opening (end column) and at one interior opening (k = 3). The D01 end-column result alone is not reported as the destination answer.
- Scoring: a wrong-column answer (lateral error above half the pitch, 70.5 mm) that is accepted is a false accept, counted separately from the 10 mm / 1 deg rule.
- Fused lateral and tags disagreement refuses (rule as in the pre-registration above).
- The mapping for y is therefore y = lattice_plate_or_post_y - e, with the matched lattice index and e the observed edge in the level frame, instead of the single post face. The sign and the zero-offset residual rule stay as stated above.

Correction (heading of amendment 1): the `date` output at its commit (e15534b4) was 2026-12-21 22:55 EST, not 23:20 as written above. The content is unchanged; this line supersedes the heading time.

### 39bm amendment 2 (pre-registered before any estimator number on the grid; written after a diagnostic bias check, disclosed; date below)

Diagnostic run before this amendment (not a grid result): on the zero-noise render at the P1 posture, the seed -0.35 fit gave the plane angle -20.45 deg against truth -20.5 deg (sign +1 confirmed), and a plane distance 11 mm short of the truth x. At the cells with true yaw -40 deg, the seed window of +/-6 deg around -20 deg could not reach the plane. Those two facts change three things, fixed now:

- Seeds. The true yaws in the grid span -40 to 0 deg (posture yaw -20.4 deg plus offsets -20 to +20 deg), so the seed set is SEEDS = (-0.70, -0.525, -0.35, -0.175, 0.0, +0.175) rad (-40 to +10 deg, 6 seeds, each window +/-6 deg). The 2-seed agreement rule of the first pre-registration is withdrawn: with 10 deg seed spacing only one seed usually contains the true plane, so that rule would refuse nearly everything.
- Seed selection. Each seed that gives a lattice-confirmed fit is a candidate. The candidate with the most band points is taken. It is accepted only if the next candidate with a yaw more than 1 deg different has at most 0.8 times its band points; otherwise refuse with reason `seed_ambiguous`.
- Plane distance offset. A calibration offset b0 is measured once on the zero-noise render at P1 and zero offset (the true x minus the fit's -b) and fixed for all cells. It is a single constant from CAD-free truth at calibration time, not fitted per cell. The zero-noise check then requires, for the P1 zero-offset, residual at most 1 mm after b0 and the slope of x on the grid offset within 0.02 of 1. Failure is reported as a failure of the check.
- Lateral. The lattice match needs at least 2 strips and is accepted only when unique. The lateral error at zero noise is reported as-is; it is not calibrated per opening (no per-opening constant).
- The first pre-registration's mapping for x (x = front_x - b) and yaw (yaw = +a) stands; the yaw sign is +1 by the check above. The y mapping (y = C - e) stands and is the one the zero-noise check tests.
- Everything else (grid, noise model, masks, tags, both-rule, pass rule, reporting) is unchanged.

### 39bm amendment 3 (pre-registered before any noisy grid result; compute budget; written 2026-12-21 late evening by `date`)

Reason: timing of the noisy grid. One draw (3 frames, depth fit with 6 seeds, masks) takes about 3 s, so one 10-draw cell is about 30 s. The full 243-cell 5-D grid at all four stand-offs is about 8 h of compute and does not fit the session.

- Insert stand (s = 0): the full 5-D grid of 243 cells, 10 draws each, as first pre-registered. Split into 3 shards.
- Stand-offs (s = 0.10, 0.15, 0.20 m): the 3-D grid of x, y and yaw (27 cells), tilt zero, 10 draws each, otherwise identical. The tilt axis at stand-offs is reported as not run.
- Postures P2 and P3 at zero offset, all stand-offs, 10 draws each (as first pre-registered).
- Estimators on the grid: depth_seed0 (as-is) and depth_sweep. The tags and both estimators are run on the zero-noise cells and on one noisy cell at the nominal pose, because no tag board is in view (see the tag visibility result, reported as found).
- Calibration constant x_bias_m = +0.0019 m: measured once from the zero-noise nominal cell (truth x -0.4984 m, depth sweep x -0.5003 m). Fixed for all cells.

### 39bm amendment 4 (bug fixes found by review before any valid grid result; written by `date` at commit time)

The first grid run (amendment 3 schedule) used code with bugs found in review. Its numbers are void and are not reported. Fixes, none chosen by result:
- Height frame: rack_front gates z relative to the pelvis, so the level pose now sets pelvis z = 0 (the pelvis height is not used by the fit). The first zero-noise check had used the real height, which admitted floor points.
- Range: the nominal range is 0.50 m plus the commanded stand-off (policy-side plan), not the true x. Before, the fixed 0.50 m refused stand-offs for a reason unrelated to the estimator.
- Depth mode now fuses x and yaw across frames (y never available); the tag/depth comparison uses x and yaw only (the old y comparison was a no-op).
- Policy model loads its own copy from the XML (the caller's model groups are untouched).
- Cell noise draws use the global cell index (shards no longer share draws); output file opened for write (no mixing of runs).
- Calibration: x_bias_m is re-measured from the fixed zero-noise nominal cell: the depth sweep gives x 0.42 mm above truth, so x_bias_m = -0.00042 m. The same cell gives yaw -0.39 deg; a constant yaw offset is reported, not calibrated (the sign check stands at +1).
- Tags: 0 of the zero-noise frames see a tag (the header board is outside the camera view). Tags and both are reported as not seen, not as results.
- Lateral y: not observable from depth in this geometry (the earlier explanation in amendments 1-2 about the lattice was made with the wrong height frame and is withdrawn; y remains refused).

## 39bn. Pre-registration: whole-rack registration of head depth to the destination CAD, with refusal rules, split and grid (pre-registered 2026-12-21 23:30 EST by `date`, before any estimator error number exists)

Status: development; diagnostic; offline; no simulation run beyond rendering and ray-casting of the CAD; no control change; no engine change; no pass claimed; gate pending. Thresholds and the final grid are set by dated amendments below; this entry fixes the method, the forms of the rules, the metrics, the split and the design.

### Checked before this entry (geometry and prior work; no error statistic)

- Destination rack, from the model (read as CAD geometry): 42 box geoms in the rack body. All front faces lie in the plane x = 0 (plates, cheeks, posts, header, shelves). Lattice plates and cheeks at y = -0.177 - 0.141 k (k = 0 to 6), i.e. -0.177, -0.318, -0.459, -0.600, -0.741, -0.882, -1.023; end posts at y = -0.162 and -1.038 (15 mm off the lattice). Side panels at y = -0.162 and -1.038 (robot-facing faces at -0.1525 and -1.0475), x from 0.03 to 0.80, z from 0.40 to 1.40: large lateral faces.
- Opening layout (corrects 39bm amendment 1, which said 3 rows of 6): two tall rows of 6 openings (dividers at z 1.17 and 0.884), then three short rows of 2 openings each (single centre divider at y = -0.600, cheeks at -0.188 and -1.012; dividers at z 0.693, 0.597, 0.501). Total 6 + 6 + 2 + 2 + 2 = 18 openings. Row shelves at z 1.027, 0.741, 0.645, 0.549, 0.453.
- Need (39bm): lateral 4.6 mm and yaw 0.53 deg, derived from the same 4.6 mm budget (0.53 deg times a 0.50 m lever is 4.6 mm). Both at their limits together move the part about 9.2 mm, so the two limits double-count. Added here: the part-point lateral error e_part = ey + 0.50 * eyaw (rad), signed (a base yaw error moves a point 0.50 m ahead laterally by 0.50 eyaw).
- Divider-wall method of the other agent (extract-p23 NOTES 54.0, read only): wall faces with |n_y| > 0.8, a common offset scanned within one pitch, and a constant C_BIAS = 4.9 mm fitted from truth values at seeds 562 to 564. That constant is truth-fitted and in-sample (S07 is the out-of-sample check). Not reused here; the sub-mm claim there is in-sample.
- Engine latency: the only latency in the engine is TACTILE_LATENCY_TICKS = 20 ms (tactile). There is no camera latency model. No value is invented; latency is not simulated and is bounded analytically (base speed times frame age) in the report only.
- Previous review items 7, 12 and 13: the review record is not in this worktree or in the notes (NEXT_AGENT.md is the general project handoff). Their content is unknown here, so their status is not claimed. The fixes that can be identified (39bm amendment 4) are kept.

### Method (fixed here)

- M1 Inputs (per frame): head depth (270 by 480), encoder joints (43), IMU roll and pitch, pelvis height h from encoder kinematics, in-hand estimate of the held part in the wrist frame, nominal head-camera intrinsics (fovy 42) and extrinsics, the rack as a list of axis-aligned boxes (centre, half sizes) in the workcell frame, the robot model for masks, and the commanded stand-off s (sets the coarse x centre only). No truth, segmentation, object identifier or odometry. The rack model is a parameter; no slot names appear in the estimator.
- M2 Level frame L: pelvis origin, roll and pitch from the IMU, yaw zero. Observed points p_L come from the depth and the level-frame camera pose from encoders. Robot mask (robot-only depth render within 20 mm) and held-part mask (part render at the in-hand estimate within 20 mm) are removed. Valid range 0.15 to 3.0 m.
- M3 Unknown: theta = (x, y, yaw) of the base in the workcell frame; base origin b = (x, y, h); world point P = b + Rz(yaw) p_L; camera origin O = b + Rz(yaw) O_L; ray direction D = Rz(yaw) D_L (z is depth along the ray).
- M4 Coarse stage (pooled over the 3 frames, subsample 600 valid points): grid yaw -40 to +10 deg step 2.5 deg (21 values), x = -(0.50 + s) plus -0.10 to +0.10 step 0.05 (5 values), y -0.10 to +0.10 step 0.02 (11 values). Score = fraction of points within 12 mm of the rack surface (nearest sample of a KD tree over the box faces at 5 mm spacing, built once from the CAD). Keep up to 3 distinct modes (yaw differing by more than 2 deg or y by more than 0.03 m).
- M5 Refinement (Gauss-Newton on point-to-plane): for each mode, ray-cast the boxes from the camera at theta for up to 2000 valid rays per frame: predicted depth t_k and outward normal n_k of the first face hit. Residual r_k = n_k . (P_k(theta) - Q_k), Q_k = O + t_k D; Jacobian row (n_x, n_y, n . (z x (P_k - b))). Tukey biweight IRLS, scale tau_k = max(6 mm, 3 sigma(z_k)), sigma from the nominal depth model (floor 0.6 mm, disparity 0.08 px, baseline 0.07 m). Re-cast and re-solve up to 15 times; converged when the step is below 0.2 mm and 0.02 deg.
- M6 Pitch alias: after the best refinement, refine again from (x, y + 0.1410 and y - 0.1410, yaw). Each is scored as in M7 and compared (R5).
- M7 Two-sided score: per ray k with valid observed depth z_k and predicted hit t_k (infinite when none): agree if |z_k - t_k| <= tau_k; near violation if z_k < t_k - tau_k (observed surface in front of the model rack); far violation if t_k < z_k - tau_k (model rack predicted where the observed surface lies behind it). Rays with no predicted hit and a valid observation are neutral (floor, background). Score S = (agree - near - far) / N, N = number of valid rays. Inlier share = agree / (agree + near + far) over rays where the model predicts a hit.
- M8 Information: H = sum over inlier rays of w J J^T at the solution. Predicted sigma per axis = sqrt(diag(H^-1)) times the inlier RMS. This is the visible-area-per-axis measure.
- M9 Frames: each frame is refined from the pooled solution; the reported pose is the median of the accepted frames.

### Refusal rules (form fixed here; thresholds in an amendment, fixed on the dev split before any test number)

- R1 Residual: inlier RMS (depth-along-normal, metres) at most r_max.
- R2 Inlier share: at least f_min.
- R3 Information per axis: predicted sigma_x, sigma_y and sigma_yaw (M8) each at most their maximum (sigma_yaw in degrees).
- R4 Frame disagreement: the largest deviation of any frame's x, y or yaw from the median is at most d_xy and d_yaw.
- R5 Ambiguity: refuse 'pitch_ambiguous' when the best alias (M6) has S at least S_best - m_alias; refuse 'seed_ambiguous' when a distinct coarse mode refines to S at least S_best - m_alias. Also refuse 'no_converge' and 'too_few_points'.
- No odometry fallback: any refusal returns no value on that axis.
- A priori values (before dev): r_max 3 mm; f_min 0.5; sigma_x max 5 mm; sigma_y max 2.5 mm; sigma_yaw max 0.2 deg; d_xy 3 mm; d_yaw 0.3 deg; m_alias 0.05. The dev split may change these; any change is a dated amendment that quotes the dev numbers.

### Split (fixed here)

- Dev: cells with even index in the design (M11), draws 0 to 4, all stand-offs at posture P1. Test: cells with odd index, draws 5 to 9, all stand-offs at P1; and the P2 and P3 zero-offset cells, draws 0 to 9.
- Zero-noise sign and scale checks (x, y and yaw at +/-60 mm and +/-20 deg, tilt zero, no noise) are debugging only and run first. Thresholds are set on dev and frozen before the test numbers are computed; the test numbers are computed once.

### Design (M11, fixed here)

- Per stand-off s in {0, 0.075, 0.10, 0.15, 0.20} m: 31 cells. 27 cells at x, y in {-60, 0, +60} mm, yaw in {-20, 0, +20} deg, zero tilt; plus the 4 roll and pitch corners (+/-4 deg each) at the centre x, y and yaw. 10 draws each (5 dev, 5 test where applicable).
- Why reduced: the full 243-cell 5-D design at 5 stand-offs with 10 draws is 12150 estimates, too many for the 30-minute limit at the measured cost. The 31-cell design keeps every main effect of x, y and yaw, and tests the tilt interaction only at its corners (tilt effects are expected to be close to linear within +/-4 deg).
- P2 and P3 zero offset, all stand-offs, 10 draws (test split).
- Openings: zero-noise at all 18 openings (base lateral position shifted by the opening centre relative to the P1 opening; the arm and part posture are held; only the base position changes, so the rows change only the rack geometry in view). Noisy: the 31-cell design at one tall interior column (k = 3) and one short-row opening, 5 draws, s = 0. End openings are the tall columns k = 0 and 5 and both short-row openings (cheek-bounded); interior openings are tall columns k = 1 to 4.
- As-built rack error: 31-cell design at s = 0, plates, cheeks and posts displaced by U(-2, +2) mm per axis per geom per draw (sensor side only), 10 draws.
- Source ablation: 9 cells (x, y in {-60, +60} mm and yaw in {-20, +20} deg, plus the centre) at P1 s = 0, 5 draws, each source alone and all on: depth noise only; camera rotation only; camera translation only; IMU roll and pitch only; in-hand only; rack as-built only; all.
- Frame count: 1, 3 and 9 frames, with all sources on and with depth noise only, on the same 9 cells.

### Error and noise model (as 39bm, reused from the engine)

- Depth noise and 5 percent dropout (navigation._sensor_depth, nominal spec); head extrinsic error per draw: rotation U(-0.5, +0.5) deg per axis and translation U(-3, +3) mm per axis (navigation._head_extrinsic on the sensor copy only); IMU roll and pitch sigma 0.1 deg (assumed); pelvis height sigma 2 mm (assumed); in-hand U(-3.4, +3.4) mm and U(-1, +1) deg per axis (39bk budget). Latency: not simulated (see above).

### Metrics (per estimator, per stand-off, per opening class)

- ex, ey, eyaw (mm, deg) of accepted estimates: median, p95, max; refusal rate.
- False accepts: accepted with |ex| or |ey| over 5 mm or |eyaw| over 0.5 deg (rule A); and over 10 mm or 1 deg (rule B). Wrong-column accepts (|ey| over half a pitch, 70.5 mm) are counted separately.
- e_part = ey + 0.50 eyaw: median, p95, max (signed and absolute).
- Need per cell (test split, 10 draws, accepted estimates): met if p95 |ey| is at most 4.6 mm, p95 |eyaw| at most 0.53 deg and p95 |e_part| at most 4.6 mm. A cell with refusal over 50 percent is reported as not met regardless.
- Breakdown of errors by source: from the ablation, the error of each source alone and of all sources together. Averaging: error versus frame count.
- Runtime: wall time per estimate on this machine (median and p95 over the calls of a run, single process). Not onboard timing.
- Visibility table: per posture and stand-off, the visible rack fraction, the count of rays on each face class (front, divider side, side panel, post), and the predicted sigma per axis.

### Leakage test (fixed here)

- The parent renders a bundle (depth, joints, IMU, in-hand, rack boxes, robot model path, stand-off) and writes it with a labelled truth block (separate key). A child subprocess imports only the estimator module and numpy, reads the bundle, and must return an accepted estimate. Its output bytes must be identical when the truth block is altered and when it is removed.

### Interface (fixed here; written in the module)

- trimstack/rack_register.py: register_base(frames, rack, robot, calibration, stand_m) returns a dict with ok, reason, x_m, y_m, yaw_rad, per-axis sigma, the per-frame records and the score for the best and alias candidates. Inputs are arrays and geometry; no simulator object is accepted.


### 39bn amendment A (written 2026-12-21 23:39 EST before any dev or test number; disclosed changes made after smoke runs)

Smoke runs (not counted, not scored): zero-noise and noisy runs on 3 to 9 cells (1 to 2 draws) at P1, s = 0. These were used only for debugging and timing. Disclosed here:

- Runtime (A1): the first zero-noise smoke gave 4 to 7 s per estimate. Machine load at the time: load average about 43 on 32 cores (shared workstation), so wall times are inflated. Changes made for runtime: pooled coarse points 300 to 150 and ray budget per frame 2000 to 600; the coarse score now uses the exact box signed distance (vectorised over x and y for each yaw) instead of a KD tree over face samples. The grid (yaw step 2.5 deg, x step 0.05 m, y step 0.02 m) is unchanged. These are numerical settings, not thresholds.
- Edge exclusion (A2, new in the method): observed pixels with a depth jump over EDGE_M = 0.03 m to a 4-neighbour, or next to an invalid pixel, are neutral (excluded from the score and from the residual). Reason: in one noisy smoke cell the inlier share was 0.47, and most violations were on depth discontinuities. After the change the share on the other smoke cells rose from 0.46 to 0.69 to 0.94. The one cell (dx +0.06, dy -0.06, yaw -20 deg offset) stayed near 0.48 (see A3).
- Diagnostic on that cell (A3, one draw, the same frame; truth pose; the cell is not in dev or test): the inlier share at the true pose by error source alone. None (clean): 0.98; camera rotation only: 0.55 (rms 3.2 mm); camera translation only: 0.71; IMU only: 1.00. So the head-camera extrinsic error (rotation U(-0.5, 0.5) deg per axis) is the dominant cause of low share and high residual, and the share and residual rules will refuse for this reason. This is a finding about the method, not a bug: the estimator uses the nominal extrinsics by design. It is reported in the error-source ablation.
- Yaw range (A4): at P1 the true yaw is -20.5 plus offsets, so the lowest true yaw is -40.5 deg, 0.5 deg outside the coarse range (-40 to +10 deg). The coarse range is kept; the refinement converged on the -40.4 deg case in smoke (error 0.2 deg from the start). Reported as-is.
- Tilt convention (A5): the level frame is Ry(pitch) Rx(roll), the composition the simulator uses for the posture quaternion (scipy extrinsic 'xyz'). The other order differs by about 0.1 deg in yaw for 2.5 deg roll and pitch; the module uses the simulator's order from the start, and this is stated as an assumption for the IMU convention on any real robot.

Thresholds: unchanged from 39bn (r_max 3 mm, f_min 0.5, sigma_x 5 mm, sigma_y 2.5 mm, sigma_yaw 0.2 deg, d_xy 3 mm, d_yaw 0.3 deg, m_alias 0.05). The dev split sets any change (next amendment, with dev numbers).

Grid and split: as 39bn (31-cell design, 10 draws; dev = even cell index with draws 0 to 4 at P1, all stand-offs; test = odd cell index with draws 5 to 9 at P1 and the P2 and P3 zero-offset cell (index 13) with draws 0 to 9).


### 39bn amendment B (threshold selection rule; written 2026-12-21 23:42 EST before any dev statistic is read)

- Rule (fixed now). The thresholds are chosen on the dev split only, by one criterion, and frozen before the test split is scored. The candidate set is the product of: r_max in {2, 3, 4, 6} mm; f_min in {0.3, 0.4, 0.5}; sigma_x max in {3, 5, 10} mm; sigma_y max in {1.5, 2.5, 5} mm; sigma_yaw max in {0.2, 0.4, 0.8} deg; d_xy in {3, 6} mm; d_yaw in {0.3, 0.6} deg; m_alias in {0.02, 0.05, 0.10}.
- Criterion. A candidate is admissible if, on the dev accepted estimates, (a) there is no false accept over 10 mm or 1 deg (rule B), and (b) at most 2 percent of the accepted estimates are over 5 mm or 0.5 deg (rule A). Among admissible candidates, choose the one with the lowest dev refusal rate. Ties are broken toward the a priori values, then toward the smaller r_max. If no candidate is admissible, no threshold set is chosen and the rule-B and rule-A failures are reported as they are (the a priori values are then the reported values).
- Re-scoring from stored data: frame-level RMS, inlier share, sigma, and the alias and mode scores are stored per frame and per cell, so the rules are re-applied offline with the same formulas as in the module (R1 to R5 in order). The pitch and seed ambiguity rules are re-applied with the stored alias scores.
- Dev split as in 39bn and amendment A: dev = P1, even cell index, draws 0 to 4, all five stand-offs (400 estimates).
- The test split is scored once after the choice is frozen. Any later change is a new amendment and is reported as a change of method.


### 39bn amendment C (results so far, review findings, status; written 2026-12-22 00:06 EST after the full run and the independent review, before any fix)

Status: NOT SCORED AS A PASS OR FAIL. The numbers below come from code with the defects listed here. They are reported as provisional. No claim of meeting or missing the need is final until the fixes below are in and the dev, test and extra runs are repeated under a new amendment.

Runs completed (store roles only): dev (P1, even cells, draws 0 to 4, five stand-offs, 400 estimates); test (P1 odd cells draws 5 to 9, five stand-offs; P2 and P3 at cell 13 draws 0 to 9; 475 estimates); openings zero noise (8 distinct base positions, three postures); openings noisy (tall column k=3 and short column A, 31 cells x 5 draws, s=0); as-built rack alone (31 cells x 10 draws); source ablation (9 cells x 5 draws, seven configurations); frame counts (3 cells x 5 draws, 1 / 3 / 9 frames).

Provisional results (accepted estimates, a priori thresholds, P1 policy posture, test split, per stand-off):
- Accepted 236 of 375 (refusal 37 percent) at P1; the rule-B false-accept count is 0 everywhere; rule-A false accepts are 67 of 236 (28 percent of accepted).
- p95 of |x|, |y|, |yaw| and |e_part|: about 6.0, 5.1, 0.65 deg and 6.4 mm at P1; the need (4.6 mm, 0.53 deg, e_part 4.6 mm, p95 per cell) is met in 11 of 75 P1 cells. Not met at the stated accuracy.
- Dev (a priori): same picture (p95 y 5.3 mm, yaw 0.47 deg, e_part 6.5 mm at s = 0).
- Chosen thresholds on dev under amendment B: r_max 2 mm, all else a priori. Admissible, but the candidate accepts only 4 of 95 at s = 0 and 0 to 2 at s >= 0.075 (refusal about 96 to 100 percent). Reported as the criterion's outcome; it leaves no usable accuracy sample. The criterion is therefore not a useful selector and should be revisited by amendment.
- Zero-noise openings: the eight distinct positions give errors below 0.6 mm and 0.02 deg where accepted; the tall columns k = 2 to 5 refuse as pitch_ambiguous (the alias check).

Error source (ablation, P1 s = 0, 9 cells, a priori thresholds; median and p95 of |ey|, |eyaw| and |e_part|):
- Depth noise only: y p95 1.0 mm, yaw p95 0.05 deg, e_part p95 0.75 mm (all nine cells met the need).
- Head-camera rotation only (U(-0.5, 0.5) deg per axis): y p95 3.1 mm, yaw p95 0.60 deg, e_part p95 4.9 mm. One false accept over 10 mm (x 20 mm).
- Head-camera translation only (U(-3, 3) mm): y p95 2.9 mm, yaw p95 0.02 deg, e_part p95 3.0 mm.
- IMU roll and pitch, in-hand, as-built rack alone: each under 2 mm and 0.2 deg at p95.
- All sources together: y p95 5.4 mm, yaw p95 0.60 deg, e_part p95 6.4 mm (1 of 9 cells met).
- Reading: the camera extrinsic error, which is constant within a draw, dominates the yaw error and most of the lateral error. Averaging frames (1, 3, 9 frames) reduces only the depth-noise part (depth-only errors fall from p95 about 0.5 to 0.6 mm on x; with all sources the errors do not fall with frame count). Frame count 1 did not run because of defect 3 below.
- Runtime (dev and test, 875 estimates, machine load about 45 on 32 cores): median 1.19 s, p95 1.80 s per estimate, three frames. Above the 0.5 s aim. Not onboard timing.

Defects found by the independent review (all open; the results above are provisional until these are fixed):
1. Wrong-column accept (method gap): the coarse y grid is absolute (plus or minus 0.10 m), and the alias test covers only one pitch with no floor on the score. A tall-column opening (k = 3, s = 0, 5 draws) accepted one estimate with ey = +287 mm (about two pitches; best S 0.016). The coarse grid must be centred on the commanded lateral position, the alias search must cover the full lattice, and an absolute score floor must be added. Fix by a new amendment before any re-run.
2. Convergence not enforced: the 'converged' flag is recorded but not used; R5 requires a no_converge refusal for non-converged frames. Four dev frames were accepted non-converged. To be refused in the module and in the offline scorer.
3. Frame minimum: FRAMES_MIN = 2 means one frame can never succeed, so frame count 1 is not a valid arm. Make it a parameter or drop that arm by amendment.
4. Visibility helper: the rack-only render does not call mj_camlight (camera pose zero, image difference about 0.8 m), and geometry group 5 is all non-robot geoms, not rack only. Not run; to be fixed before any visibility table.
5. Scorer: the stored records do not include the mode scores or the alias information needed for a full offline re-score of R5, and records refused early by pitch ambiguity have no frame statistics. The threshold search therefore uses the stored decisions for these and is not a complete re-score (amendment B wording is not met in full). Fix: store all statistics before deciding.
6. Sensor render (study side): the simulator's multi-sample antialiasing offsets the depth sample by about (+0.125, -0.375) px. On a plane scene this gives about 0.5 mm error; probably the source of the +0.4 to +0.8 mm zero-noise lateral bias. Fix: offscreen samples set to zero on the sensor model only; not corrected in the estimator.
7. The frames design ran 3 cells (the 39bn text said the same 9 as the ablation). Stated here; to be aligned.
8. Default sources include the as-built rack, so all dev and test records contain it. The as-built displacement also moves all 42 target geoms, not only plates, cheeks and posts. Fix: default excludes rack; displacement limited to plates, cheeks and posts.
9. Random seeds: draws are independent within a run, but opening, ablation and frame runs reuse the P1 random streams for the same cell index and draw; IMU, height and in-hand errors are drawn once per draw and shared by all frames, so the frame-count arm sees depth noise only. Fix: seed on the full configuration and disclose the shared error terms.
10. Scorer keys: shifted-opening records carry no opening label, so they merge with P1 cells if globbed together. Fix: key on the lateral shift.
11. Scorer: no stand-off or opening breakdown in the score file itself (done here only in the scratch table builder); no signed e_part.
12. Coarse grid: the yaw step (2.5 deg) is larger than the 2 deg 'distinct' limit, so neighbouring grid cells count as separate modes (in 100 of 400 dev records the three modes lie within 5 cm and 5 deg of each other). This follows M4 as written; it weakens the seed check and is to be stated.
13. Leakage test: the bundle used (cell 18 draw 0) is refused, so the child returns no estimate and the test proves little. The child does not read the truth block at all. Fix: use an accepted bundle (cell 13) and check that the truth block is ignored by construction.
14. Two test-scoring logs were written (one with the a priori thresholds, one with the dev choice). Amendment B allows one scoring; both are kept and labelled.
15. Nits: M8 specifies a weighted information matrix but the code is unweighted; ALIAS_MIN_DY_M (0.05 m) is not pre-registered; the calibration argument of the signature is absent; PITCH_M is a rack constant inside the estimator; surface_tree is unused.

Checks passed by the reviewer: the Jacobian and its signs (numeric check, difference about 6e-12); raycast normal sign and parameter (depth along the ray); level-frame quaternion convention; mask restoration and ray copies; no truth or rack names in the estimator; decide() at a priori thresholds reproduces all 400 dev records. Unit tests: 11 of 12 pass; the leakage test fails on defect 13 and is not yet a valid test.

Not done in this entry: the AprilTag study (task 4). The depth need is not met and this step was to follow only if it was missed; it is not run and no tag result is claimed. Latency: not simulated. The previous review items 7, 12 and 13 could not be located.

Next steps (new pre-registration amendments before any re-run): fix defects 1 to 13; re-run dev, then test, then the extra runs; report per amendment B with the criterion revisited by amendment if it remains uninformative.

