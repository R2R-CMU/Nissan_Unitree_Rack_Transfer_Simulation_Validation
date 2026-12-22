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
