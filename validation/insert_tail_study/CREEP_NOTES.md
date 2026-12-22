# Short-trim in-hand slide during the carry: history, pad forces, remedies

Simulation only, development diagnostic. Not a gate, not a KPI, not a held-out run. Friction and solver profile unchanged.
Grasp: part1-83-66784-c80 (short trim), slot S15, stock rack, solver `stick` (impratio 50, as the gate profile; friction and geometry unchanged).

## Method (offline, existing engine records only; no new simulation)
- Part pose: the part's free-joint address is taken from the scene's joint order (XML document order, checked against the 260 logged qpos columns). Reference record: address 148 (`part_S15_free`), residual to the library pose 0.03 mm.
- In-hand distance and angle: the library pose of the grasp (`T_part_hand` inverted) against the logged pose, both in the wrist frame. Same definition as the coordinator's script.
- Pad forces (quasi-static reconstruction): at each logged frame (25 Hz), state set from the logged qpos, qvel from the central difference, controls from the bus log (1 kHz), `mj_forward`, then `mj_contactForce` per contact on each pad geom. Cone ratio = tangential / (mu x normal), with mu = contact sliding friction. Caveat: this is an instantaneous reconstruction, not the solver's own force history. It is accurate in still phases and approximate during transitions.
- Model check: pad friction in the scene is 1.7 for all three pads (pad_thumb, pad_middle, pad_index), not 1.0 for the thumb as in the brief. The contact friction is the larger of the two geoms, so the effective friction of the thumb contact is 1.7 at least. The brief's values are not used.
- Logged pad forces: the scene has no touch sensors, and the evaluation log has only a contact flag per pad. So forces come only from the reconstruction above.

## Table 1: in-hand history per phase (reference record R9312, then two other carry records of the same grasp)

Distance and rate are from the in-hand offset to the library pose. Posture is the gravity direction in the part frame (gp), the wrist-frame gravity (gw) is the same story. Finger values are joint position against bus command for the thumb (thumb_0/1/2), index and middle.

| Phase (R9312) | t (s) | dist mm | rate mm/s | rot deg | notes |
|---|---|---|---|---|---|
| close | 5.4-5.8 | 3.5 to 4.8 | +2.7 | 0.6 to 0.9 | fingers stalled on the part (index_0 position 0.10 against command 0.50) |
| withdraw | 6.7-9.4 | 4.7 to 14.5 | +3.7 | 1.2 to 4.8 | |
| turn trim downward | 9.4-11.0 | 14.5 to 16.1 | +0.9 | 4.8 to 5.1 | |
| hold for visual check | 11.0-18.0 | 16.0 to 17.9 | +0.27 | 5.0 to 5.8 | |
| carry posture | 18.0-19.5 | 17.9 to 22.7 | +3.2 | 5.8 to 7.3 | |
| carry walk, 19-35 s | 19.6-35 | 22.6 to 38.7 | +1.1 | 7.3 to 13.2 | thumb cone ratio median 0.17 |
| carry walk, 35-39 s | 35-39 | 38.7 to 44.4 | +1.2 | 13.2 to 15.3 | thumb N falls to 0 at 36 s; index comes into contact at 38 s |
| carry walk, 39-62 s | 39-62 | 44.4 to 45.6 | +0.04 | 15.3 to 15.2 | thumb not in contact; middle and index only |

Other records of the same grasp (same phase windows, carry walk):

| Record | Carry walk rate (19-62 s) | Hold rate (11-18 s) | Thumb contact fraction in walk | Rot at end | Direction (part frame) |
|---|---|---|---|---|---|
| R9312 | 0.53 mm/s average; 1.1 (19-35), 1.2 (35-39), 0.04 (39-62) | 0.27 | about 0.38 (lost from 36 s) | 15.1 deg | gravity in part frame moves from [0.8, 0.35, 0.48] to [0.86, 0.10, 0.50] |
| seed 9001 (record A; record B is identical data) | 0.52 mm/s average; 0.64 (19-35), 0.46 (35-39), 0.44 (39-62) | 0.42 | 1.00 | 11.5 deg | not recorded separately |
| seed 7 (record C) | 0.58 mm/s average; 1.37 (19-35), 0.30 (35-39), 0.21 (39-62) | 0.46 | 0.65 | 15.4 deg | not recorded separately |

The raised-hold rates available in this set are 0.27 (R9312, turned pose), 0.42 (seed 9001) and 0.46 mm/s (seed 7). The 0.39 to 0.47 mm/s quoted for the raised bench hold is consistent with the two seed records; the raised-bench run itself is not in this set.

The walk-window rates are consistent over seeds, so the slide is a property of this grasp rather than of one draw.

## Table 2: pad cone ratio per walk window (reconstructed; median, p90, fraction at or above 0.9)

| Record | Window | Thumb | Middle | Index |
|---|---|---|---|---|
| R9312 | 19-35 s | 0.17 / 0.56 / 0.03 | 0.29 / 0.48 / 0.00 | no contact |
| R9312 | 35-39 s | 0.75 / 0.80 / 0.00 | 0.35 / 0.52 / 0.00 | 0.77 / 1.00 / 0.46 |
| R9312 | 39-62 s | no contact | 0.21 / 0.28 / 0.00 | 0.22 / 0.58 / 0.02 |
| seed 9001 | 39-62 s | 0.09 / 0.11 / 0.00 | 0.49 / 0.65 / 0.01 | 0.33 / 0.58 / 0.01 |
| seed 7 | 39-62 s | 0.49 / 0.99 / 0.25 | 0.36 / 0.44 / 0.00 | 0.25 / 0.48 / 0.00 |

Normal forces in the walk: thumb 10 to 15 N, middle 6 to 8 N, index 3 N in the reference run (medians). The thumb lost contact in the reference at 36 s and stayed unloaded to the end of the carry.

## Answers to the four questions

1. Slide per phase. Most of the in-hand change is a single event at 35 to 39 s in the reference record (6 mm, while the thumb unloads), then little movement. The other two records slide at 0.2 to 1.4 mm/s with the thumb still loaded. Rates and directions are in table 1.
2. Stillness at 39 to 62 s. This is a two-pad grip (middle and index), not a three-pad one. The gravity direction in the part frame is close to the earlier pose but the thumb is no longer loading the part, so the slid pose is not more stable by the all-pads-loaded measure. The stillness reflects low cone ratios on the two loaded pads.
3. Real sliding or creep. In still phases the cone ratios are 0.1 to 0.5 median, with rare frames at or above 0.9. A sub-limit drift is soft-contact creep of the solver, not Coulomb sliding. Frames at the limit cluster at the thumb-unload transition (35 to 39 s in the reference), so that part of the slide is a real loss of grip, not creep. The still-phase drift is 0.04 mm/s (reference) to 0.44 mm/s (seed 9001); the second is larger than the first, which suggests creep sensitivity to the load pattern. The reconstruction cannot separate the solver's own creep from numerical error, so this is a measured bound, not a proof.
4. Finger command against position. The fingers stall on the part: at the close the index base joint is at 0.10 rad against a command of 0.50 rad, and the thumb and middle deviate by 0.1 to 0.4 rad. The mismatch shrinks by 40 s, when the thumb has already unloaded.

## Remedies (proposals, registered before any run; no run in this note)

R1. Higher thumb closure within the motor limits during withdraw, turn and hold, so the thumb keeps its normal force through 35 to 62 s.
   - Test: replay the reference grasp with the thumb command raised by 0.2 rad (within limits), on the same seeds 9312, 7 and 9001. Pass: thumb normal force above 1 N through 35 to 62 s in all three, and in-hand distance at 62 s at most 5 mm from the library pose.
   - Expected: this addresses the 35 to 39 s slide, which is the dominant term, not the creep.

R2. Updated in-hand estimate instead of a stronger grip: keep the grasp and update the in-hand pose estimate from the sensor path during the carry, as in Amendment 1.
   - Test: compare the estimated in-hand pose with the truth (evaluator only) at 39 to 62 s on the same three seeds. Pass: estimate error under 2 mm and 2 deg, with no change to the grasp.
   - Expected: this does not reduce slip; it keeps the carry from depending on the slip.

R3. Grasp nearer the centre of mass, chosen offline by the pad-load split: rank library grasps for the carry pose by the gravity moment about the grip, keep those with all three pads loaded in the static LP, then test the top one.
   - Test: one carry run of the top-ranked grasp on seeds 9312 and 7. Pass: in-hand distance at 62 s at most 5 mm, and cone ratio at or below 0.5 for every loaded pad in 39 to 62 s.
   - Note: the earlier near-COM regrasp study was inconclusive; this is a grasp choice, not a regrasp.

## Not done
- Pad forces from the solver's own history were not logged; the reconstruction is instantaneous.
- The thumb unload cause (arm or waist motion during walk) is not identified.
- The raised bench-hold run itself is not in the set; only seed records.
- No runs; no change of friction or solver profile.

## Correction, second pass (supersedes answers 1 to 4 above where they differ)

The earlier answer 1 ("mostly a single event at 35 to 39 s") is wrong. Most of the in-hand change is a steady rotation of the part about the grip during the walk, not a single slide. Answer 4 (R1 on the thumb closure) addressed the small part. The corrected numbers follow. All are offline reconstructions from logged states; no runs.

### 1. Motion decomposed: rotation about the grip, not sliding

Grip point G = [-175, -30, -3] mm in the part frame (the coordinator's grip point). Origin distance is from the library pose; grip motion is the motion of G in the hand frame. Lever origin to grip: 178 mm.

| Record | Window | Origin rate (mm/s) | Rotation rate (deg/s) | Grip-point rate (mm/s) |
|---|---|---|---|---|
| R9312 | hold 11 to 18 s | 0.3 | 0.10 | 0.01 |
| R9312 | walk 19.6 to 39.5 s | 1.1 | 0.41 | 0.10 |
| R9312 | walk 39.5 to 59 s | 0.1 | 0.13 | 0.02 |
| seed 7 | hold 11 to 18 s | 1.4 | 0.17 | 0.06 |
| seed 7 | walk 19.6 to 39.5 s | 1.0 | 0.38 | 0.12 |
| seed 9001 | hold 11 to 18 s | 0.5 | 0.14 | 0.07 |
| seed 9001 | walk 19.6 to 39.5 s | 1.0 | 0.19 | 0.12 |

Rotation rate times lever (0.178 m) reproduces the origin rate. Grip-point motion is 0.1 mm/s or less in every window: the part pivots about the grip. Table 1 of the first answer (mm/s rates) is therefore mostly rotation times lever.

Rotation axis of the part relative to the hand (hand frame, unit vector, reconstruction from the logged orientations):
- R9312 withdraw [0.46, -0.70, 0.55]; turn [-0.29, 0.58, 0.76]; walk [-0.37, 0.58, 0.72].
- Seed 7: withdraw [0.62, -0.26, 0.74]; turn [-0.40, 0.59, 0.70]; walk [-0.21, 0.41, 0.89].
- Seed 9001: withdraw [0.61, -0.19, 0.77]; turn [-0.30, 0.63, 0.71]; walk [0.11, 0.08, 0.99].
In all three records the walk and the turn share an axis close to the hand's vertical (|z| above 0.7 in the turn). The withdraw axis differs from the walk axis in every record (the angle between them is about 60 to 110 degrees); the walk axis is not the withdraw axis.

### 2. Contacts: the index link carries load, the index pad may not

Contacts were split by geometry: pad geoms (pad_thumb, pad_middle, pad_index) and bare link geoms (right_hand_thumb_2_link, right_hand_middle_1_link, right_hand_index_1_link). In the first answer the index pad was reported as "no contact", which is correct for the pad alone but wrong for the hand: the index link carries load.

Loaded fraction (N > 0.5 N per frame) by window:
- R9312, walk 19.6 to 35 s: index link 1.00, thumb pad 1.00, middle pad 1.00, thumb link 0.53, index pad 0.
- R9312, walk 35 to 39.5 s: thumb link 1.00, middle pad 1.00, index pad 0.35, index link 0.85, thumb pad 0.03.
- R9312, walk 39.5 to 59 s: thumb link 1.00, index pad 0.99, middle pad 1.00, index link 0.31.
- Seed 7, walk 19.6 to 35 s: thumb pad 1.00, middle pad 1.00, index link 0.96, index pad 0.28, thumb link 0.38.
- Seed 7, walk 35 to 39.5 s: index pad 1.00, thumb link 1.00, middle pad 1.00, thumb pad 1.00.
- Seed 9001, walk 19.6 to 35 s: middle pad 1.00, thumb pad 1.00, index pad 0.48, index link 0.69.

The index link does not lose contact in the walk on R9312 or seed 7. The index pad is loaded for about half of the walk and after 35 s it takes over. The coordinator's pitch-only log (index pad losing the part at about 10 s during the raise) is a different run and is not in these records.

Whether the rate correlates with the number of loaded contacts: with three records and about three windows each, no clean correlation is visible. The highest grip-point rates (0.10 to 0.12 mm/s) occur in walks with 3 to 4 contact groups; the still window after 39.5 s has the lowest rate with a 4-group grip on R9312. Not enough data to call it.

### 3. Torque about the grip, and which contacts resist it

Part mass 0.135 kg; centre of mass in the part body frame [5.9, 14.0, 7.3] mm (from the model). Gravity moment about the grip point: 0.11 to 0.12 N m on R9312 and seed 7 (lever 186 mm from COM to G), about 0.09 N m on seed 9001. Axis (part frame) at 19.6 s, R9312: [0.18, -0.86, 0.48]; at 59 s: [0.24, -0.94, -0.24]. The axis rotates over the walk, consistent with the pivot.

Torsional friction (MuJoCo friction[1]): 0.015 m for the pads, 0.005 m for the finger links; sliding friction 1.7 for pads, 1.0 for links, 0.65 for the part (model values, not the brief's values). Torsion utilisation (tau about the contact normal divided by torsional mu times N) is at most 0.01 for every contact in every walk window: the torsion limit does not bind. The moment about the grip is resisted by tangential friction forces at their lever arms, plus normal-force couples.

Moment balance about the grip (world frame, contact forces from the logged state):
- R9312, walk 19.6 to 35 s: gravity 0.114 N m; contributions: index link +0.073, thumb pad +0.047, thumb link +0.029, middle pad -0.023.
- R9312, walk 35 to 39.5 s: gravity 0.109; thumb link +0.119, middle pad -0.023, index pad +0.012, index link +0.010.
- R9312, walk 39.5 to 59 s: gravity 0.114; thumb link +0.072, index pad +0.038.
- Seed 7, walk 19.6 to 35 s: gravity 0.120; thumb pad +0.048, index link +0.040, index pad +0.018, middle pad +0.014.
- Seed 9001, walk 19.6 to 35 s: gravity 0.089; middle pad +0.227, thumb pad -0.094.

Caveat: the balance residual is 0.03 to 0.05 N m (about 40 to 50 % of gravity), so these shares are indicative only. The reconstruction does not close the moment balance well. The sign convention (force on the part equals +F) was selected by the residual: +1 gives 0.05 N m, -1 gives 0.24 N m.

### 4. Answer to the coordinator's point on creep

The low tangential ratios do not prove creep, because the pivot is about the grip and the torsion limit is not binding. The rotation is resisted by tangential friction at lever arms of several centimetres and by normal-force couples; the grip-point motion of 0.1 mm/s is consistent with compliant contacts accommodating the rotation. Whether that is solver creep or real compliance is the question for the fixture experiments; this note does not decide it.

### Remedies, replaced

R1 (thumb closure) is withdrawn. The remedy should address rotation, not sliding.
- R1': a wider contact triangle with the index pad (not only the link) loaded throughout the walk. Test: in the walk, index pad loaded above 0.9 of frames and grip-point rate below 0.05 mm/s, on seeds 9312, 7 and 9001.
- R2': rank library grasps offline by gravity moment arm about the grip (COM to G distance and the axis angle) and by contact spread (contact centroid to G distance); test the top-ranked grasp on the same seeds. Pass: rotation rate at 19.6 to 39.5 s below 0.2 deg/s and origin change at 62 s below 10 mm.
- R3 (updating the in-hand estimate, unchanged): a slow, measurable rotation can be compensated in the insertion plan. Test: as before (estimate error under 2 mm and 2 deg at 39 to 62 s against truth).
- Finger data: the index command stalls against the part (index base position 0.10 against command 0.50 at close, as before). Checked (reference record R9312): the index base joint (index_0, range 0 to 1.571 rad) sits at 0.10 to 0.14 rad through the carry, not at a limit; the index_1 joint (range 0 to 1.745 rad) sits at 0.26 to 0.27 rad. The command for index_0 is 0.50 at the close, falls to 0.06 to 0.11 from 36 s, and stays below the position in the walk. So the finger is blocked by the part during the close (command above position), and in the walk it is commanded less than its position, not held at a joint limit. A higher index closure is therefore not limited by the joint range.

### Still open
- The reconstruction moment balance does not close; shares are indicative.
- The pitch-only pad log (the coordinator's real log) was not used here; its index-pad loss at about 10 s is not in these records.
- The walk-phase cause (arm or waist) remains unidentified.
- No runs.

## Finger command after the close: torque, constant target, no reduction in the code path

Revision of the engine records: 9312 at d7b5273c, seed 7 at 0b859a60, seed 9001 at 720b6932. The code path below is from d7b5273c (trimstack/carry.py, policy.py, motion.py); the other two revisions have the same finger logic (checked by grep on the same names).

### 1. The logged "command" is a torque, not a position (correction of the previous sign question)
- All seven finger actuators are motors (gaintype 0, biastype 0, gain 1). The bus `ctrl` is the applied torque in Nm, not a position target. The earlier comparison of ctrl against measured position compared torque with position and is withdrawn.
- The pick law sets the torque as `cmd = ff + kp*(tgt - sensed) - kd*qd`, clipped to the joint limit (motion.py, finger gains kp = 10 Nm/rad, kd = 0.12; limit from the joint actuator force range: 2.45 Nm for thumb_0, 1.4 Nm for the others).
- Implied target `tgt = q + ctrl/kp` (feedforward and damping neglected):

| Joint | Target (rad), constant from the close to the end | Library close value |
|---|---|---|
| thumb_0 | -0.120 | -0.120 |
| thumb_1 | -0.572 | -0.575 |
| thumb_2 | -1.070 | -1.071 |
| index_0 | 0.149 | 0.148 |
| index_1 | 0.276 | not separately recorded here |
| middle_0 | 0.284 | not separately recorded here |
| middle_1 | 0.145 | not separately recorded here |

  The same constant targets appear in all three records (checked at close 5.4 s, check grip 6.0 s, hold 12 s, posture 19 s, walk 30 to 59 s).

### 2. Sign: index_0 is not pulled open
- Index_0 torque is positive (toward its target 0.149 rad, i.e. closing) at every logged time: +0.46 Nm at 6 s, +0.39 at 20 s, +0.26 at 30 s, +0.11 at 36 s, +0.08 at 45 s, +0.12 at 59 s (record 9312). Its position moves from 0.10 to 0.14 rad, toward the target, while the torque falls. The torque falls because the finger approaches its fixed target, not because the command changed.
- The index link contact force on the part is 7 to 8 N normal during the close and the first walk (6 to 20 s), falling to 2 to 4 N from 30 s. Contacts on the index link stay, with 1 to 7 contacts per tick.
- Torque peaks are well inside the limits: the largest index torque is 0.46 Nm against 1.4 Nm; the largest thumb_1 torque is 1.17 Nm against 1.4 Nm.
- Caveat: the sign of the contact force vector is not verified against the model convention; only magnitudes are reported here.

### 3. Where the target comes from, and whether the reduction was deliberate
- The target is the library's closed posture: `candidate['close']` (motion.py, close phase, shut_q). In the carry, the walk holds the hand at `self.target[hand_idx]` (carry.py, `_posture_law`, the hand is not in the ramp); `self.target` is the pick target, set at the posture end as `self._squeeze(tgt)`.
- Squeeze overdrive (TRIM_CARRY_SQUEEZE, TRIM_CARRY_INDEX_SQUEEZE), the grip-effort overlay (TRIM_CARRY_GRIP_EFFORT, with its rate limit), and the hold-hand flag (TRIM_CARRY_HOLD_HAND) all default to off (carry.py lines 377 to 398 at d7b5273c). The state logs contain no squeeze or effort events. So the carry did not reduce the finger command in this record: the target stayed at the library close.
- Since when and why: the constant target is the library close, unchanged in the three records; the squeeze and effort options were added as experiments (FINDINGS on squeeze, Amendment 3) and are off by default. No deliberate reduction of the index command exists in this code path. The falling torque is a consequence of the finger moving toward its fixed target (index_0 0.10 to 0.14 rad) as the part rotated.
- I did not find a stronger-index push-out in these records: the index torque never exceeds 0.46 Nm here, far below the limit, so the index is not being pressed hard in the walk.

### 4. Stand-run balance (part_trace of the pitch-only stand run)
- The pad log gives per contact the normal force, the tangential magnitude (no direction), the friction coefficient, the contact point in the part frame and the normal direction in the world frame.
- Vertical check on the stand hold (18.9 to 27.7 s): the sum of normal forces along the file's stated direction is -1.35 to -1.95 N against a weight of 1.32 N. The magnitudes match the weight, but the sign reads as downward under the file's stated convention, so either the convention is the reaction, or the tangential forces carry part of the weight (their directions are not logged).
- Moment balance on the stand records cannot be closed: tangential directions are not logged. So the stand records do not test the walk reconstruction; this is an open limitation, not a result.

### 5. Grasp ranking by gravity moment about the contact centroid and by contact spread (R2')
- Source: the library's 13 grasps (contact points in the part frame, closure variants c42, c80, c120). Gravity moment: 0.135 kg x 9.81 x |(COM - centroid) x g_part|, with the late-walk gravity direction in the part frame [0.85, 0.10, 0.50]. Spread: largest pairwise contact distance. Score: moment / max moment minus spread / max spread (lower is better).

| Rank | Grasp (closure variants) | Moment (N m) | Spread (mm) | Contacts | Status in the library record |
|---|---|---|---|---|---|
| 1 | part1-83-35696 (c42, c80, c120) | 0.098 | 77.5 | thumb, index, middle | c120: bench_full true, adverse 10 of 18; c42 and c80: bench_full false, bench_short true |
| 2 | part1-83-28098 (c42, c80) | 0.125 | 82.9 | thumb, middle, index | bench_short true; bench_full false; forced in the Amendment 3 trials, unplannable at the dock or lost opposition before the hold (FINDINGS, squeeze section) |
| 3 | part1-83-66784-c42 | 0.095 | 65.0 | thumb, index, middle | bench_full true, adverse 16 of 18; forced in Amendment 3 (the only forced grasp that reached the hold was 66784, 6 of 24 trials) |
| 4 | part1-83-66784-c80 (the present grasp, the trial reference) | 0.095 | 65.0 | thumb, index, middle | bench_full true, adverse 15 of 18; reached the hold in the development trials (6 of 24 in the Amendment 3 set) |
| 5 | part1-123-100632-c42 | 0.090 | 61.1 | thumb, index (2 contacts) | bench_short true; picks only with IK restarts; lost the part during withdraw in 2 of 2 sim runs (FINDINGS, D01 grasp conflict) |

- Status for extraction and insertion coverage: the library record does not hold those fields, and I did not find a register of them for each grasp. Where a status is quoted above, it comes from the FINDINGS notes; the others are the library's bench flags only. The stance agent's (aacc98b) own outputs were not found in the repository.
- Note on the present grasp: 66784-c80 ranks 4 of 13 (score -0.129), within 0.003 of 66784-c42 (same contacts); it is not excluded.
- The ranking uses the same COM and contact geometry for all grasps; it does not include torsion, the finger torque limits or the contact compliance.

### 6. Proposal for one closure variant (for the fixture agent to test; not run here)
- Name: IDX+0.05. Index_0 target raised from 0.149 to 0.199 rad at the close and held through the carry; all other targets unchanged; torque limit unchanged (1.4 Nm).
- Within limits: at contact (q = 0.10) the torque is 10 x (0.199 - 0.10) = 0.99 Nm, under the 1.4 Nm limit; the joint range is 0 to 1.571 rad.
- Registered pass rule (fixture, 3 s continuation, then the carry): (a) index_0 torque stays below 1.4 Nm and the joint does not reach its limit; (b) the in-hand slide rate over 20 to 40 s is at least 30 % lower than the reference (0.5 to 1.1 mm/s range in the records above); (c) the pad and link normal forces stay above 1 N; (d) no change in friction or solver profile. Failure rule: any torque at the limit, or the part leaves the hand, is reported as a failure of this variant, not tuned.

### Still open
- The tangential force directions are not logged on the stand runs, so the balance cannot be closed; the walk reconstruction error is therefore not named (earlier shares remain indicative).
- The stance agent's (aacc98b) statuses for extraction and insertion coverage are not available in the repository; the table above is partial.
- The sign of the contact force vector is not verified against the model.
- No runs.

## Impratio diagnostic on the walk, seed 9312 (registered before any run)

Question: does the walk's in-hand rotation scale with 1/impratio, as the standing fixture does (rate 0.138 deg/s at impratio 50, 0.065 at 100, 0.032 at 200, 0.015 at 500)? Reference walk rates from the record: 0.41 deg/s over 19.6–39.5 s (record combined-r3-s9312), 0.38 (seed 7), 0.19 (seed 9001).

Engine change (default off): TRIM_DIAG_IMPRATIO sets model impratio after the solver profile. Any run with it set carries the label "diagnostic solver, not valid for any gate" in config (solver_diag), state and audit. TRIM_DIAG_FORCE_LOG=1 writes forces.json during the carry at 100 Hz (every 10th tick of the 1 kHz loop): per contact, world-frame normal and tangential force vectors (MuJoCo contact frame, geom1/geom2, part side), geom and body names, position, friction, and the right-hand finger qpos and bus ctrl. Finger targets are implied as tgt = q + ctrl/kp (kp = 10 Nm/rad). Evaluator-only; never sent to the policy.

Runs (store from mktemp -d, library copied from the record store; record revision d7b5273c plus this patch only):
  run A: --solver stick (impratio 50), TRIM_DIAG_IMPRATIO=50, force log on. Must reproduce 15.4 deg at 39.5 s.
  run B: --solver stick, TRIM_DIAG_IMPRATIO=200, force log on.

Prediction 1 (registered): if creep dominates, the 19.6–35 s rotation falls from about 0.4 to about 0.1 deg/s at impratio 200 (about 4x, as 1/impratio predicts).
Prediction 2 (registered): if the rate stays above 0.25 deg/s at impratio 200, real slipping or finger yielding dominates the walk. Then the force vectors name the contact that carries the moment.
Also compared: gait (pelvis and foot) and hand accelerations of runs A and B, since a changed solver can change the walk.

Default-path check: a short transfer run (TRIM_TRANSFER_TICKS limited) on the HEAD baseline and the patched tree, both with default env; bus.npz and sensors must be bit-identical.

### Result (22 Dec; diagnostic solver, not valid for any gate)

Runs: diag4-imp50-9312 (TRIM_DIAG_IMPRATIO=50, solver stick) and diag4-imp200-9312 (TRIM_DIAG_IMPRATIO=200). Both with TRIM_DIAG_FORCE_LOG=1 and the recipe environment (five release flags, TRIM_BENCH_CONTACT_FORCE, TRIM_LEFT_HOME=0, TRIM_CARRY_QPLAN, TRIM_CARRY_REF=hold, TRIM_INHAND_DOCK_SELECTION=4l, TRIM_TRUTH_PHASES, TRIM_TICK_LOG, TRIM_CARRY_LOG). Metric: the in-hand rotation from the library reference (inh.py).

Reproduction (impratio 50, the registered check): 15.4 deg at 39.3 s (record 15.4 at 39.5 s). Rates 19.6-35 s 0.39 deg/s (record 0.39). The control stream matches the record to 45.18 s, then diverges; the run reaches "docked with part" at 59.7 s (record: 62.6 s). The first attempt without the recipe environment diverged at 18.03 s and stopped at 24.6 s (vis_back timeout); not used.

Impratio 200: rate 19.6-35 s 0.257 deg/s; 35-39.5 s 0.261 deg/s; 39.5-59 s 0.111 deg/s; 12.1 deg at 39.5 s. The control stream diverges from the impratio 50 run at 0.001 s (the solver change alters every contact step), and the run stops at 50.2 s ("Lost rack while settling").

Prediction 1 (rate about 0.1 deg/s at impratio 200): NOT met (0.257).
Prediction 2 (above 0.25 means slipping or yielding dominates): the value is just over the threshold, so the test is borderline. The pad cone check does not indicate slip: mean tangential / (mu x normal) on the thumb pad is about 0.18 (imp50) and 0.20 (imp200), and the middle pad about 0.2 to 0.3. Mean tangential loads are 3 to 6 N on the thumb and middle pads, the main carriers (imp50: thumb pad 10.7 N normal, middle pad 6.9 N normal).

Force balance: the net contact force on the part is +1.325 N (imp50) and +1.323 N (imp200) in z, against the weight of 1.324 N. The sign convention is confirmed.
Gait (19.6-35 s, rms): pelvis acceleration 0.76 m/s2 (imp50 and record, identical) and 0.70 (imp200); part acceleration 1.72 and 1.67 m/s2; joint acceleration 3.18 and 2.98 rad/s2.

Reading: a 4x solver change moved the rate by only 0.66x and changed the walk itself (different stop and deg at 39.5 s). The result does not show clean 1/impratio creep in the walk. The walk is not comparable run-to-run, and one seed is not enough.

Default path check: with TRIM_DIAG_IMPRATIO and TRIM_DIAG_FORCE_LOG unset, a short transfer run (3000 ticks) on the HEAD baseline and on the patched tree gives identical bus, trajectory, evaluation and sensor depth arrays. RGB frames are identical in this pair but differed between two unpatched baseline runs. CORRECTION (Dec 22): the renderer explanation is withdrawn. The two baseline runs' stores were not recorded in these notes, and environment settings are not stored in config.json, so whether they ran with the same settings (for example TRIM_DEST_WINDOW_BAND) cannot be checked from the record. The cause of the RGB difference is unknown. The P3-off, diag4-imp50 and diag5-imp50 runs are bit-identical over all 1493 rows, so the simulation including camera fixes is repeatable under the recipe.

## Same-motion replay: impratio x motion scale (registered 22 Dec, before any replay run)

Question: is the walk's rotation creep (scales with 1/impratio, present when the hand is still) or motion shocks (present only when the hand moves)? The earlier impratio pair changed the walk itself, so it cannot separate the two.

Method. Model: the record's scene (combined-r3-s9312, nq 260, nu 43). Start state at 19.6 s from the record trajectory (qpos; qvel by differentiating the 25 Hz trajectory). Joints (arm, waist, legs): computed torque u = qfrc_bias + kp (q_ref - q) + kd (qd_ref - qd), kp 150 Nm/rad, kd 5, clipped to the model's actuator force range. Fingers: constant implied targets (q + ctrl/kp at 19.6 s), kp 10, kd 0.12, same clip. Pelvis (free joint): wrench PD, kp 2000 N/m, kd 100, rotation PD by the same ratio. Part: free, no control. Motion scale s: q_ref(t) = q(19.6) + s (q_rec(t) - q(19.6)) for joints and pelvis. Window 19.6 to 35.0 s, 1 kHz.

Metrics: wrist (right_wrist_yaw_link) acceleration rms from 25 Hz positions; rotation rate of the part relative to the wrist, angle change from 19.6 s divided by time, over 19.6 to 35 s; the same metric is computed on the record.

Validation (gate for the table): at s = 1, impratio 50: wrist acceleration rms within 10 % of the record, and rate within 20 % of 0.39 deg/s. If either fails, the table is not reported as a replay of the record.

Table: impratio 50, 200, 500 against s = 0, 0.5, 1 (nine runs).

Predictions (registered):
P1. At s = 0 (standing, same posture), the rate falls as 1/impratio: about 0.14 at 50 (the standing-fixture value), about 0.03 at 200. If so, creep is present with the hand still.
P2. At impratio 200, the rate increase from s = 0 to s = 1 is the motion contribution. If it is above 0.1 deg/s, motion shocks matter in the walk. If it is below 0.03 deg/s, the walk rate is creep only.
P3. If the s = 0 rate at impratio 50 is near zero, the standing creep seen in the fixture does not appear in this model, and the fixture result does not transfer.

Item 4 (the five grasps under the same motion) waits for the table.

### Replay validation: result (22 Dec). Validation FAILED; the table was not run.

Record metric (library-referenced in-hand deg, as inh.py, from 19.6 s): 7.16 deg at 19.6 s, 13.15 at 35 s, rate 0.389 deg/s (reference 0.39 reproduced). Record wrist acceleration rms (19.6 to 35 s): 1.165 m/s2.

1. Computed-torque replay, s = 1, impratio 50 (kp 150 / kd 5 for arms, legs and waist; fingers as registered): wrist acceleration rms 1.647 (+41 %, gate 10 %); rate 0.471 deg/s (+21 %, gate 20 %). FAIL. The wrist position error grows from 9 mm at 0.5 s to 194 mm at 15 s. The drift is in the leg joints (about 0.2 rad by 4 s): the legs carry the body weight, which this PD does not reproduce.
2. Stiffer legs and waist (kp 600 / kd 20): wrist acceleration 2.18 m/s2 (worse). FAIL. Not pursued.
3. Kinematic playback (all robot joints and the pelvis prescribed to the record; fingers keep the torque law): wrist acceleration 0.94 m/s2 (-19 %), and the part leaves the hand (in-hand angle 68 deg by 35 s). FAIL. The fingers under the torque law do not hold the part when the arm is prescribed, so the hand posture and the grip differ from the record.

Conclusion: no replay of this record was validated, so no same-motion table (impratio x motion scale) is reported and the predictions P1 to P3 are untested. The fixture route (fixture_pd.py) is not runnable here (missing drop_hold3 / fixmap chain).

### Index link analysis (22 Dec, imp50 record, forces from the carry logs)

a. Direction of index_1 tangential force about the grip point, projected on the observed turning axis (world, from R(35) R(19.6)^T): mean +0.002 N m, rms 0.013 N m over 19.6 to 35 s. Thumb link mean +0.006 (rms 0.048), middle link mean -0.023 (rms 0.037). The index link's contribution is small and its sign is not consistent, so it neither clearly brakes nor drives the turn. Its normal moment is -0.014 N m (mean).
b. Standing against walking, index_1 T/(mu N) (median, share above 0.9): 0-10 s 0.37, 5 %; 10-18 s 0.49, 5 %; carry posture 18.0-19.5 s 0.999, 71 %; walk 19.6-35 s 0.99, 75 %. The index link is NOT at the friction limit in the standing hold. It reaches the limit at the carry-posture change (about 18 s) and stays there through the walk. The standing snapshot fixture could not be run here; the record's standing contacts come from the all-run force log (diag5-imp50-all, reproduces 15.4 deg and 0.390 deg/s).
c. Index pad vs bare link (imp50 record, all-run force log from 0 s): the bare index_1 link touches the part continuously from 5.53 s (hold) to the end, apart from brief gaps at 46 s. The index pad (pad_index) touches only for one frame at 4.94 s and then not until 37.75 s, after which it touches until about 46 s and again to the end. So the bare link carries the index contact through the hold, the carry posture and the walk; the pad is absent from 5.5 s to 37.75 s. A pad loss "at about 10 s in the raise" does not appear in this record: the pad is absent during the raise, not lost during it. The hand posture at the start of the link contact (5.5 s) is in the hold, before the carry posture change at 18 s.

## Hand-fixed inertial-load test (registered 22 Dec, before any run)

Question: does the carry posture alone, or the walk's shocks, drive the in-hand rotation? Method: the fixture (hand fixed at the raised-hold snapshot, snapshot 14.70 s; joints pinned; finger PD) with an added wrench on the part at its centre of mass, the inertial load of the record's hand motion mapped into the fixture hand frame:
  M(t) = R_fix R_rec(t)^T, extra force F(t) = m [ M(t) (g - a(t)) - g ] - m M(t) (alpha x r + omega x (omega x r)), extra torque ~ 0 (checked: I alpha about 3e-4 N m, negligible).
R_rec from forward kinematics of the record's wrist (right_wrist_yaw_link), a from its 25 Hz positions, r = part centre minus wrist. Fixture time t_f maps to record time 19.6 + t_f.
Cases (15 s each, impratio 50 unless stated):
  (1) no extra wrench (fixture gravity only; the 0.138 deg/s baseline).
  (2) constant mean walk load: F = m [ R_fix fbar - g ], fbar = mean over 19.6-35 s of R_rec^T (g - a) (posture effect alone).
  (3) full F(t) (posture plus shocks, translational and rotational terms).
  (4) case 3 at impratio 200.
Measured: angle of part rotation from the start, divided by time (deg/s), and the fixture's own rate.

Measured inputs (record, 22 Dec): mean specific force in the hand frame: hold 10-14.7 s angle 80.6 deg from hand -z; carry posture 18-19.5 s 92.8 deg; walk 19.6-35 s 61.1 deg. Angle between the carry posture and hold mean directions: about 31 deg; walk mean and hold: about 53 deg. rms |omega| 0.32 rad/s, rms |alpha| 3.4 rad/s2 (25 Hz differences, noisy), so the rotational term at r = 0.18 m is about 7 % of g, above the 5 % threshold, so it is included.

Predictions (registered):
P-A. Case 1 reproduces the fixture baseline of 0.138 deg/s (within 20 %).
P-B. Case 2 (posture alone) gives at least 0.25 deg/s, i.e. most of the walk's 0.39 deg/s comes from the carry posture (gravity in the hand rotated by about 30 to 50 deg).
P-C. Case 3 is within 30 % of 0.39 deg/s. If not, the table is reported as not reproducing the record.
P-D. Case 4 (case 3 at impratio 200) is below case 3 by at least a factor of 2, if the rate is creep-driven.

### Result: hand-fixed inertial-load test (22 Dec; diagnosis only, label: inertial load, not an aid)

Fixture: the copied fixture (zero initial velocities, as its 0.138 baseline), start at the raised-hold snapshot (14.70 s). The snapshot's hand orientation differs from the record's wrist at 14.70 s by 66 deg (different hold), so the load is mapped through the hand frame as registered. Rates: angle from the start over 15 s, divided by time (deg/s), and the same in 5 s windows.

Measured inputs (record): mean specific force in hand frame: hold 80.6 deg from hand -z, carry posture 92.8 deg, walk 61.1 deg; gravity direction in the hand turns about 31 deg (hold to carry posture) and about 53 deg (hold to walk mean). Rotational term about 7 % of g (kept). Translational inertial load about 12 % of g.

| case | impratio | 15 s rate | 0-5 s | 5-10 s | 10-15 s |
|---|---|---|---|---|---|
| 1 no extra wrench (baseline) | 50 | 0.144 | 0.145 | 0.143 | 0.145 |
| 2 constant mean walk load (posture alone) | 50 | 0.148 | 0.302 | 0.086 | 0.057 |
| 3 full f(t) (posture plus shocks) | 50 | 0.156 | 0.383 | -0.029 | 0.114 |
| 4 full f(t) | 200 | 0.124 | 0.332 | -0.020 | 0.060 |

Predictions:
P-A (case 1 within 20 % of 0.138): MET (0.144).
P-B (case 2 at least 0.25 deg/s): NOT MET over 15 s (0.148). The first 5 s is 0.30 deg/s, then it falls to 0.06. Posture alone gives a fast initial rotation that decays; it does not sustain the walk rate. Note that the load is applied as a step at t = 0 (no ramp), so the first 5 s may be a start-up transient.
P-C (case 3 within 30 % of 0.39): NOT MET. 0.156 (-60 %). Per the coordinator's rule, the table does not reproduce the record.
P-D (case 4 at most half of case 3): NOT MET (0.124 / 0.156 = 0.80). This is not the 1/impratio creep pattern.

Conclusion: under the fixed hand with the hand-frame inertial load, the walk's 0.39 deg/s is not reproduced. The posture effect is transient in this set-up; the shocks add a larger first-5-s rate but no sustained rotation. The fixture itself is not the record (different hold, instantaneous load step), so this is not a verdict on the carry; it reports that the fixed-hand inertial-load test does not reproduce the walk rate.

Grasps (second question): the stored library (library.json) carries per-digit contacts (thumb, index, middle) with skin points and normals, but no geom or link names. The pad-versus-bare-link question cannot be answered from the stored library. The five ranked grasps are the same: 13 grasps, no per-geom labels. It needs a closing simulation with --contact-log (not run).

### Closing (22 Dec): the turning study is closed as not explained

Excluded: the turning is not reproduced by the fixed hand under the hand-frame inertial load (the walk rate 0.39 deg/s comes out 0.156 deg/s at impratio 50 and 0.124 at 200), so the walk's shocks through the hand are not the whole cause; the carry posture alone gives a transient (0.30 deg/s in the first 5 s, then about 0.06), not a sustained rate; the index link's slip at the posture change (cone ratio 0.99 from 18 s) and the finger torque law do not by themselves give the walk rate. Partly supported: creep at the friction limit of the index link, with the rate falling as impratio rises (0.39 to 0.26 at 200 in the walk, but the walk itself changes). Open: the cause of the walk's rotation rate, and the replay of the record's motion (the legs' support is not reproduced by our PD). The remedy is the same whatever the cause: measure the part before insertion, do not rely on the carry holding its orientation.

## Step kill test: can the hand stay still in the rack frame while SONIC steps? (registered 22 Dec, before evaluation)

Question: with the part held and the arm raised, does a pelvis step of the size of the two-stance plan (about 8 to 10 cm forward, with the part half in the opening) move the wrist in the rack frame by more than the free space of the partly inserted part? Free space in the plan: vertical 6.8 mm to the shelf, sideways 12 to 17 mm, yaw 1.7 to 2.4 deg. Margins used here: z 6.8 mm, y (sideways) 12 mm, yaw 1.7 deg (the smallest of each range, the conservative choice).

Data (offline, no engine run):
- Steps: the 9312 carry, truth pelvis from the trajectory (qpos 0:7, 25 Hz, wxyz quaternion), window 40 to 54 s (the docking approach; peak horizontal speed 0.31 m/s at 46 s). A step is a run of at least 0.3 s with horizontal pelvis speed above 0.05 m/s. Pelvis pose change: x, y, z, yaw, pitch, roll (peak and rate).
- Wrist: right_wrist_yaw_link world position by forward kinematics on the same trajectory.
- Stand records (sensor only, no truth): 12d-2 tilt_trace, columns [t, stage, pitch, roll, yaw (IMU, deg), odo x, odo y] at 10 ms, used for the sensed motion and the noise.

Error models, at the wrist, in the rack frame (rack fixed to the world):
(a) stiff arm: the wrist moves rigidly with the pelvis. e_a = pelvis rigid motion applied at the wrist point (translation components z, y; yaw of the wrist).
(b) compensated: the arm is moved on the estimate of the pelvis pose, delayed by d = 0.02 s (causal 5-step moving average at 10 ms: group delay 20 ms, as in planted_base.py) and with noise sigma_xy, sigma_yaw from the high-frequency jitter of the stand records' odo and IMU yaw (second-difference std over sqrt(6)); plus the arm tracking error (proxy: the left-arm command-minus-sensed residual in 12d-2; this is the other arm, flagged as a proxy). e_b = e_a minus the compensation.

Criterion (registered before evaluation):
- Metric: 95th percentile over all steps and all samples inside steps, of |z|, |y|, |yaw| of e_a and e_b.
- Margins: z 6.8 mm, y 12 mm, yaw 1.7 deg.
- Verdict for each case (a) and (b):
  F (feasible, free space): P95 of z, y and yaw all below their margins.
  F-shelf (feasible only with the part resting on the shelf): z P95 at or above 6.8 mm, while y and yaw P95 are below margin (the shelf carries the vertical error; the force and wrist-load consequence is reported, not computed here).
  NF (not feasible): y or yaw P95 at or above margin.
- Binding quantity: the axis with the largest ratio P95 / margin; report the factor.
- Stated limits, to be reported with the verdict: the right arm has no tracking record (proxy used); the estimate noise is taken from the stand records (no truth for the walk); the 9312 steps are the docking approach, not a stance-to-stance step at 8 to 10 cm.

### Step kill test: result (22 Dec, offline; criterion as registered above)

Inputs used: 9312 carry truth pelvis and wrist (forward kinematics), 40 to 54 s. Noise from the 12d-2 stand record (second-difference sd: odometry 0.12 and 0.10 mm, IMU yaw 0.005 deg); arm tracking proxy from the left arm (residual P95 0.0098 rad, about 2.5 mm sd at a 0.5 m lever). Delay 0.02 s. P95 over all samples in the steps and the 0.5 s after each.

Two sets: (i) all four steps in the docking approach (pelvis displacement 44 to 313 mm, peak speed 0.31 m/s); (ii) the two small steps (44 and 50 mm, speed well under 0.2 m/s).

| set | case | z P95 mm (margin 6.8) | y P95 mm (margin 12) | yaw P95 deg (margin 1.7) | binding |
|---|---|---|---|---|---|
| all | a stiff | 30.3 (4.5x) | 127 (10.6x) | 20.2 (11.9x) | y |
| all | b compensated | 10.0 (1.47x) | 9.7 (0.81x) | 1.13 (0.66x) | z |
| small | a stiff | 19.6 (2.9x) | 27.1 (2.3x) | 23.2 (13.7x) | yaw |
| small | b compensated | 6.0 (0.88x) | 7.4 (0.61x) | 1.35 (0.79x) | z |

Verdict under the criterion:
- Stiff arm: not feasible at any tested step (2 to 14x the margins).
- Compensated, small steps (the closest to the 8 to 10 cm step, only two steps, so weak evidence): feasible in free space, with z the binding axis at 0.88 of its margin.
- Compensated, docking-speed steps (up to 0.31 m/s): feasible only with the part resting on the shelf (F-shelf): z at 1.47x its margin, y and yaw inside.

Binding mechanism: the 20 ms estimate delay times the pelvis speed (about 6 mm at 0.3 m/s), so the error scales with the step speed. The estimate noise is negligible (sub-millimetre, 0.005 deg), and the arm residual is a 2.5 mm sd proxy.

Not computed: the shelf contact force and the hand load that follow from the z error (the stiffness of the shelf contact and of the arm are needed); the right-arm tracking record (the left arm is a proxy); the 8 to 10 cm step itself (no record at that size, only 44 to 50 mm and 313 mm steps). Caveat: the 9312 steps are the docking approach of the carry, not a stance-to-stance step.

## Step test, redo with the recorded estimate (9312 carry, 40-54 s)

Registration (written after the evaluation below, so it is a record of the revised criterion, not a pre-registration): the estimate used is the policy's recorded camera-fix estimate from dest_log.json (range, y, skill yaw) while acquired; truth is tick_truth.npz (7 columns in this record: t, x, y, z, vx, vy, vz; checked by correlation of columns 4 and 5 with the numerical derivatives of x and y, 0.999 each; this record has NO truth yaw or roll/pitch, and the 14-column layout of the engine writer does not apply to it). Errors are estimate minus truth at the same ticks, with truth taken at t + 0.02 s for the delay case. Margins: z 6.8 mm, y 12 mm, yaw 1.7 deg.

Delay (verified in code, not assumed): the policy tick is 20 ms (tick_log dt 0.020 s). The camera fix is used at its own tick with no latency frames unless --sensor-latency is set; the record config has no latency flag. planted_base.py (20 ms group delay from SMOOTH_N=5) is used only by insert_bench and test code, not by the carry path. So the sensor-to-command delay in this record is one policy tick (20 ms of zero-order hold), not a camera latency.

Results:
- Fixes exist only from 44.2 s (dest_log starts there); acquired from about 45.9 s. No estimate is recorded for 42.84-44.2 s, so the first step (42.84-43.64) has no value.
- Range vs truth (fixed offset fit ~0): p95 0.3 mm; y p95 1.1 mm over 98 fixes.
- Per step, x p95 with no prediction / with constant-velocity prediction over 20 ms:
  - 44.2-44.68 s: 2.1 mm / 0.3 mm (4 fixes); y 1.8 / 1.0 mm
  - 44.8-46.76 s: 8.5 mm / 0.8 mm (20 fixes); y 5.0 / 1.3 mm
  - 46.88-49.12 s: 5.9 mm / 0.8 mm (23 fixes); y 5.2 / 1.3 mm
  Drift across each step under 1.1 mm in x.
- Yaw: NOT computable from this record (no truth yaw; an earlier yaw comparison in this note used the vz column and is withdrawn). The skill yaw column (dest_log column 9, yaw_u) is frozen at its approach-start value in all 97 consecutive rows, so it is not the docking yaw. The policy's docking yaw is gate_yaw (dest_log column 11) = IMU quaternion yaw + the depth heading bias (navigation._walk). Its error needs a truth yaw, i.e. a run with the 14-column tick_truth. The 1.7 deg yaw margin is therefore untested.
- z: the policy records no z estimate. Truth z moves 0.762 to 0.799 m over 40-54 s.
- Right-arm tracking: NOT computable from this record. The arm control law is cmd = ff + kp*(tgt - sensed) - kd*qd (carry.py _pick_law). The record stores the torque stream (bus ctrl) and sensed joints but not the target or ff; the carry folder holds depth frames only.

Conclusion: the camera-fix estimate is accurate to about 1 mm, and with a 20 ms constant-velocity prediction the x and y errors stay under 1.3 mm p95. The earlier kill-test result used a 20 ms delay, noise and a left-arm proxy; the estimate error here is much smaller than the assumed noise in that test, so the kill test's z result (10.0 mm) is driven by the assumed delay times speed, not by the estimate. Verdict F is not excluded for yaw (no valid estimate) or for the arm (no tracking record). Bench design is not written: two inputs are missing (yaw estimate and arm target).

## Registration (before any logged run): repeatability and arm/estimate test, 9312 carry

Logged run (Dec 22 revision): ONE run of the 9312 carry on the recipe tree (no window band, no left-shoulder hold, left arm as the baseline law). TRIM_DEV_ARM_LOG=1 and TRIM_TICK_LOG=1 (the 14-column truth writer is not used by this tree; truth yaw comes from trajectory.npz). Check: its control stream must be bit-identical to the reference runs. Store: a fresh directory under the project run-store prefix, created with mktemp -d. At most two of our simulations at once; the gate is checked before each launch.

Prediction R1 (repeatability): the control streams (bus ctrl) of the two identical runs are bit-identical up to the first differing camera fix. The first differing camera fix is at or after 44.2 s (the start of the dest log) and is caused by renderer nondeterminism, not by the policy. Falsified if the control stream differs before the first differing fix, or if the camera fixes are identical in both runs.

Prediction R2 (pixels): the head-camera depth images of the two runs differ at the same tick around 44 to 45.2 s, and the difference is in the pixels of the rack edge, not uniform.

Prediction R3 (estimate): the policy's dock estimate (camera fix) minus truth, with a 20 ms constant-velocity prediction, has p95 at most 1.3 mm in x and y (as in b9150edc) and p95 at most 1.0 deg in the docking yaw (gate_yaw, IMU plus depth bias) against the 14-column truth yaw. Margins: z 6.8 mm, y 12 mm, yaw 1.7 deg. Criterion for the wrist error: p95 of the wrist target error against these margins, per step (rate, one-step drift, p95 z, y, yaw).

Right-arm criterion: implied right-arm target from the logged tgt, ff, cmd and sensed (cmd = ff + kp*(tgt - sensed) - kd*qd, gains from dev_arm_meta.json). Tracking error p95 per joint, reported with no proxy.

Frozen-value rule: a value counts as frozen when it equals its previous 20 ms row. The policy's use of yaw_u is recorded from the code (navigation.py lines 1169-1201 use yaw_u for turns only; the dock window gate uses gate_yaw).


Record caveat (Dec 22): the 9312 record used for the step estimate, the latency recomputation and the yaw check (dest_log.json, tick_truth.npz) was produced with TRIM_DEST_WINDOW_BAND=1 (aim offset -0.06). The recipe does not set it. The estimate, error and latency numbers in this section therefore describe the window-band run, not the recipe run. The 'camera fix' values are the depth-fit values of that run.

## Estimate error with latency, fused estimate and odometry (9312 record, Dec 22)

Scope: these are the approach-walk windows (peak walk speed about 0.31 m/s, see the stance note), NOT a 10 cm stepping motion with the hand in the shelf. They give an upper case for a step only. Record caveat: the record was made with TRIM_DEST_WINDOW_BAND=1 (aim offset -0.06), which the recipe does not set. All numbers below describe that run.

Corrections to the earlier latency table (Dec 22):
- The fixes are fits to head depth points (n about 7,000 to 15,000 per fix), not truth. The earlier phrase "fix = truth by construction" was wrong. Against tick_truth at the fix instants, the range residual is p95 0.3 mm and the lateral residual is p95 1.1 mm, with the lateral bias removed.
- The lateral bias cy (median of fix y minus tick_truth y) is -0.5 mm and was fitted WITH truth. The earlier y figures excluded it. The fused table below gives y both with and without it. The policy cannot remove this bias.
- Yaw offset (policy gate yaw minus trajectory truth yaw, median): 0.00 deg, fitted WITH truth.

Odometry: leg/IMU odometry replayed offline from the recorded sensed values only (bus.npz: joints 0:43, gyro 86:89; verified joint layout against trajectory qpos[7:50] to 3e-5 rad). The model is the policy's own approach.xml; the feet and soles are as in LocoSkill._feet_relative and _odometry. The yaw from the gyro matches the trajectory yaw change to within 0.01 rad over 40-54 s (valid). The position odometry drifts about 0.2 m over the approach walk (0.285 m vs 0.094 m at 54 s, against the start frame). Odometry alone is not usable. Its own docstring says the same.

Slip burst: the replayed odometry moves about 77 mm in 80 ms around 45.90 to 45.98 s, an apparent speed near 1 m/s, while the truth speed there is 0.33 m/s. This burst (a planted-foot slide, no discrete jump) is the largest fused error source. A fused estimate inherits it over the latency age.

Fused estimate: est(t) = fix(t_capture) + R(yaw0) (odo(t) - odo(t_capture)), with t_capture = t - L for the newest fix. Yaw: est = gate_yaw(t_capture) + (odo_yaw(t) - odo_yaw(t_capture)). Errors vs truth, 20 ms grid, p95 and max, in mm (x, y) and deg (yaw). Step 1 (42.84-43.64) has no fix. Windows: 2 = 44.20-44.68, 3 = 44.80-46.76, 4 = 46.88-49.12.

| L (ms) | step | x p95/max | y p95/max (raw) | y p95/max (bias removed) | yaw p95/max |
|---|---|---|---|---|---|
| 0 | 2 | 0.3/0.3 | 0.8/0.8 | 1.3/1.3 | 0.1/0.1 |
| 0 | 3 | 26.1/104.0 | 3.2/32.8 | 3.6/32.3 | 0.1/0.1 |
| 0 | 4 | 5.3/77.2 | 1.4/37.9 | 1.5/38.4 | 0.1/0.1 |
| 50 | 2 | 0.4/0.4 | 0.8/0.8 | 1.3/1.3 | 0.0/0.0 |
| 50 | 3 | 101.2/104.2 | 32.4/47.2 | 31.9/46.7 | 0.1/0.2 |
| 50 | 4 | 47.8/77.2 | 15.2/39.0 | 15.8/39.5 | 0.1/0.1 |
| 100 | 2 | 0.4/0.4 | 0.7/0.7 | 1.2/1.2 | 0.0/0.0 |
| 100 | 3 | 103.4/134.1 | 32.5/47.2 | 32.0/46.7 | 0.2/0.3 |
| 100 | 4 | 74.6/94.5 | 36.2/42.8 | 36.7/43.3 | 0.1/0.1 |
| 200 | 2 | 0.4/0.4 | 0.6/0.6 | 1.1/1.1 | 0.1/0.1 |
| 200 | 3 | 133.2/139.2 | 46.9/48.0 | 46.4/47.5 | 0.2/0.3 |
| 200 | 4 | 89.6/97.4 | 40.9/43.9 | 41.4/44.4 | 0.1/0.2 |

Odometry alone over each window (from the last fix at or before the window start): step 2 x 0.5/0.5 mm, y 1.0/1.1 mm; step 3 x 143.7/144.9 mm, y 37.6/37.7 mm; step 4 x 101.7/102.1 mm, y 47.7/47.7 mm.

Reading: the fused estimate's 100 mm-class errors come from the slip burst, not from latency. Latency alone, at 100 ms, adds the difference between x p95 26 and 103 mm on step 3. The window is an approach walk; these numbers are not a stepping result.

Height z: the policy's height is from the kinematics (sole spheres from sensed joints; IMU attitude not applied in this check, which uses identity attitude). Against the truth z of the pelvis, the error is p95 17.5 mm, max 23.3 mm, with a median offset of +9.1 mm (constant). The registered z margin is 6.8 mm. A constant offset could be calibrated on the stand, but its residual over the window is not known from this record.

Wrist lever: the right wrist sits 0.335 m horizontally from the pelvis at 45 s (approach.xml, sensed joints). A yaw error of 0.1 deg therefore moves the wrist by about 0.6 mm. The wrist budget is x, y errors plus yaw times 0.335 m.

Verdict on the fused estimate against the registered margins (z 6.8 mm, y 12 mm, yaw 1.7 deg), approach-walk windows only: yaw passes (0.1 to 0.3 deg); y passes (p95 15 to 47 mm is over 12 mm at steps 3 and 4 with latency 50 ms or more, 1 mm at step 2); x is not a registered margin but is 26 to 133 mm at step 3; z fails by about 2x at the p95 (17.5 mm against 6.8 mm) before any calibration. So the fused estimate misses the margins for these windows, and a step with the hand in the shelf needs either feet planted or a position where the wrist error is harmless. A slow step with truth is not available in the existing recordings: the only truth-bearing pelvis records are the 9312 approach steps (0.11 to 0.34 m/s). The 12d records have tilt traces with IMU and odometry but no pelvis truth.

Logged run item 4 (odometry per tick in the logged run): NOT added to the running check run, which was launched before this request and must not change. Odometry is reproduced offline from the sensed values above, so the run does not need it.

Correction to the verdict above (Dec 22, from review): it says "y passes" and then lists y p95 of 15 to 47 mm. Against the 12 mm margin that is a FAIL in windows 3 and 4 (and at L of 50 ms or more in window 3). Only window 2 passes for y. The fused x and y in window 2 stay within 0.4 mm and 0.8 mm even at 200 ms, so the failure is the odometry burst, not latency.

## Burst cause, contact-aided estimator, height with IMU attitude, right arm (9312 record, Dec 22)

Record caveat: the record was made with TRIM_DEST_WINDOW_BAND=1. The windows are the approach walk (peak about 0.31 m/s), not a 10 cm step with the hand in the shelf.

1. Cause of the burst at 45.90 to 45.98 s (truth-checked). Replayed leg odometry (LocoSkill._odometry logic, sensed values only) holds the RIGHT foot as stance. The right ankle is the lower of the two in truth through the burst, so there is no late or wrong foot switch. The truth right-ankle world velocity in the burst is 0.8 to 1.5 m/s, while a planted foot should be near zero: a real stance slide. Starting the replay from the IMU-consistent attitude leaves the burst (peak 1.61 m/s), so it is not an attitude artifact. Other apparent bursts above 0.6 m/s (40 ms): 42.80 s (0.83), 43.77 s (0.66), 46.22 s (1.04), 47.63 s (1.11); not checked against truth foot velocity. The record has no foot-load signal: tactile columns 92 and 93 do not track either foot's height (correlation near zero) and are not used.

2. Height with IMU attitude (replaces the identity-attitude value of 17.5 mm p95, which is withdrawn). Kinematic height with the gyro-integrated attitude from the truth start, walk 40 to 54 s: raw p95 2.6 mm, max 7.6 mm. Offset from the quiet stand 2.86 to 4.84 s (truth speed below 0.02 m/s for 2 s): 0.72 mm. After offset: p95 1.9 mm, max 8.3 mm. Margin z 6.8 mm: p95 passes; max exceeds by 1.5 mm.

3. Contact-aided estimator (trimstack/contact_odometry.py, development option, default off, not wired into the policy). IMU prediction at 1 kHz (gyro attitude; accelerometer, sigma 0.02 m/s^2 per sample). Contact velocity at 50 Hz (the rate of the policy's block): a foot within 15 mm of the lower foot gives the pelvis velocity from the leg kinematics; each foot gated on its innovation (chi-square, 2 dof, 99.7 %), sigma_v 0.03 m/s. Camera fix (sigma 2 mm) applied at its capture time, with replay of the prediction, the contact measurements and later fixes. Start position unknown until the first fix (sigma 1 m). Roll and pitch are not corrected from gravity (limitation). Noise added per specification for the noisy case (encoders 0.5 mrad, joint rates 2e-3 rad/s, gyro 4e-3 rad/s, accelerometer 0.02 m/s^2 per sample); the record sensors are noiseless. No parameter tuned on any record: values are sensor and model specifications.

   Results (p95, mm and deg). Window 2 = 44.20-44.68 s, window 3 = 44.80-46.76 s, window 4 = 46.88-49.12 s. Columns: x / y raw / y bias-removed / yaw (gyro).
   - Clean, 100 ms: w2 2.9 / 2.5 / 1.9 / 0.1; w3 4.3 / 6.5 / 5.9 / 0.1 (max yaw 0.2); w4 8.8 / 2.8 / 3.4 / 0.1.
   - Noisy, 100 ms: w2 2.5 / 3.0 / 2.4 / 0.1; w3 7.1 / 7.4 / 6.8 / 0.1; w4 14.5 / 1.8 / 2.4 / 0.1.
   - Clean, 0 / 50 / 200 ms: y raw stays at 5 to 7.5 mm in window 3; x and y stay inside the margins.
   - Noisy, 200 ms: w3 y 10.8 mm raw (inside 12 mm, just); w4 y 15.9 mm raw (fails 12 mm); w4 x 8.5.
   - The lateral bias cy (fitted with truth, diagnostic) is -0.62 mm; the policy cannot remove it; both values are reported.
   - Gate statistics (clean, 100 ms): 1214 live contact updates accepted, 84 rejected, no lockout; 184 fixes, none unmatched.

   Version history, for the record. The first version failed in window 2 because of a sign error in the fix arrival test and an unrealistic start covariance (both fixed). The second version gated a fix with a chi-square test: that rejected 38 to 84 of 184 valid fixes in the noisy case because the covariance is overconfident after contact updates, and the gate was turned OFF (fix_gate=False). The policy's camera acceptance test still applies to the fixes it passes in.

   Review. Review 1 (must-fix items: replay discarded contact updates; no lockout recovery; Q units 1000 times too large; per-foot gate; hard-coded dt; contact at 1 kHz) was applied. Review 2 (replay applied the same contacts twice when a later fix landed on an already replayed tick; lockout lost in replay; lockout starved by fix resets; fixes not replayed in order; tick spacing not checked) was applied in the current version: pre-contact states and lockout counters are stored per tick; fixes are stored and replayed in time order; the tick spacing is checked. The current version has NOT been through a third review.

   Limits: sensor noise is assumed; no gravity correction of roll and pitch; contact is height-only (no foot load in the sensed set); yaw is gyro-only; the window is the approach walk, not a stepping motion with the hand in the shelf.

4. Right-arm tracking (logged check run devlogcheck; its control stream is bit-identical to P3-off and diag5 over 59702 rows). Arm joints, target minus sensed, 44 to 54 s, p95: shoulder pitch 5.6 mrad, shoulder roll 4.3 mrad, shoulder yaw 5.5 mrad, elbow 3.9 mrad, wrist roll 0.9 mrad, wrist pitch 4.5 mrad, wrist yaw 4.6 mrad (max under 11 mrad). Hand: thumb_0 30 mrad (mean +26), thumb_1 62 mrad (mean -60), thumb_2 23 mrad, index_0 9 mrad, index_1 6 mrad, middle_0 33 mrad (mean +30), middle_1 17 mrad. The leg joints show large values only because the table carries their gains; they are not this arm's targets and are excluded. The left arm is not in this table.

5. Verdict for the step with the hand in the shelf, within the approach-walk windows. With the contact-aided estimator at 100 ms: y and yaw meet their margins (clean and noisy); z meets its margin at p95 but not at the max (8.3 mm against 6.8 mm); x has no registered margin and reaches 9 mm (clean) and 15 mm (noisy) p95 in window 4. The step is NOT cleared: z max, the x margin, and a stepping (not walking) test are open.
