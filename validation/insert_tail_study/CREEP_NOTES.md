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
