
## Follow-up 20261219: track discontinuity, roll -6, informed base, partner axes (DEVELOPMENT; not a pass claim)

Labels: DEVELOPMENT. Runs with `--hand-part-override-mm 1000` are DIAGNOSTIC. Data: `followup_items_20261219.json` in this directory.

**Item 3a, 'discontinuous insert track' on seeds 19 and 21.** Stage: the `raise trim` track (40 poses, `run:559`), not the insert. Probe result: the failing column is right_shoulder_pitch (qpos 36). The joint goes from 2.658 to -1.380 rad in one sample step (4.04 rad, seed 19; 3.99 rad, seed 21). The hold itself already sits at 2.658 rad, which is the clamped upper limit (joint limit 2.67 rad, minus the 0.012 rad IK margin). Seed 10 starts at the same 2.6584 and tracks through (max step 0.063 rad). So the pick posture is at the limit in all seeds; the raise track on seeds 19 and 21 then branch-switches. I have not shown that no continuous solution exists. Planner-side fix: not made. Tried and rejected: subdividing the pose interval when a step exceeds 0.28 rad (no effect; the intermediate postures hit the same branch jump). Scratch diff: `scratch track_fix_20261219/rejected_subdivision.diff (not committed)`. Also tried `--raise-order pitch` on seeds 19 and 21: the track plans, but the part does not place (partner 446.98 and 499.29 mm; not placed). Not a fix.

**Roll -6 control (item 2 prerequisite).** Plan-only, insert mode, `--part-roll-deg -6`, hand-part override 1000 mm (DIAGNOSTIC): all five holds fail at planning (slerp: discontinuous track on holds 0, 2, 4; walk posture on hold 3; hold 1 also discontinuous at -6). With `pitch`: walk posture on all five holds. The -6 target therefore cannot be simulated under the current insert configuration, even without any estimate perturbation. The 25 partner-axis roll -6 runs (pitch -1, x -3, yaw +1, y +3, combined on holds 0–4) were all planning-rejected by the same causes, so no kinematic margin test was simulated.

**Plan-only part roll sweep (item 3b).** Slerp raise: roll 0 to +1 plans on all holds (wrist-to-rack min 2.6–3.3 mm). Roll -1 fails on hold 1 (walk posture). Roll -3 fails on hold 0 (discontinuous track) and hold 1 (discontinuous track). Pitch raise: roll 0 to +1 plans on all holds; roll -1 and -3 fail on hold 1 (walk posture). Note: the roll +1 rejections in the sensitivity matrix were for the ESTIMATE rotation (`--est-rot-deg 1 0 0`), not `part_roll_deg`. They bind as: walk posture on holds 0 and 1; rack or self collision (target_cheek0_1 with right_wrist_yaw_link, or right_hand_middle_0_link) on holds 2 to 4. Shoulder-pitch saturation was not checked on those.

**Partner-gate breakdown by perturbation (sens_v2, override 1000 mm DIAGNOSTIC).** Partner nominal per hold: h0 39.61, h1 34.99, h2 35.57, h3 36.56, h4 37.93 mm. Partner failures (partner < 29.9 mm), 16 runs, by axis:
- x -3 mm: all 5 holds (27.66 to 29.81)
- pitch -1 deg: holds 0 to 3 (28.01 to 29.39)
- yaw +1 deg: holds 1 to 3 (28.92 to 29.76)
- y +3 mm: hold 1 only (29.36)
- combined: holds 2 to 4 (28.11 to 28.81)
Not partner failures: z +/-3, x +3, y -3, roll -1, yaw -1, pitch +1 (all placed, partner 30.4 or more, except hold 0 yaw +1 at 30.09 which passed the gate). Hold 1 combined: inside failure (partner value not meaningful). Roll +1: rejected by planning on all holds.

**Item 1, informed planner base offset (holds 0 and 2; ey +/-0.03 m, yaw +/-3 deg; override 1000 mm DIAGNOSTIC).**
- Zero-offset check (normal check, no override): hold 0 reproduces 39.61 mm partner. Pass-through confirmed.
- Blind (earlier, planner unaware): all 8 not placed. Unchanged.
- (a) planner given the TRUE offset: hold 0: +ey placed (35.25 mm at yaw +3, 34.53 mm at yaw -3); -ey planning rejected ('wrist IK', 'walk posture'). Hold 2: three placed (35.38 to 35.51 mm), one planning-rejected ('wrist IK', +ey/+yaw).
- (b1) planner given offset plus 5 mm / 0.5 deg error in the same direction: hold 0: 3 of 4 rejected at planning, 1 placed (30.78 mm). Hold 2: 2 placed (34.68, 36.34), 1 not placed (26.14 mm), 1 planning-rejected ('wrist IK').
- (b2) planner given offset plus error in the opposite direction: hold 0: 1 placed (31.17 mm), 1 not placed (27.54 mm), 2 planning-rejected. Hold 2: 2 placed (35.16, 34.88 mm), 2 not placed (20.83 mm; 454.92 mm out).
- The 5 mm / 0.5 deg rack-frame error is from the in-hand/docking ranges documented in `validation/december/README.md` (docked shift test: +/-3 mm base translation, +/-0.5 deg part yaw) and the in-hand gate (5 mm / 3 deg). A measured dock-estimate error is not recorded. Untested: x (depth) rack-frame error.
- Reading: the informed planner does not remove the failure. Planning rejections in the -ey cases with the true offset mean the planner's reachable set moves with the base; not all of the offset is absorbed by the plan.

**Drag physics (corrected).** The 455 mm case (hold 2, b2, -ey/-yaw) trace starts at release. At release the part is already at x -2.66 m, z 0.097 m, with no hand-part contact interval. So the part left the hand BEFORE release (during the insert/align stages, which the trace does not cover), and the release did not move it. The earlier preliminary attribution ('the open moves the part 80 to 258 mm') is therefore not supported for this case. A trace from the squeeze stage is needed to find the drop tick. Not done.

**Seed 14 (near miss, no action).** Partner 29.15 mm, failed on partner_side_clear, the closest of the n=15 picks.

## Follow-up 20261220: drop before release, depth, Monte Carlo (DEVELOPMENT; not a pass claim)

Data: `followup2_20261220.json` in this directory. Normal check (no override) for depth, perturbation and Monte Carlo runs.

**Item 3, drop before release (hold 2, executed base -0.03 m / -3 deg; trace from squeeze, new option `--trace-from`).**
- Reproduced: planner-given-b2 run 454.92 mm (same as before); planner nominal (blind) 473.05 mm.
- Control: nominal hold 2 (normal check) places, partner 35.57 mm; the part moves smoothly along +x at z about 1120 mm during the insert.
- Offset case, timeline (10 ms truth samples, planned stage names; per-tick and 100 ms arrays are not committed, only the summaries in `mouth_stall_20261220.json` `timeline_summary`):
  - 0 to 2.9 s (squeeze, raise, align): part in hand (hand-part contact flag 1 throughout).
  - 3.3 to 4.5 s (insert): x stalls near -225 mm and z rises 1121 to 1152 mm; the planned insert is horizontal.
  - 4.9 to 5.3 s: z climbs to about 1312 mm while x runs from -292 to -785 mm. The part is still in contact.
  - 5.2 to 5.7 s: part moves in -x (outward) at about 3 m/s, still in contact, two hand bodies (0 and 1) at 7 to 13 N. Contact breaks at 5.76 s (x -2297 mm, z 416 mm). The part then falls to the floor (z 37 to 65 mm) and reaches x -2.66 m by 5.9 s.
  - The release stage (opening) starts at 5.95 s, after the part was already off the rack.
- Reading: the part is lifted at the slot mouth during the insert (z +190 mm) and then ejected outward by the hand while still gripped. This is the drop path, and it is the insert stage, not the open. The rise of the part with contact still on is consistent with the part meeting the rack mouth (lip) under the offset, but there is no part-rack contact log in the trace, so that is NOT confirmed. The hand pose was not logged, so whether the hand itself swings -x is not shown directly.

**Item 1, insertion depth (trailing-end target, true hold, nominal base, normal check).** Partner (mm), nominal depth 0 from the finger-open runs:

| hold | depth 0 | +10 mm | +16 mm |
|---|---|---|---|
| 0 | 39.61 | 30.61 (placed) | 35.73 |
| 1 | 34.99 | 35.28 | 35.24 |
| 2 | 35.57 | 36.62 | 35.41 |
| 3 | 36.56 | 37.02 | 37.92 |
| 4 | 37.93 | 37.83 | 35.96 |

All ten depth runs placed. Mean partner: 36.93 (0), 35.47 (+10), 36.05 (+16). Deeper insertion does not buy margin on average, and +10 mm lowers hold 0. Candidate at +16 mm: highest minimum (35.24).

**Item 1, perturbations at depth (normal check, partner in mm):**
- x -3 mm: depth 0 placed on 0 of 5 (29.81, 28.71, 27.66, 29.09, 28.42). Depth +16 mm: 1 of 5 placed (hold 0, 30.10), others 29.03, 27.81, 28.35, 28.01. Gain -0.7 to +0.3 mm; not a margin lever.
- pitch -1 deg: depth 0 placed on 1 of 5 (hold 4, 34.68; holds 0 to 3 at 28.01 to 29.39 mm). Depth +16 mm: holds 0 to 4 at 29.48, 29.12, 28.22, 28.29, 35.62. Gain +0.1 to +0.3 mm on holds 0 to 2; not a margin lever.
- Conclusion: insertion depth is not the lever for the failing axes in this configuration. It is not made the candidate target. The default is unchanged.

**Item 2, Monte Carlo (20 empirical in-hand error samples, holds 0 and 2, normal check).**
- Source: `validation/december/4k_axes_dev_20261215.json`, field `Q2_issued_error_part_frame.main_issued`, n = 608 issued frames from 9 DEVELOPMENT runs (stick solver, dev seeds; no heldout seeds). Per-axis p5, p50, p95 used; axes sampled independently by inverse CDF with tails clamped at p5 and p95. The joint dependence is not in the committed summary. Part-frame residuals are applied as world-frame estimate perturbations (approximation).
- Typical size of the sampled errors: median |t| about 0.6 mm and |r| about 0.3 deg, well inside the 3 mm / 1 deg corners.
- Depth 0: placed 38/40 (95.0%, Wilson 95% CI 83.5 to 98.6%); planner rejections 0; hold 0 20/20, hold 2 18/20.
- Depth +16 mm: placed 37/40 (92.5%, Wilson 95% CI 80.1 to 97.4%); planner rejections 0; hold 0 20/20, hold 2 17/20.
- Partner minimum across the 40 runs: 28.59 mm at depth 0; 28.64 mm at depth +16 mm.
- Depth is not an improvement under realistic error.

**Item 4, shoulder pitch at its limit (seeds 19 and 21).** Noted as a reach-margin issue. The hold posture sits at the clamped upper limit of right shoulder pitch. Stand-off distance at docking may matter. No action now.

## Follow-up 20261220b: mouth event, stall detector (DEVELOPMENT; not a pass claim)

Data: `mouth_stall_20261220.json` (evaluation-only logs; timeline arrays replaced by summaries, the raw timelines are not committed). Labels: DEVELOPMENT DIAGNOSTIC; the stall detector is default OFF.

**Item 1, mouth event (hold 2, executed base -0.03 m / -3 deg, nominal planner).**
- First part-rack contact: t = 3.846 s, insert stage. Pair: `target_divider_D01` with `part_S15` (geom h119), world (0.0, -319.2, 1081.5) mm. In part frame this is (+225, -39, -12) mm: the leading end of the part, on the -y edge, at the slot mouth plane. Peak normal force 69 N, then 3 to 8 N for about 0.65 s (until 4.5 s), 650 contact ticks in total.
- Why the part meets the divider: the executed offset (yaw -3 deg, y -30 mm) moves the hand and part about 40 mm to -y at the mouth (part y -307 mm, nominal -262 mm). The planner is unaware of the offset, so the leading end meets the divider edge. During the contact the part lifts by about 18 mm (z 1123 to 1141 mm) and advances only about 4 mm.
- Why it is pulled out: the controller does not lift the part on purpose. The arm tracking error stays below 0.05 rad, so the arm follows its commands. The planned torso sweep (identical in the nominal run) runs on an offset stance. The pelvis then moves -x (-513 to -1165 mm) and drops (z 784 to 536 mm) from about 4.0 s, while the torso sweeps 0 to 0.76 rad. The hand and the still-gripped part go with the body. The contact ends at 4.5 s, and the part leaves the mouth at about 5.4 s.
- Nominal control (same torso sweep, no offset): pelvis stays at x -513 to -509 mm, z 783.6 mm; part moves smoothly to +x; placed.
- Mechanism label: whole-body collapse of the offset stance (the sim has no balance controller, so the legs keep their hold configuration after the base is shifted). Not an arm command.

**Item 2, stall detector (proprioception only: commanded minus sensed, leg joints, motor indices 0:12).**
- Trip rule: leg tracking error above 0.008 rad for 20 consecutive ticks during the insert. On trip, the insert stops, the part is held (sensed arm/torso/legs, finger closure command kept), and the arm backs out to the insert start posture. Release and retract are dropped; such runs are reported not placed.
- Tuning set (no truth or contact input to the rule):
  - Nominal holds 0 to 4: leg error maximum during the insert 0.0028 to 0.0030 rad; no trips; placements identical to baseline (39.61, 34.99, 35.57, 36.56, 37.93 mm).
  - Informed ejection (planner given b2 offset): trips at 3.887 s, leg error 0.0100 rad.
  - Blind ejection: trips at 3.971 s, leg error 0.0099 rad.
- Margin: threshold 0.008 rad is 2.7x above the nominal maximum; both ejection cases exceed it by about 24%. The trip occurs about 1.5 s before the part leaves the mouth (5.4 s) and before the pelvis moves more than 12 mm.
- Arm tracking error and arm actuator force are not usable on their own: nominal peaks reach 0.044 rad and 5.9 N, and the ejection shows high arm values only after the part is gone (0.18 rad and 25 N at about 5.9 s). Torso error is ambiguous too.
- Abort outcome: both ejection cases end with the part held near the mouth at z about 1103 to 1110 mm (not on the floor) and not placed. Earlier attempt that dropped the finger closure during the hold (fixed: the hold keeps the closure command).
- Status: default OFF. A reviewer pass found one defect (the correction offset was not removed from the abort postures under --correct); fixed; the default path is unchanged. Default plan hash checked: identical (planner file untouched).

**Item 3, dock window (DEVELOPMENT; gate pending; not a pass claim).** Data: `dock_window_20261220.json` (84 cells, per-cell status, partner, setback, pelvis drop, leg error).
- Design: holds 0 and 2; executed base ey -0.03..+0.03 m (step 0.01) x yaw -3/0/+3 deg; informed planner base = executed base +/- (0.003 m, 0.5 deg). No measured dock-estimate error exists, so the README +/-3 mm and +/-0.5 deg are used.
- Result: missed 33, lost 32, plan_rejected 19, placed 0.
- Pelvis drop over 50 mm (evaluation truth): 32 of 84 cells, all of them lost. Plan-rejected cells were not run (pelvis drop null).
- Sign: planner error sign (not the executed offset) decides the outcome. Cells with the + planner sign fall (pelvis drop about 715 mm, setback -2.6 to -3.1 m). Cells with the - sign stay upright and miss the partner gate at 25.9 to 28.3 mm.
- Split tests (single-axis): planner error 3 mm in ey alone placed (partner 34.46 mm); 0.5 deg yaw alone placed (30.48 mm). Combined planner error with nominal executed base collapsed on two reproductions.
- Interpretation: this grid is a window in the planner-error sign and in the combined error, not an executed-offset window. A dock-time re-estimate is therefore the relevant lever; no window is established by this grid.

## Follow-up 20261219c: axis tolerance, combined cliff, fall mechanism, creep, closed-loop options (DEVELOPMENT; gate pending; not a pass claim)

Data: `axis_cliff_creep_20261219.json` (summaries only). Setup: hold 0, exec base 0/0, normal check, evaluation rack log on. Planner error via `--plan-base-ey` / `--plan-base-yaw-deg` (ey, yaw), and `--est-dt-mm` (x).

**Single-axis tolerance (partner gate 29.9 mm; nominal 39.61 mm):**

| case | placed | partner mm | failure | pelvis drop max mm |
|---|---|---|---|---|
| ey -3 / -2 / -1 mm | yes / yes / yes | 35.45 / 39.00 / 30.64 | none | 0.6 |
| ey +1 / +2 / +3 mm | yes / yes / yes | 35.15 / 40.17 / 34.46 | none | 0.6 |
| yaw -0.5 deg | no | 28.69 | partner_side_clear | 0.6 |
| yaw -0.25 deg | no | 29.24 | partner_side_clear | 0.6 |
| yaw +0.25 deg | yes | 36.27 | none | 0.6 |
| yaw +0.5 deg | yes | 30.48 | none (legs err 0.024 rad) | 0.8 |
| x (depth) -2 mm | yes | 30.37 | none | 0.6 |
| x (depth) +2 mm | yes | 39.90 | none | 0.6 |

- ey alone is not the binding axis in this range (no fall, all placed, partner non-monotonic in ey: the lateral error mostly moves partner by a few mm).
- Yaw is one-sided: negative yaw fails the partner gate already at -0.25 deg; positive yaw up to +0.5 places.
- Depth: x -2 mm is at the gate margin (30.37 mm); x -3 mm fails (earlier result).

**Combined cliff (exec 0/0, planner ey and yaw together):**

| planner (ey mm, yaw deg) | placed | partner mm | pelvis drop max mm | legs err max rad |
|---|---|---|---|---|
| +3, +0.25 | yes | 31.12 | 0.8 | 0.024 |
| +1, +0.5 | yes | 31.28 | 0.8 | 0.025 |
| +2, +0.5 | no (fell) | 520.5 | 715.3 | 0.073 |
| +3, +0.5 | no (fell) | 547.5 | 715.7 | 0.074 |

The fall needs both a lateral planner error of about +2 mm or more and a yaw of +0.5 deg. A single-axis error of up to 3 mm or 0.5 deg does not fall. The fall reproduces: the +3/+0.5 cell rerun twice with identical inputs gives the same fall (partner 547.5 mm both times). The earlier reading that "+3 mm/+0.5 deg falls at nominal base" is confirmed here, but the cliff is a joint-error cliff, not a single-axis tolerance.

**Fall mechanism (+3/+0.5, no stall detector; evaluation rack log):**
- All of it happens inside the insert stage, not during the torso sweep or the release. Part-rack contact (target_divider_D01, part-frame x about +215 mm, leading end) starts about 3.8 s with normal force 10 to 12 N, falls to 0 by 4.5 s.
- Pelvis x starts moving backward (-x) at about 3.9 s (-521 to -625 mm by 4.5 s), at the same time as the contact force. Pelvis z stays at 783 to 785 mm until 4.5 s, then sinks: drop over 50 mm at about 5.3 s, minimum about 68 mm by 5.6 s.
- Leg tracking error rises 0.0031 (3.8 s) to 0.0098 (3.9 s) to 0.025 (4.5 s) to 0.07 (end). Torso error rises to about 0.03 rad, then decreases.
- Reading: the hand presses the part onto the lip during the insert, and the reaction pushes the body back in -x. The legs do not hold (no balance controller in sim, the legs hold a fixed configuration) and the body tips. Support-polygon / CoM margin is not computed in this item (not measured).
- Not logged: hand-rack contact forces (the rack log only has part-rack contacts). A hand-rack spike is therefore NOT ruled out and NOT shown.

**Does the stall detector trip before the fall, and does the abort prevent it?** Yes, in the one case run with it on (+3/+0.5, planner error, `--stall-detector`). Trip at t = 3.90 s (leg error 0.00991 rad, u 0.241, part z 1122 mm). Abort (stall hold 0.3 s, backout 2.0 s): pelvis drop 2.1 mm, no fall, part not placed (partner 48.24 mm; failed correct_opening, inside, stable, released). The trip comes about 1.4 s before the 50 mm pelvis drop. Caveats: one case only; the yaw +0.5 single-axis case (legs err 0.024 rad) was NOT run with the detector, so whether it trips is untested; it would sit above the 0.008 rad threshold.

**Creep in-hand Monte Carlo (items 1, DEVELOPMENT; gate pending).** Setup: 20 empirical in-hand samples on holds 0 and 2 (40 draws per rate), creep T = 40 s dock to release (assumed; the sim's own dock-to-release is about 6 s, so the physical timing must be confirmed), direction (2,-1,-1)/sqrt(6) in the wrist-frame measured dy:dx:dz, applied as a shift of the estimate in the part frame (frame mapping not measured). Rotation creep (3.5 to 5.7 deg) NOT included.
- Result: rate 0 mm/s placed 38/40 (Wilson 95% 83.5 to 98.6). Rate 0.3 mm/s (12 mm): 0/40 placed (Wilson 0.0 to 8.8; 33 partner_side_clear, 7 retract penetration). Rate 0.5 mm/s (20 mm): 0/40 placed (Wilson 0.0 to 8.8; 38 retract or nudge penetration, 2 other).
- Approximation caveat: the bench has no knob that moves the true part in hand while the planner stays blind. The creep was applied as a planner-estimate shift of E minus creep (the final placed error matches a blind planner with a truth shift of creep; the planned hand path differs and is computed with the creep included). The result therefore is not a clean "blind" measurement. A true in-hand truth-shift knob is needed to close this. Direction of bias is not established.
- Reading: a dock-time estimate alone does not hold at these rates. A re-estimate immediately before insert (or a closed-loop correction) is needed; the margin is already negative at 12 mm of creep.
- A first pass with the sign the other way (planner error E + creep) gave a planner-rejection pattern and is not used. Scratch only.

**Closed-loop options (design note, no code; accuracy from the tolerances above).** Tolerances (one-sided where noted): x about -2.5 mm (between -2 and -3), yaw about -0.2 deg on the negative side (between 0 and -0.25), joint ey +2 mm together with +0.5 deg falls. Combined budget for a re-estimate at insert: roughly 1 mm in x and 0.1 deg in yaw relative to the slot, with lateral margin.
- (a) Camera re-estimate of the slot relative to the hand just before insert (wrist or head camera, rack AprilTags, rack geometry). This removes the base estimate error. Needed accuracy: about 1 mm and 0.1 deg in the slot frame at 0.3 to 0.5 m. Typical tag pose errors at that range are of the same order or larger than this; measured accuracy is needed before any claim. Multiple tags per slot would be required.
- (b) Compliant or force-limited insert using joint effort only. This does not correct the error; it caps the reaction that tips the body (the fall starts with 10 to 12 N of contact). Needed: a cap well below the 10 N contact seen before the fall, plus the stall trip. It would turn a fall into a missed insert, not a placement.
- (c) Bounded search or retry. After an abort the part is held near the mouth (not lost), so a retry is possible. Search range must cover the error (a few mm, 0.5 deg) with steps of about 0.5 mm and 0.1 deg; the cost is retries and the risk of wearing the part edge.
- Recommendation for the next item: a true in-hand truth-shift knob (to measure creep without the approximation), a stall-detector test on the yaw +0.5 case, and a hand-rack force log.
## Follow-up 20261219d: balance during insert, creep window, re-estimate feasibility (DEVELOPMENT; gate pending; not a pass claim)

**1. Leg control during insert: code path (no code change).**
- Bench (`insert_bench.Bench.run`, the raw command line): `raw = f + kp*(target_cmd - sensed) - kd*qvel` on all 43 motors, clipped to actuator force limits. `kp`, `kd`, `limit` are `planner.arm.*`. `target` and `f` are the planned posture and feedforward of the insert segment, legs included. There is no balance feedback.
- Gains (`motion._Arm.__init__`, the same class the engine uses): hip and knee 800/27, ankle 650/23, waist 600/25, shoulder and elbow 255/9, wrist 120/2.5, hand 10/0.12. The insert planner binds the same `_Arm` (`insert_plan._bind_arm`).
- Engine docked path (`policy.step` -> `motion._Arm.step`, `engine.py` line ~357 `d.ctrl[:]=cmd`): the same PD law and gains, all 43 motors, legs to the planned posture. Docked runs (`walk=False`) use `g1_free.xml` with a free pelvis and no weld (the same model as the bench).
- SONIC (`locomotion.py`, `unloaded.py`, `carry.py`, `approach.py`): used only for walking and carry stages. It is not in the docked insert or place path in this worktree.
- Conclusion: the bench and the engine's docked insert use the same leg control. The fall is NOT a bench-only artifact of a missing balance controller relative to the engine path. It is a property of the docked stance in this sim, which has no balance controller during insert. Re-running the fall case would reproduce the same law (the bench already uses the engine gains), so no re-run was made. Whether the real robot's low-level controller would hold this is not established by this code.

**2. Creep window (see table below).** T is the dock-estimate-to-release time, measured from the bench timeline: settle 0.5 + squeeze 0.5 + raise 1.65 + align 0.6 + insert 2.7 = 5.95 s to the start of release.

**3. Re-estimate feasibility, offline (option a).**
- Sensors in the workcell model: no wrist camera in `g1_free.xml` (no `wrist_cam` body or camera); no AprilTags in `scene.xml`, `approach.xml`, `destination.xml` or `scene.json`. The only robot-mounted camera in the stock scene is `g1_head_rgb` (RGB-D; depth model 0.6 mm sigma assumed, 5 percent dropout, engine). The head sees the rack during approach (8,000 to 14,000 part-free rack pixels in the study), and sees 0 part pixels during the hold. The wrist-camera mount (configuration D) exists only on a dev/sensors commit, not in this model.
- Tag noise (noise-only, `tag_pnp_mc.py`, 2000 draws per row, IPPE_SQUARE, 60 mm 36h11 tag, wrist-camera intrinsics 960x540, fovy 42): measured corner sigma from the existing evaluator pipeline is 0.84 px at 0.40 m (`handeye_sim.measure_corner_sigma`, sigma_I 10/255, assumed sensor noise).

| range | tag px | sigma px | depth p95 mm | lateral p95 mm | in-plane yaw p95 deg | tilt p95 deg |
|---|---|---|---|---|---|---|
| 0.25 m | 169 | 0.2 / 0.84 | 0.57 / 2.45 | 0.14 / 0.60 | 0.14 / 0.55 | 1.5 / 5.7 |
| 0.35 m | 121 | 0.2 / 0.84 | 1.11 / 4.83 | 0.19 / 0.79 | 0.18 / 0.77 | 2.2 / 9.5 |
| 0.45 m | 94 | 0.2 / 0.84 | 1.93 / 8.01 | 0.25 / 1.07 | 0.24 / 1.01 | 2.8 / 14.1 |

- Need: depth about 2 mm (one-sided margin on the negative side), yaw about 0.25 deg (negative side). Single tag at the measured sigma (0.84 px) gives depth p95 2.5 to 5 mm and yaw p95 0.55 to 0.8 deg at 0.25 to 0.35 m. That does not meet the need. A 3x2 board pooling 24 corners reduces the noise roughly by sqrt(6) (estimate, not measured): depth about 1 to 2 mm, yaw about 0.3 deg, still above the need, and tilt stays large.
- Hand-eye and encoder terms, added on top: the study's extrinsic assumption (plus or minus 2 mm and plus or minus 0.5 deg) alone gives about 2.6 mm at a 0.3 m lever, which already exceeds the 2 mm need. The Amendment 4c hand-eye calibration failed on dev (19 to 151 mm error). Encoder noise (0.2 mrad) through FK is about 0.1 mm at 0.5 m, negligible.
- Head depth: not evaluated offline. Rack-face registration from the head depth could be tested, but the hand occludes the slot near the insert pose, and the head-to-hand chain adds the head mount and FK error. No head-depth accuracy number exists in this tree.
- Verdict: the existing sensors do not meet the need for option (a). A tag-based re-estimate needs (i) a wrist camera on the hand, (ii) a verified hand-eye calibration well below the 2 mm and 0.25 deg level, and (iii) a multi-tag board, with the rack-to-slot survey accurate to better than 1 mm. Each is a new requirement; none is measured.

**2. Creep window, planner-shift method (40 draws per row; 20 samples x holds 0 and 2; normal check; rotation creep not included; direction (2,-1,-1)/sqrt6 in the part frame, assumed).** Method caveat as in 20261219c: the bench has no truth-shift knob, so the creep is applied as a shift of the planner estimate. The placed error matches a blind planner with a truth shift, but the planned hand path includes the creep. Not a clean blind measurement.

| creep rate | window T | total creep mm | placed / 40 | Wilson 95% | failures |
|---|---|---|---|---|---|
| 0 | none (baseline) | 0 | 38 | 83.5 to 98.6 | 2 |
| 0.3 mm/s | 5.95 s (dock to release) | 1.8 | 27 | 52.0 to 79.9 | 13 partner_side_clear |
| 0.5 mm/s | 5.95 s | 3.0 | 19 | 32.9 to 62.5 | 21 partner_side_clear |
| 0.3 mm/s | 2 s (re-estimate before insert) | 0.6 | 33 | 68.0 to 91.3 | 7 |
| 0.5 mm/s | 2 s | 1.0 | 29 | 57.2 to 83.9 | 11 |
| 0.3 mm/s | 40 s (20261219c) | 12 | 0 | 0.0 to 8.8 | 40 |
| 0.5 mm/s | 40 s (20261219c) | 20 | 0 | 0.0 to 8.8 | 40 |

- Measured window: T = 5.95 s (settle 0.5 + squeeze 0.5 + raise 1.65 + align 0.6 + insert 2.7, to the start of release). The earlier T = 40 s was the wrong window. The physical dock-to-release time on the robot is not in this tree and must be confirmed.
- Reading: a dock-time estimate with a 6 s window leaves roughly 50 to 70 percent placement at 0.3 to 0.5 mm/s. A re-estimate within about 2 s leaves roughly 60 to 80 percent. Neither is a placement claim; the planner-shift method and the sample count (40) carry wide intervals.
- Failures at T = 5.95 s are partner_side_clear (partner gate). The creep here moves the partner margin, not the hand penetration.

**3. Re-estimate feasibility (option a), offline.** Table and sensor inventory are in the section above. Result: existing sensors do not meet the need (depth about 2 mm, yaw about 0.25 deg). Single-tag noise at the measured 0.84 px is depth p95 2.5 to 5 mm and in-plane yaw p95 0.55 to 0.8 deg at 0.25 to 0.35 m. A board is an estimate only. A wrist camera, a verified hand-eye calibration and a rack survey to better than 1 mm would each be needed, none measured.

Data: `creep_window_20261219d.json` (summaries only). Scratch run folders are kept outside the repo (creep T-sweep and tag-noise scripts).

## Follow-up 20261219e: creep direction check, static CoM margin (DEVELOPMENT; gate pending; not a pass claim)

**Creep direction (corrected).** The earlier creep rows used (2,-1,-1)/sqrt6 as a part-frame vector applied as a world-frame shift. Both were wrong. The measured wrist-frame dy:dx:dz = +2:-1:-1 is (x,y,z) = (-1,+2,-1)/sqrt6 in the wrist frame. Converted to the bench world frame with the hold wrist rotation (hold 0): (0.539, -0.806, 0.244); hold 2 nearly the same. In the part frame (T_part_hand): (-0.03, 0.77, 0.64). The old vector differed by about 48 degrees. Creep rows are being re-run with the world-frame vector per hold, the belief set to sample minus creep, plus a yaw-only rotation bound of 0.1 deg/s x 5.95 s = 0.6 deg (both signs; no axis estimate in the logs). Results pending; the earlier 5.95 s and 2 s rows are superseded.

**Static CoM margin (planned insert posture, no dynamics).** Feet span x about -586 to -416 mm; insert-end CoM x about -454 mm. The minimum margin along all planned waypoints is at the insert end: about 38 mm toward the toe edge (hold 0 nominal 38.5, hold 0 fall-case plan 38.6, hold 2 nominal 38.3, hold 2 fall-case plan 38.3). The heel-side margin is about 130 mm. The planned posture is therefore not statically near a support edge, and the fall case plan does not change the margin. The observed pelvis motion was toward -x (heel side). A 10 N push at about 1.12 m height gives about 11 N m; the restoring moment at the toe edge is about 13 N m, so a forward push of that size would be marginal. The fall is not explained by static support margin; it is an actuation or leg-tracking effect. Data: `com_margin_20261219.json`.

**Creep v4 and planner-base Monte Carlo (PARTIAL; summaries in `creep_planner_mc_v4_20261219.json`; gate pending).** Creep rows: world-frame direction per hold (corrected), belief = sample minus creep. Rotation: yaw-only 0.6 deg bound (no axis estimate in the logs). Planner-base MC: isotropic sigma (ey mm, x mm, yaw deg) drawn per draw; exec base nominal.

- Translation, 5.95 s: 0.3 mm/s 31/40 (62.5 to 87.7); 0.5 mm/s 29/40 (57.2 to 83.9).
- Translation, 2 s: 0.3 mm/s 35/40 (73.9 to 94.5); 0.5 mm/s 31/40 (62.5 to 87.7).
- Rotation bound, 5.95 s: +0.6 deg 40/40 (91.2 to 100); -0.6 deg 20/40 (35.2 to 64.8). The sign matters: the negative yaw is the binding direction, consistent with the single-axis yaw result.
- Planner-base MC, 1 mm / 0.1 deg: 32/40 (65.2 to 89.5). 2 mm / 0.25 deg: 27/40 (52.0 to 79.9), 4 pelvis drops over 50 mm. 3 mm / 0.5 deg: running.

**Creep v4 and planner-base MC, COMPLETE (360 runs, all rc=0).** Planner-base MC 3 mm / 0.5 deg: 16/40 placed (26.3 to 55.4), 8 pelvis drops over 50 mm. Full table in `creep_planner_mc_v4_20261219.json`. Planner-base MC summary: 1 mm/0.1 deg 32/40 (65.2 to 89.5), 4 falls not reported at this level (0 drops over 50 mm); 2 mm/0.25 deg 27/40 (52.0 to 79.9), 4 drops over 50 mm; 3 mm/0.5 deg 16/40 (26.3 to 55.4), 8 drops over 50 mm.

## Follow-up 20261219f: insert-stage compliance and stall retry (DEVELOPMENT; gate pending; NEGATIVE result for compliance)

Code (default off, flags-off regression: nominal hold 0 places, partner 39.61 mm, unchanged): `--insert-kp-factor`, `--insert-ff-factor`, `--insert-effort-cap` (insert stage, arm motors only); `--stall-retry` (needs `--stall-detector`): on a trip, hold, back off about 10 mm (assumed as 4 percent of the insert segment) from the measured posture, then re-insert once with a 0.01 rad arm offset opposite the arm tracking error sign. Proprioception only. One retry per insert. Reviewer: no blocking defects; non-blocking: stop replan is skipped after a retry (matters only with `--correct`, not used here).

Draws: planner-base error, identical to the creep v4 MC (L1 = 1 mm / 0.1 deg, L2 = 2 mm / 0.25 deg), exec base nominal, est x-error as in v4.

Probe (single case, plan +3 mm / +0.5 deg, hold 0): kp x0.3 alone falls (partner 422 mm); kp x0.5 falls; effort cap 5 N m falls; feedforward x0.0 falls (sags); feedforward x0.5 places (33.2 mm, legs err 0.025 rad). The ff x0.5 result was one probe; it was then taken to the MC as the compliant condition. This selection is a dev-case choice and is not independent evidence.

**MC, L1 (1 mm / 0.1 deg), 40 draws (hold 0 and 2), Wilson 95 percent:**
- Nominal: placed 32/40 (65.2 to 89.5), 0 falls.
- Compliant (feedforward x0.5): placed 20/40 (35.2 to 64.8), 17 falls (pelvis drop over 50 mm), median peak part-rack force 36 N (nominal 8 N), median leg error max 0.004 rad.
- Compliant plus retry: placed 20/40 (35.2 to 64.8), 17 falls, median peak force 46 N.

**MC, L2 (2 mm / 0.25 deg), hold 0 only (partial):**
- Nominal: placed 14/20 (48.1 to 85.5), 3 falls.
- Compliant (feedforward x0.5): 4/15 placed (10.9 to 52.0), 10 falls among 15 run; the remaining 5 draws of this condition were not started (queue stopped).
- Compliant plus retry: not run.

**Nominal plus retry (stiff arm, one retry), hold 0, same draws:**
- L1: placed 18/20 (69.9 to 97.2), 0 falls, 0 stall trips. Identical to nominal hold 0 (18/20).
- L2: placed 14/20 (48.1 to 85.5), 3 falls, 3 stall trips. Identical counts to nominal hold 0 (14/20, 3 falls). The retry did not change any outcome count; the three trips were all falls.

**Mechanism hypothesis (not measured).** Reduced feedforward or stiffness lets the arm reach a wedged or lipped contact without the planned lift and lowering, so the contact reaction goes into the body instead of the slot. The peak rack force rises from about 8 N to 36 N, and the reaction then loads the legs, whose tracking error grows. The retry does not address it because the trip fires at about the moment the pelvis starts to move (pelvis motion and the trip are both near 3.9 s in the fall case), so the back-off starts too late to unload the contact. This is consistent with, but does not prove, the coordinator's wedge hypothesis.

**Reading.** Compliance by reducing arm gains or feedforward is negative at L1 (20/40 vs 32/40, 17 falls vs 0) and does not reduce peak force. The single probe that placed was not reproduced. The one-retry offset is not effective at L2 (same counts). Neither option is recommended on this evidence.

Data: `compliant_retry_20261219f.json` (summary only). Scratch folders kept; the queue was stopped after the running jobs finished, so the unstarted L2 jobs have no folder.

## Follow-up 20261219h: contact diagnosis of nominal misses and falls (DEVELOPMENT; gate pending; evaluation-only truth)

Logging (evaluation only, no control change): the rack record now also holds hand-rack contacts (`hand_rack`) and the part quaternion. Data: `contact_diagnosis_20261219h.json`. Reference: nominal hold 0 placed run (first contact at 3.89 s, insert progress -369 mm).

| case | placed | partner mm | first contact (t s, part feature, rack feature) | lateral err at first contact (mm) | yaw err (deg) | insert progress vs ref (mm) | two-sided slot contact in insert | hand-rack contact | reading |
|---|---|---|---|---|---|---|---|---|---|
| L1 h0 s7 | no | 29.4 | 4.11, leading end (part frame x 215), target_divider_D01 | +0.45 | -0.12 | -418 (ref -369) | yes | retract, target_cheek0_1, 3.3 N | normal insert, over-travel, retract cheek contact |
| L1 h0 s18 | no | 29.7 | 4.02, leading end, divider | +1.09 | -0.29 | -395 | yes | retract, cheek, 5.9 N | normal insert, retract cheek contact |
| L1 h2 s1 | no | 28.2 | 3.78, leading end, 38 N first contact | -2.85 | +0.06 | -342 | yes | none | lip-side contact at first touch (38 N), shorter insert |
| L1 h2 s4 | no | 28.0 | 4.06, leading end, divider | +0.37 | -0.10 | -397 | yes | retract, cheek, 7.0 N | normal insert, retract cheek contact |
| L1 h2 s5 | no | 28.8 | 3.91, leading end, divider | -0.14 | +0.04 | -365 | yes | none | normal insert |
| L1 h2 s12 | no | 28.5 | 4.11, leading end, divider | +0.32 | -0.09 | -411 | yes | retract, cheek, 6.9 N | normal insert, retract cheek contact |
| L1 h2 s18 | no | 27.4 | 4.02, leading end, divider (2.8 N) | +0.69 | -0.18 | -387 | yes | none | normal insert |
| L1 h2 s19 | no | 28.8 | 4.01, leading end, divider | +0.01 | -0.00 | -387 | yes | none | normal insert |
| L2 h0 s3 | no (fell) | 477 | 3.78, lip (part frame y +8), divider, 11 N | -2.21 | +0.15 | -349 | yes | none | lateral lip catch, then fall |
| L2 h0 s4 | no (fell) | 582 | 3.77, lip (part frame y +13), part_S15_h115, 25 N | -4.73 | -0.04 | -346 | one side (+y) | none | lateral lip catch, then fall |
| L2 h0 s5 | no (fell) | 632 | 3.78, lip (part frame y +10), divider, 24 N | -2.73 | +0.07 | -348 | yes | none | lateral lip catch, then fall |

Classification (this set only):
- **L1 misses (8):** not a lip catch and not a short insert. First contact is the normal leading-end contact at zero force, lateral within 1.1 mm and yaw within 0.3 deg. Insert progress is within about 50 mm of the reference, and the two-sided slot contact persists (229 to 301 insert ticks) on both walls. Four of eight show a hand-cheek contact during retract (3 to 7 N), after the insert. Reading: a slot-wall wedge through the insert, with a retract cheek contact in half. Yaw at first contact is mostly negative (mean -0.1 deg); lateral has no consistent side.
- **L2 falls (3):** a lateral lip catch. First contact is on the +y lip (part frame, +8 to +13 mm) with 11 to 25 N, and the lateral error at first contact is -2.2 to -4.7 mm. The insert is about 21 mm shorter than the reference, and the robot then falls. Yaw is small (under 0.15 deg). This is the one consistent lateral side in the set.
- Hand-rack contact before the fall: none in the L2 cases (the hand does not contact the rack before the fall).
- Lateral side: consistent only in the L2 falls (+y lip). The L1 misses show no consistent lateral side. A lateral bias may be the next step only for the L2 falls.

## Follow-up 20261219h-yaw: commanded insert-yaw offset sweep (DEVELOPMENT; gate pending)

Code: `--insert-yaw-offset-deg` (default 0) applies the offset through the planner estimate only (est_rot z minus the value; x and y must be 0). Dev planner-base draws (L1 and L2, 20 each), hold 0, same arguments as the nominal run. Offset 0 is the nominal hold-0 run of the same draws. Data: `yaw_bias_20261219h.json` (summary only).

| level | yaw offset (deg) | placed / n | Wilson 95% | missed | fell (pelvis drop > 50 mm) | plan failed | peak part-rack force (N, max over draws) | max leg error (rad) |
|---|---|---|---|---|---|---|---|---|
| L1 | 0 | 18/20 | 69.9 to 97.2 | 2 | 0 | 0 | 11.4 | 0.0046 |
| L1 | +0.2 | 20/20 | 83.9 to 100.0 | 0 | 0 | 0 | 15.2 | 0.0046 |
| L1 | +0.4 | 18/20 | 69.9 to 97.2 | 2 | 0 | 0 | 15.2 | 0.0046 |
| L2 | 0 | 14/20 | 48.1 to 85.5 | 6 | 3 | 0 | 60.2 | 0.0731 |
| L2 | +0.2 | 16/20 | 58.4 to 91.9 | 3 | 1 | 1 | 45.2 | 0.0732 |
| L2 | +0.4 | 16/20 | 58.4 to 91.9 | 3 | 1 | 1 | 41.5 | 0.0735 |

Reading: no monotone trend. L1 peaks at +0.2 and returns to the baseline count at +0.4. L2 improves by two placements at both +0.2 and +0.4 and does not improve further, so the L2 gain is flat above +0.2. Every interval overlaps the baseline interval, so no offset is distinguishable from 0 at these n. Diminishing returns: no further yaw values are run. The yaw offset default stays 0.

Lateral test at yaw +0.2: see the next section.

## Follow-up 20261219i: commanded lateral insert offset at yaw +0.2 (DEVELOPMENT; gate pending)

Code: `--insert-lateral-offset-mm` (default 0, world y of the estimate, through the planner only; not with --replan). Dev planner-base draws (L1 and L2, 20 each), hold 0, yaw +0.2 deg in all rows. Reference row is lateral 0 at yaw +0.2 (the yaw sweep). Data: `lateral_bias_20261219i.json` (summary only).

| level | lateral offset (mm) | placed / n | Wilson 95% | missed | fell | plan failed | peak part-rack force (N, max) | max leg error (rad) |
|---|---|---|---|---|---|---|---|---|
| L1 | 0 | 20/20 | 83.9 to 100.0 | 0 | 0 | 0 | 15.2 | 0.0046 |
| L1 | -0.5 | 17/20 | 64.0 to 94.8 | 3 | 0 | 0 | 13.1 | 0.0051 |
| L1 | -1.0 | 17/20 | 64.0 to 94.8 | 3 | 0 | 0 | 13.9 | 0.0057 |
| L2 | 0 | 16/20 | 58.4 to 91.9 | 3 | 1 | 1 | 45.2 | 0.0732 |
| L2 | -0.5 | 16/20 | 58.4 to 91.9 | 3 | 1 | 1 | 44.6 | 0.0737 |
| L2 | -1.0 | 17/20 | 64.0 to 94.8 | 2 | 0 | 1 | 44.2 | 0.0472 |

Reading: a negative lateral offset costs placements on L1 (20/20 to 17/20 at both values). On L2 the -1.0 mm offset removes the one fall and adds one placement, which is one run and inside the noise. No offset is chosen from these dev draws; the default stays 0. This is not evidence for a lateral bias in either direction. The L2 +y lip finding in 20261219h is not resolved by a -y command at these values.
