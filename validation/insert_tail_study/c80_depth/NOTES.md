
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
