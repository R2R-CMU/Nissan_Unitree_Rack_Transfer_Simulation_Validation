# Back-door trim withdrawal on the original stock rack

We ran one top-row transfer (S04 to D05) and one middle-row transfer (S07 to D07). The comparison uses the exact starting pose and part orientation of each previous full-source order. Both tasks had failed before, so the two cases are useful for debugging and cannot estimate fleet reliability.

The experimental controller keeps the hand closed and backs straight out along the source pocket. It requests a turn only when two G1 head images, 35–350 ms apart, agree on the part pose in the hand and put the rear edge at least 15 mm outside the rack. The part outline comes from the proxy drawing. The two-frame test also checks finger encoders. MuJoCo part position and contact data are available only to the independent scorer.

## Full orders

| Route | Controller | Placement | Drops | Help | Time to stop | Outcome |
|---|---|---:|---:|---:|---:|---|
| S04 → D05 | [Prior depth-enabled](http://100.122.29.80:8770/history?run=door-triangle-depth-bi-2528961609-head-rgbd-s04&camera=policy-head) | 0 | 0 | 1 | 43.663 s | load observation missing |
| S04 → D05 | [Straight withdrawal](http://100.122.29.80:8770/history?run=door-withdraw-edge-bj-2528961609-head-rgbd-s04&camera=policy-head) | 0 | 0 | 1 | 28.459 s | head localization lost |
| S07 → D07 | [Prior depth-enabled](http://100.122.29.80:8770/history?run=door-triangle-depth-bi-2338871477-head-rgbd-s07&camera=policy-head) | 0 | 0 | 1 | 66.130 s | camera timeout source observation missing |
| S07 → D07 | [Straight withdrawal](http://100.122.29.80:8770/history?run=door-withdraw-edge-bj-2338871477-head-rgbd-s07&camera=policy-head) | 0 | 1 | 1 | 29.859 s | load observation missing |

The time column includes failed attempts. Successful cycle time requires an independently accepted placement. The control and candidate use the same fixture, cameras, joint actuators, locomotion model and initial physical state. Small GPU contact differences may accumulate even with an identical initial state.

The G1 stopped before the extra withdrawal on S04. This order did not exercise the new clearance check.

The G1 began the extra withdrawal on S07. During withdrawal the head camera supplied 8 usable part poses. The maximum observed rear-edge clearance was 27.65 mm. The scored rear edge was 39.63 mm clear when the robot started to carry.

## What caused the middle-row drop

The trim cleared the source opening at 15.980 s. While turning toward the assembly rack, it hit the source rack again at 18.499 s (source_cell04_shelf). At the last opposed grasp, 18.939 s, the G1 had turned 49.3° and the trim was touching source_cell10_divider-1. The first floor contact was at 19.719 s. The source-clearance check verified a straight exit. This run shows that the planned turn also needs room for the full width of the part. [Contact timeline](carry-contact-evidence.json)

On its last source image the G1 measured 551.3 mm from the pelvis to the rack and a 533.8 mm radius from the pelvis to the farthest part corner. Even an in-place turn with an unchanged grasp would have had only 17.5 mm of clearance. A turn while walking has to account for the pelvis path and the arm motion too. [Head-only measurement and replay](swept-clearance-head.json)

## Restored source grasps

The following pairs replay the original stock motor commands up to 0.16 s before its first withdrawal decision. Each continuation starts from the same saved joint positions, velocities and controls. The solver warm start is omitted for both branches. Each stops at first carry, an operator intervention or 10 seconds. Negative clearance means the part still extends inside the source rack. These short continuations are excluded from every full-order KPI.

| Source | Branch | Prefix motor commands | Terminal phase | Physical rear-edge clearance | Part still on rack | Opposed finger contact |
|---|---|---:|---|---:|---|---|
| S04 | Prior depth-enabled | 1,531 | carry | -164.90 mm | yes | yes |
| S04 | Straight withdrawal | 1,531 | door clearance unverified | -86.79 mm | yes | no |
| S07 | Prior depth-enabled | 742 | carry | 9.43 mm | no | yes |
| S07 | Straight withdrawal | 742 | carry | 41.54 mm | no | yes |

## Camera and command checks

- S04 reproduced all 1,424 motor commands from 216 recorded head exposures plus the joint and inertial sensors. All eight full recordings of that same physics trajectory passed an HTTP playback and end-frame decode check. [Camera checks](door-withdraw-edge-bj-2528961609-head-rgbd-s04-views.json)
- S07 reproduced all 1,494 motor commands from 236 recorded head exposures plus the joint and inertial sensors. All eight full recordings of that same physics trajectory passed an HTTP playback and end-frame decode check. [Camera checks](door-withdraw-edge-bj-2338871477-head-rgbd-s07-views.json)

The observer cameras play the measured physics trajectory. Only the head camera supplied images to the controller. The CPU executed perception and the task program, and the 5090 ran MuJoCo Warp. All frozen controllers used zero new training episodes. [Protocol](protocol.json) · [Per-case scores](results.json) · [Matched continuation protocol](restore-protocol.json) · [Controller changes](candidate.patch)
