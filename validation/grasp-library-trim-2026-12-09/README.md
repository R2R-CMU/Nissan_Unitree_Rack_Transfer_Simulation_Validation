# Dex3 grasp library feasibility on the scanned Nissan trim (standalone simulation, 2026-12-09)

Question (user, 12-09): given the part's STL and our end effector (Unitree Dex3 on the G1), can we build a library of
robust grasps offline, so that at run time only the part's pose estimate changes and the rest of the pipeline stays?
Does GraspGen-X (NVlabs, CVPR 2026) help?

Scope: the hand alone, welded to an ideal (stiff) arm; no robot body, rack, cameras or station. No GPU is used
(GraspGen-X runs on the CPU here because a teammate's batch holds the GPU). Nothing here touches the station, the
frozen cohorts or the pipeline code.

## Files
Copied from the working directory `/home/r2r/.local/share/r2r-grasp-lib/study` (scripts use absolute paths there).
Final results: `final.py` -> `final_F.jsonl` (no support), `final_T.jsonl` (on a table), `final_R.jsonl` (robustness).
Superseded runs are kept for the record (see Results). `trim_s1.00*/`: the scan (`visual.stl`) and our rebuilt
convex colliders. `ggx/*.npz`: GraspGen-X proposals. Not included: the GraspGen-X clone and checkpoints (NVIDIA
licence; re-fetch from github.com/NVlabs/GraspGenX and Hugging Face) and its gripper mesh pieces (`ggxcheck.py`
regenerates them). Run order: `colliders.py`, `pinch3.py`, `ggx_mesh.py` (in the GraspGenX env, GGX_CPU=1),
`control.py`, `final.py F T R`.

## Inputs and their status
- Part: `/home/r2r/nissan_trim_scan_and_simulation_2026-12-09/nissan_trim_mujoco/trim_visual.stl` (read-only).
  46.2 x 18.0 x 9.7 cm if the scan is in mm (unverified; the user estimates ~40 cm). The STL's normals are inverted
  (negative volume); the code inverts a copy. It is a thin shell: wall 4.0-4.6 mm (10th-75th percentile), which is
  suspiciously uniform and may be a reconstruction offset rather than a measured wall. Volume 299 cm3 -> about 0.3 kg
  for PP/ABS (0.2 kg at 87 % scale). Mass, friction and stiffness are unmeasured; the part is modelled rigid.
- Colliders: the supplied 488 hulls put 174 cm3 of collider outside the 299 cm3 part. `colliders.py` rebuilds
  tighter hulls (15 mm cells: 561 pieces, 94 cm3 outside, 10 cm3 of the part uncovered; 8 mm cells: 2106 pieces,
  43 cm3 outside, 38 cm3 uncovered). `trim_s1.00` (15 mm) is used; `blocked_part` counts are relative to it.
- Hand: `hand.py` takes our robot's exact Dex3 from a recorded adopted-controller scene (meshes, finger joints,
  damping, armature, torque limits 2.45/1.4 N m, fingertip pads, collision masks) and the pipeline's finger PD gains
  (kp 6.72, kd 0.0658). The wrist yaw hinge is removed and the wrist is welded to a mocap target with a reflected arm
  inertia of 0.05 kg m2.
- GraspGen-X: clone `NVlabs/GraspGenX` @16349a5c, checkpoints from Hugging Face (NVIDIA Open Model License; installed
  at the user's request 12-09), built-in gripper `unitree_g1`. That description is an older, smaller Dex3 than ours (palm 97 vs
  161 cm3; thumb base 2.5 cm further out); its meshes are Git LFS objects that the auto-setup did not fetch (pulled
  manually; inference does not need them). `ggx_mesh.py` runs it headless on the CPU: 100 grasps in 7-13 s.

## Method (`validate.py`, v3)
See the module docstring. Candidate sources (`candidates.py`): `own` (wall pinches on the scanned surface, 12
approach directions, both thumb sides); `ggx` (GraspGen-X proposals mapped semantically: grasp point snapped to the
wall along the closing axis, each thumb side reported separately); `ggxpalm` (GraspGen-X proposals mapped by aligning
the two hands' palms). Postures: `pinch` (a fingertip pinch chosen in `pinch3.py` so that the three pads, not the
links, touch a 4.4 mm plate first) and `wrap` (the pipeline's own closed posture, physics.HAND_ANGLES). Two outcomes:
- precise: the grasp point moves < 10 mm and the part turns < 8 deg in the hand from the end of closing to the end
  of the shake (release settle included);
- secure: the same limits counted from after the release settle (the part may first shift into the hand's force
  balance, then must not move during lift and shake).

## Rig defects found and fixed before any reported number
1. The copied wrist subtree kept the unactuated wrist-yaw hinge: the hand swung freely (up to 93 deg) whenever the
   fingers moved. Every trial before the fix is invalid (`sweep1_INVALID_wristjoint.jsonl`, `sweep2_partial_v2a.jsonl`
   predates the secure metric).
2. Unbalanced, saturated closing (two fingers against one thumb) shoved the part 30-70 mm: pinch posture re-chosen,
   thumb supplies the squeeze, fingers near a position stop.
3. Independent review (Opus) of v1: slip measured at the part origin instead of the grasp point; release settle not
   counted; wrap frame put the wall between pads that never close on it (now the pipeline's grasp_center site);
   GraspGen-X grasp points up to 2 cm off the wall (now snapped); contact-on-surface check used a sampled KD-tree
   (now exact point-to-mesh); hand self-contact enabled (scene masks restored); friction forced to the pad value on
   every link (pads 1.0 / torsional 0.005, links 0.5, part 0.7 now); table mode never released its weld; pose error
   rotated about the world origin (now about the grasp point); shake started with a velocity step (now smooth).
4. Second independent review of v2: GraspGen-X palm-aligned grasps approached along our pinch axis instead of
   GraspGen-X's own approach (now the wrist palm normal); hand friction never applied because MuJoCo takes the larger
   of two geoms' friction (hand geoms now priority 1); in-hand slip sampled only at stage ends (now a running maximum);
   shake peaked at +-23 mm not +-30 mm; GraspGen-X snapping could pair hits on two different walls (now consecutive
   hits with the midpoint inside the part). It also confirmed the palm alignment of the two Dex3 descriptions
   (0.5-0.9 mm, 0.9 deg; same thumb side) and that the `own`/snapped wrap frame is degenerate (pads cross at the
   pipeline's closed posture), so wrap is tested only palm-aligned.
Controls after the fixes: a 4.4 mm plate pinched 8-38 mm in from its edge is held at every depth tested.

## Results (final run `final.py`, validate v3 after two independent reviews; provisional physics, see below)
Earlier sweeps (`sweep1*`, `sweep2*`, `robust*`, `stage3*`, `sweep_table*`) are superseded: they predate review-2
fixes (GraspGen-X palm approach axis, hand friction not applied, slip sampled only at stage ends, shake amplitude).

Definitions: `reachable` = neither blocked by the static collision check nor `no_contact`. `secure` = lifted 0.15 m and shaken (+-30 mm, each axis) with the grasp point moving < 10 mm and the part
turning < 8 deg in the hand at any time after the release settle (running maximum). `precise` (`why == 'ok'`) uses the
same limits from the end of closing, but sampled only at stage ends, so a few trials are precise and not secure. Every
secure table grasp was squeezed from both sides (thumb and finger normal force >= 2 N at the end).

Stage T (on a table) is the realistic case; stage F is an upper bound. In stage F the part is held by a weld until
the fingers close, and the shift when it is released is excluded from `secure` (median 10.5 mm, p90 30 mm over the secure trials; over all reachable trials
13 / 135 mm). On a table
the shift happens at the lift, when the table stops supporting the part - and there it counts: 382 table trials
failed at the lift (median 17 mm / 31 deg of in-hand motion; 178 dropped). So for a library entry the in-hand pose
after lifting is uncertain by about a centimetre and tens of degrees unless the grasp is near the centre of mass.

Stage F, no support (the part is held until the fingers close), 3 gravity directions, 0.3 kg (`final_F.jsonl`):

| source | posture | trials | reachable | secure | secure / reachable |
|---|---|---|---|---|---|
| own wall-pinch sampler | pinch | 9432 | 651 | 53 | 8 % |
| GraspGen-X snapped, thumb side +1 | pinch | 1200 | 153 | 59 | 39 % |
| GraspGen-X snapped, thumb side -1 | pinch | 1200 | 165 | 62 | 38 % |
| GraspGen-X palm-aligned | pinch | 1200 | 780 | 247 | 32 % |
| GraspGen-X palm-aligned | pipeline wrap (HAND_ANGLES) | 1200 | 777 | 264 | 34 % |

Stage T, on a table in each resting pose (`final_T.jsonl`) - the realistic case:

| resting pose (probability) | secure grasps | distinct proposals | sources |
|---|---|---|---|
| 0 (0.53) | 30 | 24 | own 8, GraspGen-X snapped 11, palm pinch 7, palm wrap 4 |
| 1 (0.25) | 4 | 4 | GraspGen-X palm pinch 4 |
| 2 (0.22) | 0 | 0 | - |

Most reachable table trials fail at the lift: a long part pinched off its centre pivots in the hand and slips.
Secure grasps sit near the centre of mass (own and snapped grasps only, 19 of the 34: median 35 mm vs 118 mm for reachable failures). Per distinct GraspGen-X
proposal (table stage, reachable), the confidence of those that were secure at least once is 0.80 vs 0.77 for those
never secure (20 vs 133 proposals) pooled over both mappings, but the sign reverses for snapped proposals alone
(0.76 vs 0.80, 9 vs 42): no consistent signal.

Stage R, robustness of the 34 table-secure grasps, on the table (`final_R.jsonl`; share of perturbed trials secure):

| perturbation | all | own | GraspGen-X snapped | palm pinch | palm wrap |
|---|---|---|---|---|---|
| mass 0.45 kg (above the 0.2-0.33 kg estimate) | 44 % | 25 % | 36 % | 55 % | 75 % |
| pad friction 0.7 | 91 % | 100 % | 100 % | 82 % | 75 % |
| wrist 10 mm (6 directions) | 53 % | 60 % | 42 % | 56 % | 58 % |
| wrist 20 mm | 27 % | 25 % | 20 % | 35 % | 29 % |
| 3 deg (6 axes) | 84 % | 98 % | 83 % | 77 % | 79 % |
| 6 deg | 67 % | 75 % | 67 % | 55 % | 83 % |

No grasp survives all six 10 mm and all six 3 deg errors. Of the 245 position-error failures, 148 are `blocked`
(a static collision check of the pre-grasp/grasp pose against the colliders, which are oversize - so this is
pessimistic). Among unblocked trials: 10 mm 108/153 secure (71 %), 20 mm 55/107 (51 %).

## What this means for the pipeline (the user's question)
- The architecture can stay: perception -> pose -> grasp from a per-part library -> the existing reach/close/lift and
  transfer. But "a library of robust grasps" does not by itself give robustness on this part with this hand:
  1. the library must be built against the support/fixture the part actually sits in (free-space grasps were mostly
     blocked on a table; one resting pose had none) - for the cell that means the supply-rack pocket geometry;
  2. the run-time pose error must be well under 10 mm (at 10 mm 29-47 % of attempts fail, at 20 mm 49-73 %, depending on how much of the static collision
     block is real),
     or the grasp must be closed-loop: re-measure with the wrist camera on approach and correct, or comply;
  3. the closing posture must be part of each library entry (the pipeline's fixed closed posture was tested only
     with palm-aligned approaches: 34 % of reachable secure without support, but 4 of 124 on a table, and its
     cylinder control fails; a fingertip pinch is the posture that worked for wall grasps);
  4. mass matters: at 0.45 kg less than half survive the shake - measure the real part.
- GraspGen-X helps, modestly: among reachable candidates its snapped pinches are secure about 5x as often as our
  uniform sampler's without support (38-39 % vs 8 %) and about 3x on a table (11/63 vs 8/151); palm-aligned it is
  about on par on a table (15/250) but supplied every grasp for resting pose 1. The table counts are small. It does not replace the physics check (its score barely predicts success), and its
  built-in `unitree_g1` is an older Dex3; onboarding our exact hand (config for our URDF) is a cheap next step.

## Provisional / not measured
Scale (the 0.87 arm was not run), the finer 8 mm colliders (not run), mass, friction, rigid part (the trim flexes), stiff ideal arm, colliders 31 %
larger than the scanned part, no robot body, no rack, no perception noise model beyond fixed offsets. The `secure`
definition was set after seeing the first sweep. The cylinder wrap control does not pass, so wrap evidence is weaker
than pinch evidence. Hand geoms have contact priority 1 (v3), so hand-part contacts use the hand's own friction and the robot scene's
pad solref/solimp (.008 1 / .95 .995 .0005) instead of a mix with the part's defaults; links have no torsional
friction (condim 3; pads condim 4). Known small issues left in: under 3-6 deg rotation errors the palm-aligned
pre-grasp is taken from the perturbed pose (up to ~5 mm lateral shift of the pre-grasp); 2 of 358 snapped GraspGen-X
points sit in a hit pair narrower than 2 mm. Numbers are counts over trials, not independent grasps (pinch/wrap and both thumb sides share
proposals; 24 distinct proposals behind pose 0's 30 grasps).
