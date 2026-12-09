# Mark-free part pose: FoundationPose v mesh ICP on posebench (2026-12-09)
Data: 8 recorded gh orders re-rendered with marks hidden (build.py, build_views.py); masks from depth difference
against the scene without parts (empty rack / robot model), restricted to the source pocket, the hand's
neighbourhood (0.35 m) or the destination pocket. Noise-free depth; exact camera/robot poses (real-system
calibration and depth noise NOT included). Error = camera-frame pose v truth.
FoundationPose: /home/r2r/.local/share/r2r-foundationpose (commit a1b694b, torch 2.11 cu128, RTX 5090), 0.6 s per
register without a prior, ~0.2 s with 53 prior hypotheses. Licence: research/evaluation only (user approved for this test).

Gate used below (what a pipeline can know without truth): mask >= 300 px; for in-hand head views, reject masks
touching the image border (truncated part).
| case | camera | views | accepted | mm median / p90 / max | share < 10 mm | deg median / p90 |
|---|---|---|---|---|---|---|
| source, no prior | head | 118 | 80 | 1.5 / 3.7 / 8.7 | 100% | 0.7 / 2.4 |
| source, no prior | wrist | 118 | 118 | 1.1 / 1.6 / 3.0 | 100% | 1.1 / 2.0 |
| in hand, prior* | head | 116 | 34 | 2.4 / 5.8 / 97 | 94% | 1.6 / 3.9 |
| in hand, prior* | wrist | 116 | 114 | 1.9 / 116 / 160 | 82% | 2.4 / 34.5 |
| placed, prior* | head | 98 | 80 | 1.7 / 8.0 / 58 | 91% | 0.7 / 11.8 |
| placed, prior* | wrist | 97 | 46 | 2.2 / 128 / 224 | 76% | 3.2 / 31.5 |
*prior = true rotation perturbed by 8 deg (circular for verification: it cannot reveal a tipped/slipped part;
to be replaced by the pipeline's logged prior at its real exposures) (emulates the grasp entry / placement plan), hypotheses within 25 deg.
Current marker perception for reference (VIEWS.md): source 1.7 / 5.7 / 12.4 mm robot-relative.
Mesh ICP (icp_v2.py, multi-start + free-space), 1 order: source 5.9 / 17 / 29 mm, hand 1.4 / 31 / 187, placed 18.6 / 46 / 62.
Without a prior FoundationPose flips the near-symmetric box parts in hand (14 mm median, 55 deg).

Reading (CORRECTED after review): source-pocket results are promising but NOT yet comparable to the marker figure:
that one is robot-relative through the pipeline's own camera chain; these are camera-frame with exact camera pose,
noise-free depth and a perfectly aligned empty-rack reference for the mask. Pending: depth noise, mask from noisy
depth, reference rendered from a camera pose perturbed by the measured registration error. In hand and placed: good when the part is whole in view,
but 6-24% of accepted views are wrong by > 10 mm. Before integration a failure detector is needed (FoundationPose's
own score, agreement between head and wrist / successive exposures, consistency with the prior), measured as the
false-accept rate. Truncated head views in hand: the part extends past the image border.

## Realistic rerun (REAL_RESULTS.md, 2026-12-09)
Depth noise (1 mm + 2.5 mm z^2, dropout) and an empty reference rendered from a misregistered camera pose.
Robot-relative share within 10 mm, FoundationPose: source pocket 98-99% with rack-referenced registration (2 mm /
0.2 deg), but 19-25% with dead-reckoned registration (10 mm / 0.5 deg; the 8 mm mask threshold is below that error,
so this partly fails by construction). In hand 61-78% and placed 52-68% even with rack-referenced registration.
So: mark-free source picks look viable IF the camera is registered to the rack (rack tags are allowed); in-hand and
placement checks need more work (a hand-relative mask from the robot's own posed hand model should not depend on rack
registration; the rerun perturbed it anyway, so it may overstate the in-hand loss).
