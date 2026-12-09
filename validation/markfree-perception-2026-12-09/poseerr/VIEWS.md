# Every camera part-pose call of the pipeline (gh cohort, 8 orders, exact sensor replay) - 2026-12-09
`view_log.py` wraps `OnboardPolicy._view` during `onboard_replay.replay` (all 8 replays passed: commands identical);
`score_views.py` scores against the recorded truth. Perception here is the CURRENT marker-based one (coloured marks
on parts, which the user has ruled out for real parts), so this is the bar and the call map for a mark-free one.
Orders: 2 finished, 5 stopped placement_unverified_by_camera, 1 release_position_not_reached.

Per caller; "exposures" = calls with a camera frame available (other calls are ticks without a frame).
| caller (what it is for) | exposures | located | error when located (median / p90 / max) |
|---|---|---|---|
| _observe_source (part in pigeonhole, on the walk) | 341 | 35% | 1.7 / 5.7 / 12.4 mm robot-relative; 0.4 / 2.3 / 3.6 deg |
| _refine_pick (approach: reach_pre, enter, reach) | 1873 | 98.6% | 0.8 / 2.8 / 21 mm; 0.5 / 1.6 / 4.3 deg |
| _center_hatch_grasp (hatch, reach/close) | 279 | 98.2% | 1.1 / 1.8 / 7.9 mm; 1.3 / 2.3 / 4.2 deg |
| _inspect_held (in hand: lift, inspect_load, orient, carry) | 432 | 61% | 0.5 / 2.2 / 9.5 mm; 0.2 / 2.2 / 6.7 deg |
| _release_observation, withdraw (rack-referenced) | 2390 | 68% | 2.0 / 7.2 / 44 mm world |
| _release_observation, verify_placement (rack-referenced) | 932 | 32% | (same estimator) |

Reading: when the marks are seen the estimates are good (1-2 mm typical); what fails orders is NOT locating the part
at the placement check (32% of exposures in verify_placement) and in hand. A mark-free estimator therefore has to
(1) locate a placed part in its destination pocket (where a depth-difference against the known empty pocket is
available, as in posebench) and (2) a part in the hand (mask must exclude the hand: render-the-hand or
encoder-posed hand model subtraction), not only the source pigeonhole. Next: extend posebench with in-hand and
placed views and score ICP / FoundationPose on all three.

## Correction (2026-12-09, after review)
The located rates above are per `_view` CALL (one per control tick with a frame), not per camera exposure, and
"not located" mixes rack-registration skips with part-not-found. More important, the truth split of the
`placement_unverified_by_camera` stops (32 gh orders, 120 such stops): 107 parts were really misplaced
(not within 50 mm / 20 deg of the goal: back door 55, hatch 32, pillar 20; median 63 mm, 55 deg) and only 13 were
seated by the scorer's own test. The placement camera check mostly refuses correctly: the reliability loss is the
physical placement (insertion / release), not perception.
