# Measured approach to the top receiving pocket

An operator command sent S02 to D02 with the G1 head and optional right-wrist RGB-D cameras. The new stance controller measures the G1's position from printed rack markers and head depth. It commands the existing walking controller while the right arm inserts the B-pillar trim. If the G1 backs away by 140 mm during insertion, it stops with its hand closed and requests help.

| Full-source run | Elapsed simulation time | Dropped | Intervention | Outcome |
| --- | ---: | ---: | ---: | --- |
| Seed 4187464910 | 120.001 s | Yes | Yes | Timed out during carry |
| Same seed, independent repeat | 15.720 s | Yes | Yes | Lost visual confirmation of its grasp |
| New seed 84907552 | 47.945 s | No | Yes | Detected reverse travel during insertion |

All three are failed autonomous transfers. The two same-seed trials exercised the variability of the GPU physics run. The new-seed run reached the new stance controller and the evaluator measured a final position error of 274.33 mm. Its fingers remained closed when the controller stopped.

## Matched physical insertions

The controller reconstructed the incoming phase history from the original RGB-D frames and the original driver’s encoder and IMU readings. All 1,860 phases matched the failed run through entry to pre-insertion. The old archive does not contain the per-tick desired motor target.

| Physical pre-insertion state | Controller | Outcome | Final error |
| --- | --- | --- | --- |
| AB failed approach | Original | Lost localization after backing away | 8,531 mm |
| Same AB start | Direct head range | Detected reverse travel | 444 mm |
| Previously successful D02 approach | Direct head range | Inserted, released and verified | 22.54 mm, 9.95° |

On the archived failed approach, the G1 head still saw the rack as the robot started backing away. At 44.744 s it had already lost 100 mm of forward progress. The upper part was initially tilted 21.9° and rotated to 49.5° before contacting the rack. In the previously seated approach the corresponding angles were 3.5° and 3.2°. The wrist camera could read the original serial in all 31 sampled insertion frames in the well-held run and none of 103 in the failed run.

The 27 film routes for the three full-source trials were checked over the team Tailscale network. Their hashes and durations are on the station. [Watch the fresh start](http://100.122.29.80:8770/onboard?trial=rack-servo-ah-84907552-head-wrist-rgbd-s02&camera=policy-head&time=43).

A separate test added gradual compensation for persistent measured position error. Both failed physical starts still required help. From the original AB incoming state that controller approached within 161 mm but ended 1,251 mm from the pocket at 172.15°. From seed 84907552 it approached within 71 mm and finished 257 mm away at 21.51°. No new production preset uses the stronger gains.

## Printed serial visibility

The existing front-face serial is partly hidden by the hand when the grasp differs. Moving that sticker 30 mm sideways and 24 mm down on the proxy’s face allowed a calibrated pose measurement in 80 of 103 insertion images from the AB failure. The older seated D02 retained 30 of 30 readable images. A third grasp from seed 84907552 yielded zero measurements in 106 insertion images. These are camera render comparisons at the same archived physical poses. None of the three full-source runs used a relocated sticker.
