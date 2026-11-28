# Upper hatch transfer on the original rack

Six full-source RTX 5090 trials used the G1’s right hand and one head RGB-D camera. The first seed reproduced a previously studied starting pose. The second, 1497332747, was selected before observing its result. Both source and destination racks used the stock geometry throughout, including a 290 mm upper destination shelf and 144 mm guides. The robot started in the aisle with all fifteen workpieces on the source rack. Each order requested S03 → D03.

| Control program | Seed 1059548187 | Seed 1497332747 | Verified placements | Drops | Orders requiring help |
| --- | --- | --- | ---: | ---: | ---: |
| Existing source handoff | Dropped during opening at D03, 40.502 s | Stopped while orienting the hatch, 36.840 s | 0/2 | 1 | 2 |
| Smoother source-to-carry handoff | Dropped during opening, 45.004 s | Dropped as the hand withdrew, 41.802 s | 0/2 | 2 | 2 |
| Smoother handoff with release interlock | Lost rack localization during carry, 34.059 s | Could not confirm the grasp, 19.279 s | 0/2 | 1 | 2 |

Time in the table is the duration to operator intervention. A successful cycle time could not be calculated for these six orders. Source-to-carry handoff limited the initial SONIC velocity command and arm motion, reset the navigation derivative at the rack change and could advance on an optical confirmation of shelf clearance. Both of those runs used the usual withdrawal completion condition. Both reached D03 with the hatch. The two baseline runs also extracted the hatch and reached the receiving area.

[Matched source trials](matched-source-orders.json) · [Geometry and texture check](stock-footing-geometry.json) · [All six station recordings](station-playback.json)

## What the head camera could tell before opening

In the 45.004 s failure, the head camera recovered the rack pose on all 30 insertion and all eight lowering exposures. The part’s serial was occluded throughout those 38 exposures. The controller last saw the part in its grip at 28.299 s. The rack position in a fresh image and the hand pose from motor encoders still placed the palm 52.6–56.2 mm above the intended part seat in the last five pre-opening images. At 37.581 s the inferred part center was 57.2 mm high. Independent physics scoring measured 67.4 mm, and recorded the hatch hitting the floor at 38.741 s.

In the previously verified 40.722 s transfer on the modified D03 receiver, the same empty-world calculation put the part 11.2, 9.8 and 9.0 mm high over the final three exposures. It used the same camera and encoders. The seated pose and physical support were scored separately.

The interlock uses three distinct surveyed rack measurements. If both the measured palm and inferred part center are consistently more than 35 mm high, it holds the fingers closed. It permits the normal opening routine when predicted position, orientation and finger posture meet its near-seat limits. An uncertain reading starts a 0.90 s wait for more images. An operator request still counts as an intervention. The height estimate alone cannot establish that the shelf carries the load.

[Failure exposures](source-footing-an-preopen-aperture.json) · [Successful reference exposures](hatch-withdraw-aj-preopen-aperture.json)

## Replaying the recorded sensor inputs

Replaying the original motor, IMU and image histories in a world containing only the robot reproduced the original motor commands up to the decision. The new interlock kept the hand closed at 37.581 s in the first original-rack failure and 34.379 s in the second. It permitted opening at the original 34.559 s in the successful modified-receiver run. Neither new full-source interlock trial reached its release check.

[First failure](source-footing-an-measured-veto.json) · [Second failure](source-footing-an-holdout-measured-veto.json) · [Verified transfer](hatch-withdraw-aj-measured-veto.json)

## Physical continuation from the same loaded pose

Both independent MuJoCo Warp restarts restored the same complete plant pose, velocity and control vector at 36.560 s, immediately before lowering. The preceding command and sensor history reproduced identically. Solver warm-start data were unavailable in the archived trajectory. These two continuations are excluded from the six full-source orders.

At 37.581 s, the original controller opened with no receiving-shelf contact. The hatch hit the floor at 38.681 s. At the same time the interlock requested help and held the fingers fully closed. The thumb and middle finger still held the hatch 67.45 mm above target with no receiving-shelf contact. The observation window ends at that request. This demonstrates a prevented opening at this checkpoint. It does not demonstrate a completed placement or continued support after a stop.

[Original physics continuation](restored-baseline.json) · [Interlock physics continuation](restored-interlock.json) · [Pre-opening sensor measurements](restored-interlock-observations.json)
