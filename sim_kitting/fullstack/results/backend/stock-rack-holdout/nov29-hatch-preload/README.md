# Keeping the hatch in the right hand

Extra finger pressure kept the lower-row hatch between opposing fingers for about one extra second during withdrawal. That part still slipped. Both controllers dropped all three hatches. This test gives no reason to switch the default grip.

The G1 uses three finger encoders to sense when the thumb and an opposing finger stop moving freely during closure. The candidate then increases the closing command gradually on those joints if they unload. All three orders used one head RGB-D camera, encoders and IMU, on the original 49-tag rack with painted features and zero part stickers.

| Order | Grasp | Opposed contact during lift | Opposed contact during final 0.5 s of withdrawal | Longest continuous hold after clearing source and moving 100 mm | Order result |
|---|---|---:|---:|---:|---|
| S03 → D03 | [Original](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4195496235-head-rgbd-s03&camera=grip) | 51/51 ticks | 0/25 | 0.00 s | load observation missing, 18.38 s |
| S03 → D03 | [Added preload](http://100.122.29.80:8770/history?run=stock-hatch-preload-bq-4195496235-head-rgbd-s03&camera=grip) | 51/51 ticks | 0/25 | 0.02 s | load observation missing, 18.40 s |
| S12 → D12 | [Original](http://100.122.29.80:8770/history?run=stock-noparttag-bb-1455550702-head-rgbd-s12&camera=grip) | 51/51 ticks | 0/25 | 0.00 s | load observation missing, 19.32 s |
| S12 → D12 | [Added preload](http://100.122.29.80:8770/history?run=stock-hatch-preload-bq-1455550702-head-rgbd-s12&camera=grip) | 51/51 ticks | 0/25 | 0.00 s | load observation missing, 19.32 s |
| S09 → D09 | [Original](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2427138255-head-rgbd-s09&camera=grip) | 51/51 ticks | 25/25 | 6.94 s | placement unverified by camera, 36.20 s |
| S09 → D09 | [Added preload](http://100.122.29.80:8770/history?run=stock-hatch-preload-bq-2427138255-head-rgbd-s09&camera=grip) | 51/51 ticks | 25/25 | 10.12 s | placement unverified by camera, 39.56 s |

The hold measure requires simultaneous thumb and index or middle finger contact, zero contact between the part and the source rack, and at least 100 mm of outward travel from its initial position. Scoring uses the physics trajectory after the order. These signals are unavailable to the controller.

| Controller | Unaided | Dropped | Required help | Successful cycle time |
|---|---:|---:|---:|---|
| Original | 0/3 | 3/3 | 3/3 | No completed orders |
| Added preload | 0/3 | 3/3 | 3/3 | No completed orders |

## What the encoders changed

- S03 (seed 4195496235). Preload engaged at 9.80 s with a maximum added travel of 0.140 rad. Applying the candidate to the original sensor recording first altered its output at 9.78 s.
- S12 (seed 1455550702). Preload engaged at 10.72 s with a maximum added travel of 0.140 rad. Applying the candidate to the original sensor recording first altered its output at 10.72 s.
- S09 (seed 2427138255). Preload engaged at 10.06 s with a maximum added travel of 0.140 rad. Applying the candidate to the original sensor recording first altered its output at 10.10 s.

## When the hand lost the hatch

| Source | Grasp | Last opposing contact during withdrawal | Camera inspection began | Help requested after loss | Earlier indication from signed encoder lag |
|---|---|---:|---:|---:|---:|
| S03 | Original | 12.74 s | 14.74 s | 5.64 s | 0.28 s after loss |
| S03 | Added preload | 12.46 s | 14.76 s | 5.94 s | 0.36 s after loss |
| S12 | Original | 12.36 s | 15.68 s | 6.96 s | 0.34 s after loss |
| S12 | Added preload | 13.42 s | 15.68 s | 5.90 s | 0.32 s after loss |

Opposing contact here requires contact on the pickup boss with normals pointing more than 120° apart. During withdrawal, both grips pinched the two faces perpendicular to the pickup face’s local x-axis. On S03 with extra preload, the hatch and the source rack still touched for 41/166 withdrawal samples. On S12, the pickup face still touched the shelf at the last opposing fingertip contact. S09 kept both fingers on the pickup boss through the entire withdrawal in both runs and failed later at placement.

The current camera-and-encoder load inspection requested help several seconds after the source slip. The current encoder check compares absolute joint error to the original closing angle. With added preload, the fingers can move past that angle and still appear loaded. In these two slipping trials a retrospective check against the *actual commanded angle*, using the signed direction of closing, recognized 250 ms of unloading within 0.36 s of the last opposing contact. It did not trigger during the S09 withdrawal. This diagnostic did not control the robot. An earlier alarm could shorten the wait for help after the hatch slips.

All 7,565 commands reproduced from the robot's sensors. All 48 camera films passed trajectory, duration and near-end frame checks. All six orders used zero new training episodes of any type. Vision and inference ran on the i9-14900K, with MuJoCo Warp and camera rendering on the RTX 5090. Jetson inference remains unmeasured.

The comparison uses three known starts and one upper hatch geometry. Fresh contact trajectories can vary on the GPU even from identical initial states. Counts describe these runs only.

[Registered cases and tolerances](protocol.json) · [Full scores, motor replay and cameras](results.json)
