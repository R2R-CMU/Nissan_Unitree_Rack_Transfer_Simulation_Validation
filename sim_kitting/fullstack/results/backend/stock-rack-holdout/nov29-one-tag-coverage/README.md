# How many fixed markers does the G1 need on the D08 route?

With eight markers, the G1 seated the part on 2 of two attempts and finished unaided on 1 of two. With 13 markers, it seated the part on 1 of two attempts and finished unaided on 1 of two. With zero markers, the controller could not establish its starting position on either run.

All three layouts used one G1 head RGB camera, joint encoders and an IMU. Both racks kept their original collision geometry, mounts and cells. The parts kept their painted features and raised visual landmarks. The only software change was which fixed-tag IDs belonged to the map. No robot or part position from the simulation was available to the controller.

![Three genuine head-camera exposures from the same robot and part starting pose](head-views.jpg)

| Start | Printed markers | Physically placed | Completed unaided | Dropped | Help | Time to outcome | Result |
|---|---:|---:|---:|---:|---:|---:|---|
| 2554518947 | 13 | 1 | 1 | 0 | 0 | 40.942 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2554518947-head-rgb-s08&camera=policy-head) |
| 2554518947 | 8 | 1 | 0 | 0 | 1 | 43.963 s | [placement unverified by camera](http://100.122.29.80:8770/history?run=stock-route-single-bn-2554518947-head-rgb-s08&camera=policy-head) |
| 2554518947 | 0 | 0 | 0 | 0 | 1 | 3.020 s | [head localization unavailable](http://100.122.29.80:8770/history?run=stock-route-zero-bn-2554518947-head-rgb-s08&camera=policy-head) |
| 2071254244 | 13 | 0 | 0 | 1 | 1 | 84.960 s | [placement unverified by camera](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2071254244-head-rgb-s08&camera=policy-head) |
| 2071254244 | 8 | 1 | 1 | 0 | 0 | 36.240 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-route-single-bn-2071254244-head-rgb-s08&camera=policy-head) |
| 2071254244 | 0 | 0 | 0 | 0 | 1 | 3.020 s | [head localization unavailable](http://100.122.29.80:8770/history?run=stock-route-zero-bn-2071254244-head-rgb-s08&camera=policy-head) |

Time to outcome includes failures. Successful cycle times are listed separately in the scores. These two validation starts were held out of marker selection. Their outcomes under the 13-tag controller were already known. The two cases do not establish a hardware minimum across the rack.

## Where the eight markers came from

The source rack kept 107, 110, 307. The destination rack kept 197, 198, 199, 337, 339.

Two earlier simulated robot runs supplied 519 training images. In 509 of them the camera saw at least one of the thirteen markers. Eight was the smallest subset that kept one visible marker in all those images. The number of images with two or more signs fell from 464 to 312. The floor, walls and parts carried no printed tags.

## Same images, fewer markers

On each archived 13-marker run we gave both versions of the pose estimator the exact same RGB frames, camera calibration and inertial attitude. The eight-marker calculation ignored prints outside its map. The normal controller still received the original estimate and reproduced all its recorded motor commands. The positional differences below compare two camera estimates. Physical accuracy requires an independent position reference.

| Start | Frames | 13-marker estimates | 8-marker estimates | Zero-marker estimates | 95th percentile horizontal difference |
|---|---:|---:|---:|---:|---:|
| 2554518947 | 321 | 313 | 311 | 0 | 20.3 mm |
| 2071254244 | 653 | 629 | 627 | 0 | 10.5 mm |

Using only the exposures where *both* estimators returned a pose, we compared each result with the physical pelvis position after the run. The 95th-percentile horizontal errors were 41.8/38.5 mm on seed 2554518947 and 24.3/25.7 mm on seed 2071254244 for 13/eight markers. The controller never received the physical reference. [Pose scoring](optical-errors.json)

On seed 2554518947, the eight-tag G1 left the part in D08, 20.91 mm and 12.92° from its target, with zero drops. It still asked for help. During withdrawal and final verification, the head camera supplied 51 distinct release exposures, returned 22 part poses and accepted 17 release observations. During final verification, the camera confirmed 1 of 25 exposures. [Read the head-camera decisions](stock-route-single-bn-2554518947-head-rgb-s08-release-check.json)

The zero-marker baseline tests the current localization algorithm, which needs a surveyed visual landmark before it can command a transfer. A system using a natural-feature map or a different localization method would need its own test.

## Evidence

All six runs have an independent motor-command replay and eight full-duration station recordings. The RTX 5090 ran MuJoCo Warp and the i9-14900K ran inference. None of the six orders used new human-video, teleoperation or simulation training episodes. The two earlier training recordings above informed placement of the printed markers.

[Predeclared test](protocol.json) · [Exact layout selection](reduced-layout.json) · [Scores, camera counts, and recording checks](results.json)
