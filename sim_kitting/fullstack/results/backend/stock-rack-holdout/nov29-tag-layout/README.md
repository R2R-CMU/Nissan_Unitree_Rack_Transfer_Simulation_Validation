# How many printed tags does the workcell need?

We removed 42 of the 136 printed AprilTags and ran the same original rack, parts, right hand and G1 sensors. The 94-tag layout kept the front, top and grasp-feature labels on each part. The two side labels came off. We kept pocket labels in columns 1, 3 and 5 of both racks and removed them from columns 2 and 4. The simulator used one G1 head RGB-D camera, joint encoders and the IMU throughout.

| Printed location | Original | Reduced |
|---|---:|---:|
| Part faces across 15 parts | 75 | 45 |
| Pockets across both racks | 30 | 18 |
| Rack frame and chassis | 26 | 26 |
| Floor | 4 | 4 |
| Wall sign at the turn | 1 | 1 |
| **Total printed** | **136** | **94** |

Every physical code uses the AprilTag 36h11 dictionary. OpenCV’s ArUco detector decodes it. A separate optional end-board ID (214) existed only in the original survey and was removed from the reduced survey. Ordinary alphanumeric pocket labels and painted colored features remain on both layouts. The 42 omitted IDs have no printed geometry, surveyed pocket corners or eligible per-part face entries in the reduced system. The printed 94-tag layout and the original have identical calibrated contact geometry, body masses and inertias, joint and actuator signatures. Their seeded initial poses match within every pair.

## How the robot uses the tags

**Finding the rack.** The head camera measures the pixel corners of visible pocket, frame, floor and wall tags. The controller knows their surveyed coordinates. It uses those pixel-to-map correspondences, the camera mount calibration and IMU attitude to estimate the robot pose. At the rack, the hatch inspection also uses the registered head depth to fit visible rack geometry.

**Finding the part.** Each work order identifies the requested serial. A matching printed face identifies that workpiece; the corners and known face placement estimate its position and orientation. The controller checks the observed part near the expected slot and near the right hand. When a serial is unavailable, a separate estimator can use the part’s painted color marks and, where applicable, head depth. Finger closure resistance is estimated from joint encoders. A visible tag alone never establishes opposing hand contact or correct placement.

In the successful reduced-tag S08 run, the controller accepted 279 rack or aisle localization updates across 284 head images. It obtained 28 part pose measurements, including 26 from serial labels and 2 from painted marks. [Controller measurements for every order](runtime-observations.json)

On the same 1,057 archived original head exposures, filtering the omitted IDs after decoding reduced frames with any surveyed tag from 1,035 to 1,022, frames with two or more from 998 to 951, and frames with a serial on the requested body from 288 to 284. These counts isolate image coverage at fixed camera poses. The physical trials below measure what happens when the robot must act on the changed images. [Same-path image counts](same-path-optical-coverage.json) · [Matched head-camera images](paired-head-view.png)

## Three preselected top-row orders

| Source → pocket | Family | Tags | Outcome | Dropped | Time to outcome |
|---|---|---|---|---:|---:|
| S01 → D01 | back door finisher | 136 · earlier run | [Lost visual confirmation of the load](http://100.122.29.80:8770/history?run=stock-pilot-am-3142304106-head-rgbd-s01&camera=policy-head) | 1 | 20.02 s |
| S01 → D01 | back door finisher | 136 · fresh repeat | [Lost visual confirmation of the load](http://100.122.29.80:8770/history?run=stock-tags136-ba-3142304106-head-rgbd-s01&camera=policy-head) | 1 | 20.04 s |
| S01 → D01 | back door finisher | 94 · reduced | [Could not establish a pinch](http://100.122.29.80:8770/history?run=stock-tags94-ba-3142304106-head-rgbd-s01&camera=policy-head) | 0 | 38.46 s |
| S02 → D02 | lh upper b pillar | 136 · earlier run | [Lost localization from the head view](http://100.122.29.80:8770/history?run=stock-pilot-am-2946971498-head-rgbd-s02&camera=policy-head) | 0 | 66.15 s |
| S02 → D02 | lh upper b pillar | 136 · fresh repeat | [Lost visual confirmation of the load](http://100.122.29.80:8770/history?run=stock-tags136-ba-2946971498-head-rgbd-s02&camera=policy-head) | 0 | 40.86 s |
| S02 → D02 | lh upper b pillar | 94 · reduced | [Lost localization from the head view](http://100.122.29.80:8770/history?run=stock-tags94-ba-2946971498-head-rgbd-s02&camera=policy-head) | 0 | 62.09 s |
| S03 → D03 | upper hatch finisher | 136 · earlier run | [Robot tilt limit](http://100.122.29.80:8770/history?run=stock-pilot-am-64420181-head-rgbd-s03&camera=policy-head) | 1 | 43.98 s |
| S03 → D03 | upper hatch finisher | 136 · fresh repeat | [Lost visual confirmation of the load](http://100.122.29.80:8770/history?run=stock-tags136-ba-64420181-head-rgbd-s03&camera=policy-head) | 1 | 20.08 s |
| S03 → D03 | upper hatch finisher | 94 · reduced | [Could not extract the part](http://100.122.29.80:8770/history?run=stock-tags94-ba-64420181-head-rgbd-s03&camera=policy-head) | 1 | 17.86 s |

All three top-row orders needed intervention with either sticker layout. Both 136-tag runs had two drops across the three orders. The 94-tag run had one. No order in this group completed unaided, so there is no successful top-row cycle time to compare. These results do not establish a minimum tag count. [Scored trials and per-camera verification](matched-results.json)

## Two starts selected after the 136-tag rack completed them

We separately reran two seeds that had already completed on the original 136-tag layout. Both were tested from source on the reduced rack, and both also received a fresh 136-tag repeat. This selection asks whether earlier successes reproduce. These starts are not an unbiased reliability sample.

![S08 leaves the source, the right hand carries the B-pillar and the released part rests in D08](s08-sequence.png)

| Source → pocket | Family | Tags | Outcome | Dropped | Time to outcome |
|---|---|---|---|---:|---:|
| S08 → D08 | lh upper b pillar | 136 · earlier run | [Placed unaided](http://100.122.29.80:8770/history?run=stock-pilot-am-2081721030-head-rgbd-s08&camera=grip) | 0 | 37.88 s |
| S08 → D08 | lh upper b pillar | 94 · reduced | [Placed unaided](http://100.122.29.80:8770/history?run=stock-tags94-ba-2081721030-head-rgbd-s08&camera=grip) | 0 | 37.76 s |
| S08 → D08 | lh upper b pillar | 136 · fresh repeat | [Placed unaided](http://100.122.29.80:8770/history?run=stock-tags136-ba-2081721030-head-rgbd-s08&camera=grip) | 0 | 37.12 s |
| S14 → D14 | lh upper b pillar | 136 · earlier run | [Placed unaided](http://100.122.29.80:8770/history?run=stock-pilot-am-3964273196-head-rgbd-s14&camera=grip) | 0 | 35.58 s |
| S14 → D14 | lh upper b pillar | 94 · reduced | [Could not establish a pinch](http://100.122.29.80:8770/history?run=stock-tags94-ba-3964273196-head-rgbd-s14&camera=grip) | 0 | 26.34 s |
| S14 → D14 | lh upper b pillar | 136 · fresh repeat | [Lost localization from the head view](http://100.122.29.80:8770/history?run=stock-tags136-ba-3964273196-head-rgbd-s14&camera=grip) | 0 | 19.82 s |

The G1 seated the same B-pillar at D08 on all three runs. S08 and D08 are in column 3 and kept their own pocket stickers. S14 and D14 are in column 4 and lost theirs. At D14 the original success did not repeat on either layout. The 94-tag run could not establish a pinch, while the fresh 136-tag run lost localization. This test did not establish that the robot can reliably serve an unlabeled pocket.

The RTX 5090 ran physical simulation and head-camera rendering. Code-as-policy control ran on the workstation CPU with zero training episodes. All fresh full-source orders have the original robot head feed and seven synchronized recorded views. Replaying only the saved sensor images, IMU and measured joints reproduced every logged motor command. Rack positions, lighting, physical tag sizes, adhesive placement and head-camera calibration are simulation assumptions that still need measurement at Nissan. [Success-selected pairs](secondary-pair-results.json) · [Test protocol](protocol.json)
