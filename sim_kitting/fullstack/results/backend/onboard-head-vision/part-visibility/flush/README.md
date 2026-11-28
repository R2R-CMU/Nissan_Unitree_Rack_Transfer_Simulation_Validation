# Head camera with flat serial labels

Each of the 15 proxy parts carries five removable black-and-white labels. The smallest encoded edge is 17 mm and the largest is 34 mm. This experiment removes the three posts, three raised coloured balls, four coloured dots and two decorative stripes from every simulated part. All removed elements had zero mass and no contact geometry. A valid observation requires the printed serial for the part in the work order. The detector uses image corners and registered depth when available. Rack and aisle AprilTags remain in place.

On the same 387 head frames used in the original five-trajectory comparison, the flat labels yielded 170 estimates. Of these, 161 were within 15 mm and 15° of the correct physical part. Zero estimates were closest to another stocked part. The long trim and fingers frequently obscure code corners. The original part colours and raised markers plus serial labels yielded 294 estimates on those frames, 285 inside that tolerance. The counts describe correlated image observations.

| Source | Supply shelf | Accurate poses at pickup | During carry and insertion | During release and withdrawal |
|---|---|---:|---:|---:|
| S07, back-door finisher | Middle | 16/22 | 19/81 | 6/10 |
| S08, B-pillar trim | Middle | 18/22 | 25/42 | 6/9 |
| S09, hatch finisher | Middle | 19/22 | 6/44 | 4/9 |
| S03, hatch finisher | Top | 2/23 | 16/24 | No release |
| S11, B-pillar trim | Bottom | 20/34 | 4/45 | No release |

The independent native MuJoCo test used Unitree walking, the right Dex3 hand and one head RGB-D camera. On seed 83017, S08 completed in 37.14 simulated seconds with 3.55 mm final position error and 1.66° orientation error. S07, S09 and S11 lost visual confirmation of the load. Native development results and the MuJoCo Warp/SONIC experiments have separate denominators. All dimensions and workpiece labels are test-fixture assumptions.

[Per-frame results](summary.json) · [Native physical trials](native-summary.json)

## MuJoCo Warp results on the RTX 5090

One order per part family ran from the same randomized aisle start (seed 83017). A human intervention means the robot stopped and requested help. The reviewer can switch between the actual policy head capture and seven synchronized Blender views.

| Order and replay | Observed stop | Lift | Simulated time to stop |
|---|---|---:|---:|
| [S07 back-door finisher](http://100.122.29.80:8770/onboard?trial=flat-serial-g-83017-head-rgbd-s07) | The head lost the part label while the robot was inspecting its grip at the source rack. | 52.1 mm | 19.18 s |
| [S08 B-pillar trim](http://100.122.29.80:8770/onboard?trial=flat-serial-g-83017-head-rgbd-s08) | The robot lost the rack landmarks while turning with the part. | 81.4 mm | 23.30 s |
| [S09 hatch finisher](http://100.122.29.80:8770/onboard?trial=flat-serial-g-83017-head-rgbd-s09) | The head could not confirm the part in the hand at the receiving rack. | 84.6 mm | 26.04 s |

All three orders required help. The independent scorer recorded zero completed transfers and zero drops in three attempts. Successful cycle time is unavailable. Training episodes were zero for human video, teleoperation and simulation. An Intel Core i9-14900K ran inference. The RTX 5090 ran MuJoCo Warp and rendered the camera images. Jetson Orin latency remains unmeasured.

The label layout assumes five printable surfaces per proxy part, a surveyed rack, calibrated RGB-D and permission to apply removable labels. The workpieces have a common grasp boss. A separate development test caught the source part earlier by inspecting the head image throughout withdrawal. In native MuJoCo, this allowed S07 and S09 to carry their parts across the aisle. Both subsequently stopped when the camera could not confirm the load at the receiving rack. [Native withdrawal test](native-withdrawal-comparison.json)

## Two additional B-pillar starts

The unchanged flat-label policy completed [S08 seed 530709](http://100.122.29.80:8770/onboard?trial=flat-turn-g-530709-head-rgbd-s08) in 39.92 seconds and [S08 seed 913041](http://100.122.29.80:8770/onboard?trial=flat-turn-g-913041-head-rgbd-s08) in 35.74 seconds. The workpieces rested in pocket D08 after the right fingers released them. Both runs were unaided. Including the original S08 turn failure, two of three tested B-pillar starts completed. Only one starting pose per other part family was included in this panel.

## Using the depth under the flat label

With the same head camera and print positions, the K policy uses the measured depth across a decoded serial when estimating its pose. In the same three MuJoCo Warp runs, [the B-pillar trim reached D08](http://100.122.29.80:8770/onboard?trial=metric-label-k-83017-head-rgbd-s08) unaided in 35.82 s, with 6.66 mm position error and 1.91° angular error. [The hatch trim reached the receiving rack](http://100.122.29.80:8770/onboard?trial=metric-label-k-83017-head-rgbd-s09) and the camera measured its turn. The final wrist error measured from sensors was 34.84° and the independent scorer measured 33.43°. [The back-door finisher](http://100.122.29.80:8770/onboard?trial=metric-label-k-83017-head-rgbd-s07) still required help during pickup. The paired G result was zero accepted in three. K completed one of three. Neither dropped a part in these three attempts.

Across the earlier full 15-part inspection-d head RGB-D panel, seven runs stopped because the head lost track of the load. Four finishes still showed three or four finger links touching the part. Three had already dropped the load. The remaining eight runs ended with one success, three placement checks, and one stop each for the source view, grip closure, lift check and rack localization. Four of the fifteen orders dropped their part. [Independent terminal contact audit](inspection-d-family-stops.json)

A separate native MuJoCo run explored a modified back-door fixture. With a lower front label and a more open V-guide, the finisher rested in D07 after release in 39.66 s. The checker measured 17.57 mm and 16.93° from the pocket reference. One of five native 55°-guide trials completed (seeds 83017, 83018, 83019, 530709 and 913041). [Independent contact and placement score](native-door-guide-s07-83018.json)

The matched 5090 fixture experiments use the same five flush labels and head camera. The original receiver and 55° V-guide use identical control settings and work orders. Each published row includes the independent drop and pose checks, the actual head-camera recording, and the rendering certificate. [Paired receiver trials and replays](frozen-door-guide/summary.json)

The frozen M receiver completed a 5090 back-door transfer from S07 to D07 in 37.04 s. The right hand lifted the part 107.5 mm. It settled 10.96 mm and 8.09° from the drawing, with zero drops or interventions. All 1,853 motor commands reproduced from the recorded sensors. This start was selected after it passed a six-start native development screen. The frozen M Warp run uses G’s printed-label pose reader and checks agreement with registered depth. The separate depth-plane fallback was used in native development and K. [Actual head recording](frozen-door-guide/door-m-confirm-1700569-head-rgbd-s07/policy-head.mp4) · [Right-hand close-up](frozen-door-guide/door-m-confirm-1700569-head-rgbd-s07/film-grip.mp4) · [Tailnet playback receipts](frozen-door-guide/door-m-confirm-1700569-head-rgbd-s07/station-films.json)

Two new S07 starts were generated before testing and received no native screening. The guide and sensor configuration stayed fixed. Seed 1339369626 finished in 36.460 s, with 8.73 mm and 4.28° error. Seed 1062890228 lifted the part 45 mm, then lost its grip while withdrawing. The part rested back on the source rack and the robot requested help at 18.579 s. Both had zero scored drops. A factory that also counts a slip back onto the source support as a drop should count the second slip separately. [Blind test protocol](frozen-door-guide/blind-seeds.json) · [Successful transfer in the right hand](frozen-door-guide/door-m-blind-1339369626-head-rgbd-s07/film-grip.mp4) · [Grip loss and stop](frozen-door-guide/door-m-blind-1062890228-head-rgbd-s07/film-grip.mp4)

The original receiver and the 55° guide were also each tested at seeds 83017, 83018 and 83019. The original receiver completed one of three orders, with one drop. The guide completed zero of three, also with one drop. It retained the part at 83018 but the finisher stayed tilted. In the separate live browser retry of the native-selected 1700569 guide case, the part landed in D07 with 31.69° error. [Browser retry](http://100.122.29.80:8770/onboard?trial=station-13c1560de97b42389c0202e6f62125b5)
