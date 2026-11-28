# Rack-to-rack trials on the team RTX 5090

[Start a simulated order](http://100.122.29.80:8770/onboard#order) · [Compare the three camera setups in the same 15 scenes](http://100.122.29.80:8770/onboard?trial=inspection-d-1020416611-head-rgbd-s08&scope=group&compare=1#developer)

## What the robot can do

The G1 has now placed each of the three trim families at least once using its right hand and one head camera. The successful examples used different controller or rack revisions. No revision has completed a continuous 15-part order unaided.

| Part transferred | Vision used | Time | Recording |
| --- | --- | ---: | --- |
| B-pillar trim | Head RGB | 41.16 s | [Operator repeat, S08 to D08](http://100.122.29.80:8770/onboard?trial=station-68c8957595b64bcf9a08ab3427023fde&camera=grip&time=19) |
| Upper hatch finisher | Head RGB and depth | 33.52 s | [S09 to D09](http://100.122.29.80:8770/onboard?trial=receiver-l-3171226975-head-rgbd-s09&camera=grip&time=16.8) |
| Back-door finisher | Head RGB and depth | 37.04 s | [S07 to D07](http://100.122.29.80:8770/onboard?trial=door-m-confirm-1700569-head-rgbd-s07&camera=policy-head) |

The back-door run used flat printed part labels and a 55° receiving guide. The G1 lifted the part 108 mm and released it 11 mm and 8.1° from its target. This start was selected after a development trial. Two other GPU starts with that setup failed. When the operator repeated the successful start, the part landed in D07 but rotated 31.7° off target. The robot called for help at 39.86 s, and the scorer rejected the placement. [Successful back-door transfer](http://100.122.29.80:8770/onboard?trial=door-m-confirm-1700569-head-rgbd-s07&camera=grip&time=22) · [Operator repeat](http://100.122.29.80:8770/onboard?trial=station-13c1560de97b42389c0202e6f62125b5&camera=policy-head)

On two new back-door starts chosen before testing, this same setup completed one transfer in 36.46 s. On the other, the hand lifted the part 45 mm, lost its grip, and the part came to rest on the source rack. The G1 called for help at 18.58 s. Neither run met the recorded drop criterion of floor contact or 30 mm of unsupported descent. [Successful start](http://100.122.29.80:8770/onboard?trial=door-m-blind-1339369626-head-rgbd-s07&camera=policy-head) · [Stopped start](http://100.122.29.80:8770/onboard?trial=door-m-blind-1062890228-head-rgbd-s07&camera=policy-head)

Start with the [operator's head-RGB transfer from S08 to D08](http://100.122.29.80:8770/onboard?trial=station-68c8957595b64bcf9a08ab3427023fde&camera=grip). The operator repeated a recorded B-pillar setup. The G1 lifted the part 113 mm and confirmed it at rest, 17.7 mm from the target, with no drop or help. The transfer took 41.16 simulated seconds and 42.89 wall-clock seconds. Choose **Repeat this setup** and then **Start on the 5090** to run the same work order again.

On a separate continuous order, the G1 completed the first B-pillar transfer in 41.64 simulated seconds using its head RGB camera, joint encoders and pelvis IMU. Watch past that point to see the second part time out. [Watch the continuous order through the policy camera](http://100.122.29.80:8770/onboard?trial=insertion-e-240613-head-rgb-shipment&camera=policy-head).

For a closer view of the grasp and release, open the [36.66-second head RGB-D transfer](http://100.122.29.80:8770/onboard?trial=inspection-first-head-depth-s08&camera=grip). The angle selector includes the controller's original exposures, the Blender views of the robot and racks, and reconstructed optical views from the same physics run.

A follow-up used flat, printed serial labels on the proxy part. On three identical B-pillar starts, head RGB alone completed 3/3 with zero drops (40.36, 40.32 and 40.30 s). Head RGB-D completed 2/3 (39.92 and 35.74 s). On the third it lost its rack position during the carry and stopped. [Compare the sensor setups](http://100.122.29.80:8770/onboard?trial=flat-turn-g-530709-head-rgb-s08&scope=group&compare=1#developer) · [Watch the right-hand grasp and turn](http://100.122.29.80:8770/onboard?trial=flat-turn-g-530709-head-rgbd-s08&camera=grip).

Letting the arm advance as soon as its encoders showed it had reached the next waypoint saved 2.60 s on one B-pillar start (40.36 to 37.76 s). On the other two starts it lost sight of the part or tipped far enough to drop it. The original timing completed all three. On two fresh 15-part orders with that original timing, both RGB and RGB-D transferred one part on the first order and needed help on the first part of the second order. [Faster arm timing](http://100.122.29.80:8770/onboard?trial=arrival-n-83017-head-rgb-s08&camera=policy-head) · [Continuous orders](http://100.122.29.80:8770/onboard?trial=flat-orders-g-1476991-head-rgb-shipment&scope=group&compare=1#developer).

With shorter guides in the simulated receiving pocket, the G1 also carried an upper-hatch finisher from S09 to D09 using head RGB-D. It lifted the part 100 mm and placed it 34.17 mm and 6.68° from the target pose in 33.52 s. Independent inspection confirmed release and support in the requested pocket. The robot verified the placement without help. The revised guide is a proposed fixture for testing. [Watch the hatch transfer](http://100.122.29.80:8770/onboard?trial=receiver-l-3171226975-head-rgbd-s09&camera=grip) · [Replay using camera, encoders and IMU](receiver-l-3171226975-head-rgbd-s09/sensor-replay.json).

The operator used **Repeat this setup** to run the same hatch order again, with the same camera, seed and controller. This time the hatch rested against one guide as the hand opened. It briefly settled on the shelf, then the middle finger touched it again and it fell. The robot called for help at 42.46 s. Across these two runs the result was one unaided placement and one drop. Both simulations began with identical joint and part positions, velocities and first motor command. The largest difference in generalized position at the first 20 ms sample was 1.49 × 10⁻⁸. [Watch the operator repeat](http://100.122.29.80:8770/onboard?trial=station-a6e289efb6514341b0db9bbeb37103c5&camera=grip&time=34).

## How often it worked

On November 28, the team station finished all 48 runs of the matched sensor comparison. Each setup attempted all 15 cells individually and then received a continuous 15-part order. The 15 single-cell scenes had different robot starts and part poses, shared across the three setups. Here are the results for the individual cells.

| Camera setup | Correct placement without help | Dropped parts | Needed help | Time on successful transfers |
| --- | ---: | ---: | ---: | ---: |
| Head RGB | 0/15 | 0/15 | 15/15 | — |
| Head RGB and depth | 1/15 | 4/15 | 14/15 | 35.88 s |
| Head and wrist RGB-D | 1/15 | 6/15 | 14/15 | 37.92 s |

All three continuous orders stopped on the first part. Both head-only setups physically seated that part and asked for help confirming it. Across all 48 runs the most frequent stop was losing sight of the load (17 runs), followed by failure to confirm release (9). No setup qualifies for a factory reliability or speed claim. The separate head RGB success above used revised control software.

In the 15 single-cell head RGB-D tests, the controller stopped seven times because it could no longer see the load. Reviewing the contacts after each run showed why that signal matters. In four cases the trim was still between the right fingers. In the other three it had actually fallen. Treating every missing observation as a successful grasp would let a drop go undetected.

All 48 runs have the original head images and seven synchronized views of the complete motion. The 16 wrist-camera runs also have their original wrist images. Chromium opened and checked the duration of all 400 recordings over the team network. [Playback checks](scorecards/inspection-d-playback.json)

[Complete comparison and Nissan KPIs](scorecards/inspection-d-scorecard.md) · [All cells and stop reasons](scorecards/inspection-d-cells.csv) · [Earlier two-seed comparison, 96 runs](scorecards/rack-b-scorecard.md)

With the shorter hatch guides, a second matched sweep tested every cell independently and then ran one continuous order with each head-camera mode. RGB completed 1 of 15 independent placements unaided (6 drops, 14 help requests). RGB plus depth completed 2 of 15 (9 drops, 13 help requests). Neither continuous order finished. Across the 15 dropped parts, the first measured drop occurred during insertion for 5, finger opening for 2, carrying for 4, and grasping, lifting, extracting or backing out for 1 each. Both opening drops involved the upper hatch. Three of the four carry drops involved back-door trim. These phase counts come from the saved physics after the runs. All 256 recordings opened over the team network and covered their scored run within 0.02 s. [Playback receipts](scorecards/receiver-l-playback.json) · [Compare the 15 cells](http://100.122.29.80:8770/onboard?trial=receiver-l-3171226975-head-rgbd-s09&scope=group&compare=1) · [KPI table](scorecards/receiver-l-scorecard.md) · [Drop timing by cell](scorecards/receiver-l-drop-phases.json)

## One cart for all three parts

The `common-cart-u` experiment combines five receiving pockets per trim family in a single rack. Both head-camera modes use the same robot, 15 free parts, rack geometry and 15-part sequence. The controller chooses the part skill from the operator's work order. On the original recordings, the combined controller reproduced every motor command from the three successful individual transfers. Four new continuous orders use two unseen starts (901009688 and 3039584005), each with head RGB and with head RGB plus depth. The G1 carries on from its last position after each successful placement. The first request for help ends that order. [Geometry and replay checks](common-cart-u-qualification.json) · [Earlier continuous-order results](scorecards/flat-orders-g-scorecard.md)

All four orders have finished. Each camera setup attempted three parts across its two orders, completed one B-pillar transfer without help, dropped one part and needed help twice. The remaining 27 of 30 parts per camera setup were unattempted. The successful transfers took 34.72 s with RGB and 37.38 s with depth on different starts. On the first RGB-D order the B-pillar trim was correctly seated 9.35 mm and 1.99° from target, but the controller called for help confirming it. Neither setup finished a full order. In an empty scene containing the robot alone, the recorded head exposures, encoders and IMU reproduced all 11,706 motor updates from the four orders exactly. [Matched full-rack results](scorecards/common-cart-u-scorecard.md) · [Watch the RGB run through the second part](http://100.122.29.80:8770/onboard?trial=common-cart-u-901009688-head-rgb-shipment&camera=grip)

## What the controller used

In the RGB order, replaying 1,231 head-camera frames with the recorded encoders and IMU reproduced all 8,196 motor commands and decisions exactly in a scene containing only the robot. The three successful flat-label RGB runs also reproduced exactly, across 6,052 control steps and 918 exposures. Blanking the camera made the robot stop after 3.02 seconds. The controller also had the order, robot calibration, nominal part shapes and a surveyed map of the printed rack markers. Each physical part was free to move. The independent scorer used simulator truth to check contact, lift, release and retention in the assigned pocket. [Continuous-order replay](insertion-e-240613-head-rgb-shipment/sensor-replay.json) · [Flat-label RGB replay](flat-turn-g-913041-head-rgb-s08/sensor-replay.json).

MuJoCo Warp physics and image generation ran on the RTX 5090. Perception and policy inference ran on the workstation's Intel Core i9-14900K. The code-as-policy task controller used zero new training episodes. Its repeated simulation evaluations and the pretrained SONIC gait are separate. Jetson performance is unmeasured.

The three proxy trim families weigh 85–99 g. This comparison used marked parts and a modeled grip feature. Robot starts varied by up to 55 mm fore/aft, 80 mm sideways and 12° in yaw. Parts varied by up to 8 mm fore/aft, 12 mm sideways and 12° in yaw in their source pockets. The tests cover this fixture and pose range. Nissan's production dimensions, timing baseline and numeric acceptance thresholds remain open.
