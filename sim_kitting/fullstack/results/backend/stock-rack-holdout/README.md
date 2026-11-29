# Independent transfers on the original pilot racks

The G1 starts from the aisle for each of 15 single-part orders. Each source cell receives a different, predeclared starting pose, seed and stock arrangement. The study uses the three proxy trim families, one head RGB-D camera, joint encoders and a pelvis IMU. A run stops when the robot requests help. Each of the other orders still gets an independent attempt.

The controller uses the centered upper-hatch pinch and bounded withdrawal. The task program runs on the workstation CPU. The RTX 5090 runs MuJoCo Warp and produces the camera frames. The robot can see the printed part labels and surveyed rack markers. Nissan rack dimensions and friction are unmeasured.

The full sweep completed with 0/15 unaided placements, 8/15 drops and 15/15 requests for help. All eight views of every trial were verified through the team station. [Nissan KPI scorecard](full-rack.md) · [Results on the 5090](http://100.122.29.80:8770/onboard?scope=group&trial=stock-pilot-am-551592113-head-rgbd-s13)

On a second set of 15 starting poses, the same software seated two B-pillar trims unaided. Across both sets it seated 2/30, dropped 15/30 and requested help on 28/30. The top row remains 0/10. [Second scorecard, per-cell results and all 120 camera views](nov29-full-rack/README.md)

Moving the destination shelves down by 80 mm and removing the long internal guides were tested separately. The fixture tests also compared a plain shelf with a pair of short support blocks under each trim part. [Shelf height, guide strips and support blocks](receiver-design.md)

Before the second sweep finished, four additional full-source orders on the original top row brought the interim top-row total to 0/9 unaided, 4/9 dropped and 9/9 requiring help. The back-door finisher slipped at pickup, the hatch lost visual confirmation during its turn, and the B-pillar reached its shelf but stayed in the hand. [New starts and recordings](nov29-upper-starts/README.md)

## Which rack is in the test

The generated workcell matches all 140 named source and destination cell geometries in the archived inspection-D pilot scene. A previous run labeled “original D03” matched that slot but still used shorter hatch guides in D09. The successful 40.72-second trial also changed D03. This experiment restores both slots. [Geometry comparison](fixture-comparison.json)

The service waits for active team orders before starting a trial and uses one background simulation slot. It preserves all terminal outcomes in the team station. Full-length observer recordings are processed in the station's existing render queue. [Prespecified trials](protocol.json) · [Team recordings](http://100.122.29.80:8770/onboard?recordings=1)

## Head-camera coverage during release

A separate fresh S03 → D03 experiment used the same untouched rack and tested a change to the G1's hand and foot motion. The head camera confirmed the hatch trim during pickup. At 37.581 simulated seconds the robot began opening its right hand. An independent reconstruction measured the part's center 67.4 mm above the intended seated height, with no contact supporting it from the rack. It fell during release and hit the floor at 38.741 s. The system requested help. The final score recorded one drop and zero placements.

At opening, the two camera views show different things. The external hand camera shows the G1 still holding the trim. The simultaneous head image shows rack markers and dividers, with the trim and the grasp out of view. The external camera and the scorer's support/contact information were unavailable to the controller. A recent estimate of part orientation alone cannot establish that the shelf under the part is supporting it.

[Compare the two actual frames](D03-before-release.jpg) · [Watch the hand at opening](http://100.122.29.80:8770/history?run=source-footing-an-1059548187-head-rgbd-s03&camera=grip&time=37.58) · [See the original head image](http://100.122.29.80:8770/history?run=source-footing-an-1059548187-head-rgbd-s03&camera=policy-head&time=37.58)

In the last five images before the D03 drop, the rack markers and arm joint readings placed the palm at least 52 mm above the intended seat. Combining those readings with the last measured part-to-hand offset predicted the part was 57 mm too high at opening. The independent scorer measured 67 mm. In the earlier successful transfer on the modified D03 fixture, the same estimate fell to about 9 mm before opening. This gives the controller a way to reject an obviously high release with its existing sensors. A low estimate alone cannot confirm that the rack supports the part.

The independent S04 → D05 back-door trial exposed a different failure. The fingers were still commanded closed when the part slipped, 283 mm from its seat. Thumb and middle-finger encoder errors both fell from about 0.08 rad to less than 0.006 rad in 80 ms as those fingers finished closing. The part then hit the lower frame. [Sensor images and contact measurements](s04-drop.json) · [Watch the slip](http://100.122.29.80:8770/history?run=stock-pilot-am-2105861093-head-rgbd-s04&camera=grip&time=36.16)


## Can the hatch fit at the specified D03 pose?

The modeled hatch and its original rack slot collide even with the robot hand removed. With the hatch aligned to the specified shelf pose, its modeled grasp feature intersects a guide by 30.7 mm. On a straight descent at that alignment, interference is already visible 62 mm above the seat. The shortened guide in the alternate fixture clears the same feature. A shallower position with some support would miss the specified pose. The physical Nissan trim and rack still need to be measured together to determine which model dimensions should change. [See the two guide profiles](d03-guide-section.png) · [Scene geometry and support measurements](d03-installation.json)

In a separate MuJoCo Warp diagnostic, two trials resumed from the identical robot, part and motor state just before lowering. The original program opened the hand, and the hatch fell. The experimental release check held the hatch and requested help. Both trials remained incomplete. The two fresh full-route trials of the new check also required help before reaching the release decision. [Matched tests and recordings](../onboard-top-pockets/source-footing/RESULTS.md)
