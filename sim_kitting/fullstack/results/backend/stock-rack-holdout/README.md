# Independent transfers on the original pilot racks

The G1 starts from the aisle for each of 15 single-part orders. Each source cell receives a different, predeclared starting pose, seed and stock arrangement. The study uses the three proxy trim families, one head RGB-D camera, joint encoders and a pelvis IMU. A run stops when the robot requests help. Each of the other orders still gets an independent attempt.

The controller uses the centered upper-hatch pinch and bounded withdrawal. The task program runs on the workstation CPU. The RTX 5090 runs MuJoCo Warp and produces the camera frames. The robot can see the printed part labels and surveyed rack markers. Nissan rack dimensions and friction are unmeasured.

## Which rack is in the test

The generated workcell matches all 140 named source and destination cell geometries in the archived inspection-D pilot scene. A previous run labeled “original D03” matched that slot but still used shorter hatch guides in D09. The successful 40.72-second trial also changed D03. This experiment restores both slots. [Geometry comparison](fixture-comparison.json)

The service waits for active team orders before starting a trial and uses one background simulation slot. It preserves all terminal outcomes in the team station. Full-length observer recordings are processed in the station's existing render queue. [Prespecified trials](protocol.json) · [Team recordings](http://100.122.29.80:8770/onboard?recordings=1)

## Head-camera coverage during release

A separate fresh S03 → D03 experiment used the same untouched rack and tested a change to the G1's hand and foot motion. The head camera confirmed the hatch trim during pickup. At 37.581 simulated seconds the robot began opening its right hand. An independent reconstruction measured the part's center 67.4 mm above the intended seated height, with no contact supporting it from the rack. It fell during release and hit the floor at 38.741 s. The system requested help. The final score recorded one drop and zero placements.

At opening, the two camera views show different things. The external hand camera shows the G1 still holding the trim. The simultaneous head image shows rack markers and dividers, with the trim and the grasp out of view. The external camera and the scorer's support/contact information were unavailable to the controller. A recent estimate of part orientation alone cannot establish that the shelf under the part is supporting it.

[Compare the two actual frames](D03-before-release.jpg) · [Watch the hand at opening](http://100.122.29.80:8770/history?run=source-footing-an-1059548187-head-rgbd-s03&camera=grip&time=37.58) · [See the original head image](http://100.122.29.80:8770/history?run=source-footing-an-1059548187-head-rgbd-s03&camera=policy-head&time=37.58)
