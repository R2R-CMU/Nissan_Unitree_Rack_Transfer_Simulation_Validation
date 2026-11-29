# Can the G1 see the back-door trim it is carrying?

The original head camera showed two different reasons for a missing load. At D07 the G1 held the trim between its thumb and middle finger. At D05 the requested trim still rested on the source shelf. The existing controller asked for help in both cases. Independent contact reconstruction locates the D07 part 34.9 mm from the hand and the D05 part 1.57 m away at their respective stops. [Contact evidence and scored runs](results.json)

## Two full rack transfers

Both cases used the original 94-tag stock rack, a randomized start matched to its archived control, the G1 head RGB-D camera, joint encoders, IMU and SONIC. The first proposed change brings the hand toward the center of the head image at the destination, makes a small wrist turn and waits for evidence of the part before trying to insert it. These two routes were chosen from previously failed transfers. [Protocol](protocol.json) · [Inspection movement](inspection_method.py.txt)

| Original route | Archived control | Fresh order with the inspection movement |
|---|---|---|
| S04 → D05 · top to top | The grip was empty at the assembly rack. Help at 50.106 s. [Hand](http://100.122.29.80:8770/history?run=stock-tags94-ba-2528961609-head-rgbd-s04&camera=grip&time=48) | Both source attempts missed. Help at 30.339 s. [Hand](http://100.122.29.80:8770/history?run=door-head-inspect-bf-2528961609-head-rgbd-s04&camera=grip&time=28) |
| S07 → D07 · middle to middle | The loaded hand reached the destination. Help at 25.799 s. [Actual head input](http://100.122.29.80:8770/history?run=stock-tags94-ba-2338871477-head-rgbd-s07&camera=policy-head&time=24) | Both source attempts missed. Help at 30.798 s. [Hand](http://100.122.29.80:8770/history?run=door-head-inspect-bf-2338871477-head-rgbd-s07&camera=grip&time=28) |

Each group recorded **0/2 unaided placements, 0/2 scored drops and 2/2 operator interventions**. Neither fresh trial reached the new inspection movement. On all four attempts the control and perception algorithms ran on the i9-14900K and the RTX 5090 ran MuJoCo Warp. New training episodes were zero for human video, teleoperation and simulation. Successful cycle time and Jetson performance remain unmeasured.

The pairs had identical initial physical state and the same geometry and part poses. The first measured divergence in GPU physics occurred at 0.04 s and 0.06 s, well before the hand reached either part. The fresh trials therefore measure total task performance but cannot isolate the benefit of a destination-only change. The independent replay reproduced every command using only the head exposures and onboard sensors. Each of the four records has eight verified full-duration videos. [D05 candidate media](door-head-inspect-bf-2528961609-head-rgbd-s04-views.json) · [D07 candidate media](door-head-inspect-bf-2338871477-head-rgbd-s07-views.json)

## Measuring the part in the camera

D07's fingers cover a corner of the part's printed code. Three painted points remain visible. We matched their colors and measured 3D positions to the triangle on the trim drawing, discarded ambiguous fits, and required two successive exposures to agree in the hand frame. On the final archived D07 frame the triangle fit to within 0.08 mm. D05 had no colored points from the part near the empty hand. This measurement assumes the proxy trim's paint pattern and known dimensions. Real Nissan parts and camera noise still need testing. [Final exposure measurements](visible-features.json) · [Detector](triangle_method.py.txt)

Across all original back-door orders in the 94- and 49-tag studies, we checked the final 1.2 simulated seconds of each carry with a head exposure. In five windows where the trim remained near the hand, the detector returned 76 poses from 81 exposures. The first exposure in each window established the reference for the two-image check. It returned zero poses from 30 exposures of the empty hand. Post-run comparisons with the simulated part measured a maximum position error of **0.771 mm** and a maximum orientation error of **0.967°** across the 76 fixes. Nearby frames from one carry are correlated. These counts characterize the optical measurement, not task success or industrial reliability. [Frame-by-frame scores](triangle-screen.json)

## The same physical grasp

We restored the D07 transfer at 24.819 s, just before arrival. Both the physical and policy branches started with the same joint positions, velocities, controls and 1,242 matching sensor-driven motor commands. Each branch restarted without the archived solver warm start. At 25.799 s the original controller still held the part when it requested help. Moving the closed hand 115 mm to the left brought the part toward the middle of the image, but the moving-hand version still timed out at 27.999 s with opposed finger contact. Adding the painted-triangle detector only after starting this motion also timed out. [Original checkpoint](checkpoint-stock-tags94-ba.json) · [Movement checkpoint](checkpoint-door-head-inspect-bf.json) · [Movement and triangle checkpoint](checkpoint-door-head-triangle-bg.json)

![Final head images from the two 94-tag reference trials](last-head-exposures.jpg)

The panels show the last original head exposures without overlays. The station saved those RGB and depth exposures. The 136-, 94- and 49-tag stock controllers used only their RGB channels during carry. [Frozen camera routing](depth-routing.json) The frozen depth-capable candidate gives the new stationary flange check the synchronized range image while retaining the original inputs to the other skills. On D07, sensor-only replay produced its first fix at 25.039 s, 34.5 mm from the hand, with 0.12 mm residual across the measured points. On D05 the empty-hand run reproduced all 2,506 original commands and requested help. [Exact sensor replay](depth-shadow.json) · [Second-test protocol](depth-protocol.json) · [Depth routing](depth_checkpoint.py)

With the existing registered depth fed to that check, the same D07 physical checkpoint produced the two-image fix at 25.039 s. The arm oriented the trim, started insertion at 29.659 s, opened the hand at 34.319 s and withdrew. The controller requested help at 41.382 s because it could not confirm the released pose. The post-run contact check counted zero floor-contact frames. This checkpoint demonstrates recovery of the held part's pose and continuation through release. Correct seating requires independent evidence. [Checkpoint timeline and original head images](checkpoint-door-triangle-depth-bi.json)

A second restore of that same D07 grasp completed the task and met the independent physical acceptance checks. At 39.481 s the part rested on D07’s support, clear of the hand, 35.05 mm and 13.25° from its target pose. Its measured speed was 4.81 mm/s. Across the two depth-enabled continuations of this same start, one was independently accepted and the other requested help. The two fresh source-to-destination orders are counted separately. [Independent physical scoring](checkpoint-scored-door-triangle-depth-bi.json)

![Actual head images at the rack, during insertion and release, and after withdrawal](scored-checkpoint.jpg)

## Why the top-row part stayed behind

When the original controller started walking away from S04, its camera had measured 157 mm of center travel. That exceeded the existing 100 mm withdrawal threshold. The camera measurement and the part drawing also showed that the rear edge was still **177 mm inside the source rack**. Independent physics put that edge 165 mm inside and recorded contact with both the pocket roof and the shelf. Opposed finger contact lasted just 4 of 965 carry samples. For S07, the measured rear edge was **7 mm clear** when carry started, within 3 mm of the physical value. Those two cases support checking clearance of the entire part before the robot turns. [Sensor replay and independent geometry](source-clearance.json)
