# A second look at the source rack

A short physical wrist motion recovered both upper-shelf parts that the G1 initially could not locate. Across the three paired orders, the G1 found one source with the original controller and all three with the experimental scan. Neither controller completed a delivery. The scan remains an isolated experiment.

| Source → destination | Original controller | Physical wrist scan available | Independent source position error | Delivery |
|---|---|---|---|---|
| S01 → D01, back-door finisher | Source unseen at 3.36 s | Wrist found the part at 3.92 s, 0.58 s after its first miss. The wrist moved 99.2 mm. | 1.20 mm, 0.40° | The robot could not verify the lift after a retry. |
| S03 → D03, upper hatch finisher | Source unseen at 3.36 s | Wrist found the part at 3.94 s, 0.58 s after its first miss. The wrist moved 99.3 mm. | 1.14 mm, 0.09° | The robot lost sight of the load after extraction. |
| S11 → D11, left upper B-pillar | Source seen, then part dropped at 28.72 s | The head camera found the part at 3.36 s. The scan never ran. | 0.54 mm, 0.53° | The robot lost sight of the load at 38.56 s. |

Each pair began with an identical robot and stock pose, identical rack and part geometry, and seed 412309. Each run used 15 loose parts, the SONIC aisle gait, torque control and MuJoCo Warp at 250 Hz on an RTX 5090. The six runs had zero physics resets. These are three selected shelf positions at one seed. The two S11 rollouts diverged later despite the matching initial state.

## How the robot looked

The ordinary source check uses the G1 head camera followed by the top-mounted right wrist RGB-D camera. If both miss, the candidate moves the wrist toward the mouth of the ordered slot, continuing to balance on its feet and check the mounted camera images. The scan can try two viewpoints over 4.5 seconds. Both measured recoveries came on the approach to the first viewpoint. The controller uses the known rack layout and camera calibration. Its detector fits the colored marks on the proxy part. Physical deployment would require the modeled wrist camera and housing, calibrated camera mounts and consistent workpiece markings.

## Evidence

[Compare the actual simulated camera exposures and detail crops](source-views.jpg). The initial wrist frames are from the candidate immediately before the fallback motion. Each preserved exposure is rendered from the same camera and physical state used by the online detector. The RGB images are 8-bit and the saved depth images use millimetres. The independent audit refits these pixels against the known mark geometry and compares the result with the corresponding free body's pose only after fitting. All three sampled robot poses fall within 0.04 ms of the optical timestamps.

[Paired results, scene and trajectory hashes, and optical measurements](comparison.json) · [Original runs](baseline) · [Experimental runs, source images and depth](active) · [Experimental controller](source_scan.py) · [GPU runner](run.py) · [Independent image check](verify_images.py).

## What supported the parts when the cameras lost them?

Both loads were still pinched in the right hand. The upper hatch was 0.934 m above the floor and the B-pillar was 0.975 m above it at their optical stops. The original GPU solver recorded zero load-bearing contact with the destination shelf, guides, floor or left hand for either part. Its final named-pad counters recorded index and middle for the hatch, and index for the B-pillar.

The thumb pressed with the surface of its final link, outside the small explicitly named thumb pad. Replaying the exact recorded positions and controls with velocity estimated from successive poses yielded loaded thumb and opposing finger contact on all 36 samples of the final 0.70 s in both trials. No other external support appeared. The reconstructed terminal thumb-link loads were 10.5 N and 30.0 N. These loads are replay estimates. The hatch shifted by at most 0.24 mm and 0.32° relative to its final in-hand pose across that window. The B-pillar shifted by up to 2.20 mm and 4.86°. This distinction matters for a physical hand: a switch limited to the marked thumb pad would have missed the supporting thumb-link contact in both cases.

[Upper-hatch contact replay](active/S03-D03/terminal-hold.json) · [B-pillar contact replay](active/S11-D11/terminal-hold.json) · [Replay method](audit_hold.py).

## Two follow-up orders

Both matched reruns advanced beyond the earlier optical stop. They used a measured in-hand offset to search the real head and wrist images during transport. A single prediction from wrist encoders was available only for a blind interval under 1.5 s with continuous opposing digit pressure. Neither run used that prediction. Both regained real image measurements. Every release required a fresh mounted-camera measurement within the position and angle limits.

| Order | What the robot actually did | Result |
|---|---|---|
| S03 → D03, upper hatch | Reached the turn at 24.32 s. The camera measured angular errors of 103.74°, 24.20°, and 24.35° through the three attempts. | The 15° limit stopped the robot at 33.20 s. The part remained above the floor. No release. |
| S11 → D11, B-pillar | Reached the turn at 28.32 s and measured 14.47° at 31.84 s. The robot started the approach to the pocket, then detected a lost grasp and requested help. | The GPU recorded the part contacting the floor at 32.64 s. No commanded release. |

Successful deliveries remained **0/2**. Searching around the measured grasp offset is worth distinguishing from traveling on encoders alone. The latter was never needed here. These isolated runs expose two downstream problems for the next design iteration: the hatch wrist turn and B-pillar retention during the final approach. Real-hardware use of the candidate's pressure check would also require calibrated sensing across the loaded digit links.

[Two follow-up runs](bridge) · [Controller used for the comparison](hold_bridge.py) · [GPU runner](run_bridge.py).
