# Detecting a lost grip during rack transfer

On the original D13 timeout, the G1 kept trying to insert the back-door trim for over 90 seconds after it fell. The candidate reads the right-hand joint encoders and requests help when both sides of a previously loaded grip close freely. Replaying the original sensor stream, it requested help at **28.559 s**, 91.442 s before the original timeout. This detected a failed transfer. It did not prevent the drop.

## What the G1 could measure

In a loaded grip, an obstructed thumb and opposing fingers stop short of the commanded angles. The monitor arms after the thumb and at least one opposing finger both show more than 0.05 rad of undertravel for 0.20 s. When both sides fall below 0.032 rad continuously for 0.40 s before the programmed release, the controller holds the arm and requests an operator. The original controller already used 0.032 rad for its grasp check. These thresholds have been tested in simulation. They will need calibration on the physical hand. A part supported on a rack can leave the hand without hitting the floor.

On the archived D13 order, the scorer recorded 30 mm of unsupported descent at 28.199 s and floor contact at 28.639 s. At the guard's decision the thumb had only 0.0069 rad of undertravel and the fingers had effectively reached their commanded closure. The requested part's serial was outside the head camera's view during insertion. Missing visual detections play no role in this decision.

![Hand encoder response from archived 94-tag trials. Each panel has its own vertical scale.](encoder-comparison.png)

[Measured finger angles](finger-encoders.csv) · [Candidate policy](onboard_grip_loss.py)

## Same observations and same physical checkpoint

- Replaying the original reduced-tag D13 order through the full candidate policy reproduced the first 1,428 motor outputs and control decisions exactly. The first change was the request for help. Replaying the successful reduced-tag D08 order preserved all 1,889 outputs and its successful finish. [Sensor replay](counterfactual-replay.json)
- Both physical continuations resumed at 27.879 s, from identical joint positions, velocities and applied controls after 1,395 identical controller updates. Both lost opposed finger contact at 28.059 s. The candidate stopped at 28.559 s. The original controller continued inserting through the end of the comparison at 30.179 s, including floor contact at 28.639 s. The solver warm start was unavailable for both continuations. [Original controller](restored-stock-tags94-ba.json) · [Candidate](restored-grip-loss-bf.json)

## Fresh full-source trials

Both candidate runs used the same drawn starts, original rack and workpieces, all 94 printed tags, G1 head camera, joint encoders, IMU and pretrained SONIC gait. The contact model is identical across branches. An independent reader checked the post-run contacts. [Model and tag checks](physical-parity.json) · [Per-run measurements](matched-scores.json)

| Order | Original 94-tag run | Fresh candidate run |
| --- | --- | --- |
| S10 → D13, back-door trim | Part fell during insertion. Timed out at 120.001 s. | Part fell **after the programmed release**, during withdrawal at 32.579 s. The existing placement check requested help at 38.441 s. [Head](http://100.122.29.80:8770/history?run=grip-loss-bf-2826597556-head-rgbd-s10&camera=policy-head&time=29) · [Hand](http://100.122.29.80:8770/history?run=grip-loss-bf-2826597556-head-rgbd-s10&camera=grip&time=29) |
| S08 → D08, B-pillar trim | Placed without help in 37.761 s. | Part slipped while carrying. Unsupported descent reached 30 mm at 22.859 s. The guard requested help at 23.259 s. The right hand had no contact at that point. [Head](http://100.122.29.80:8770/history?run=grip-loss-bf-2081721030-head-rgbd-s08&camera=policy-head&time=20) · [Hand](http://100.122.29.80:8770/history?run=grip-loss-bf-2081721030-head-rgbd-s08&camera=grip&time=20) |

The fresh candidate recorded **0/2 unaided placements, 2/2 drops and 2/2 operator interventions**, so it has no successful cycle time in this test. The original runs recorded 1/2 placements, 1/2 drops and 1/2 interventions. Both used zero new human-video, teleoperation or simulation training episodes. Policy inference ran on the i9-14900K, with Warp physics and rendering on the RTX 5090. Candidate policy update times were 9.56 ms and 9.12 ms at the 95th percentile. Jetson performance is unmeasured.

Even with identical initial physical state and initial motor commands, the first physics steps differed slightly across fresh runs. The two fresh outcomes cannot isolate a causal effect on placement reliability. On D13, the guard never fired in the fresh run. The comparable timing benefit comes from the controlled checkpoint and sensor replay above.

## Other orders

Running the hand monitor offline on all 30 original motor buses produced 12 alerts. All 12 orders ultimately needed help. None of the three successful carries triggered. Nine of the twelve scored drops triggered an alert. The other three alerts occurred with a part supported in or around the source shelf. An independent contact check found no right-hand contact for any of the 12 parts at the alert frame. This monitor detects an unloaded hand before release. A separate placement check remains essential when a part slips during or after release. [All 30 sensor screens](archived-screen.json) · [Contacts at every alert](trigger-contacts.json)

Both fresh runs saved all eight camera views. The station sent the correct movie bytes on each route, and the verification decoded a frame near the end of every movie. The independent sensor replays matched 1,923 motor commands on D13 and 1,164 on D08 with zero difference. [D13 playback checks](grip-loss-bf-2826597556-head-rgbd-s10-playback.json) · [D08 playback checks](grip-loss-bf-2081721030-head-rgbd-s08-playback.json)
