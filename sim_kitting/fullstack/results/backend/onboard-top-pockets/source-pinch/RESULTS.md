# Upper hatch pickup and placement on the G1

[Watch the complete transfer](film/G1-S03-to-D03.mp4) or [choose among eight full-length views at the team station](http://100.122.29.80:8770/history?run=hatch-withdraw-aj-1059548187-head-rgbd-s03).

The G1 transferred a simulated upper hatch finisher from S03 to D03 with its right hand in **40.722 simulated seconds**. The independently scored run recorded a 181.2 mm lift, a settled part 19.12 mm and 0.59° from target, zero drops and zero operator interventions. The robot confirmed placement with the head camera after opening the hand. All 2,037 motor commands reproduced from 346 recorded camera exposures, encoder readings and the pelvis IMU on a copy of the robot with no workcell.

## Fresh full-route comparison

Each run started with the robot in the aisle and the part on the source shelf. The same three seed values randomized the G1 and all fifteen stock positions and orientations for the first three rows. The original-receiver comparison used the first two listed below. One physical attempt counts per row and seed, including early stops.

| Source control | Destination D03 | 1059548187 | 3031396671, held out | 1939906775 | Drops | Interventions |
| --- | --- | --- | --- | --- | ---: | ---: |
| Existing pinch and withdrawal | Modified | Load unconfirmed | **Placed, 44.824 s** | Dropped | 1/3 | 2/3 |
| Camera-centered pinch | Modified | Dropped | Tilt stop after release | Dropped | 2/3 | 3/3 |
| Camera-centered pinch and bounded withdrawal | Modified | **Placed, 40.722 s** | Load unconfirmed during carry | Dropped | 1/3 | 2/3 |
| Camera-centered pinch and bounded withdrawal | Original | Withdrawal stopped | Dropped during carry | — | 1/2 | 2/2 |

The two successful transfers occurred at different starts. Both source programs completed one of three work orders with the modified receiver. A separate browser-initiated repeat of the 40.722-second run picked up the hatch but stopped during carry at 43.183 seconds. [Replay the browser repeat](http://100.122.29.80:8770/history?run=station-be922d7575fa497e840b6dee69e994dc).

## What changed

The program applies to upper-row hatch work orders. It uses the printed serial and surveyed source-rack tags in the same head RGB-D exposure to locate the 59.4 mm pickup boss. Motor encoders give the hand pose. While the part is inside the pocket, the withdrawal command ramps to 80 mm/s with a 0.16 m/s² acceleration limit. Once the estimated trailing edge clears the shelf lip, the limit increases to 190 mm/s. Grip-aperture change or tracking error slows the arm. The routine has a six-second time limit. The control program takes no trial seed, true stock pose, contact force or scorer input.

On seed 1059548187 the centered pinch reduced the measured lateral offset at closure from 23.0 mm to 3.3 mm. In a separate comparison starting from the *same acquired grasp* at 12.260 seconds, the original withdrawal lost opposing fingers at 13.460 seconds and the part fell. Bounded withdrawal kept the thumb and fingers on the part and the camera confirmed carry at 16.460 seconds. A further restart cleared the source but stopped on body tilt during carry. These stage comparisons are excluded from the full-route counts. [Original withdrawal](r2r-hatch-held-original.json) · [Bounded withdrawal](r2r-hatch-held-changed.json) · [Further restart](repeated-held-transfer.json)

The modified receiver shortens the two guides and adds a 71 mm by 72 mm opening for the thumb. Two branches started from the successful run’s identical pre-insertion state at 28.219 seconds. With the original continuous shelf, the part lodged against the divider and guide 50.36 mm and 74.78° from target. The robot requested help. With the modified shelf, the part settled on the shelf and both shoulders 20.79 mm and 0.93° from target. The robot confirmed placement. The two fresh trials with the original geometry both stopped earlier, as recorded above. [Original receiver](matched-original-receiver.json) · [Modified receiver](matched-modified-receiver.json) · [Geometry comparison](r2r-hatch-fixture-proof.json)

## Operating conditions and contact

The successful simulation ran on an RTX 5090 and used an Intel Core i9-14900K for policy inference. The median update took 1.651 ms and the 95th percentile was 17.608 ms. It took 113.942 seconds of wall time to produce 40.722 seconds of simulated motion while the workstation was shared. The recordings play at 1×. Training episode counts were zero for human video, teleoperation and simulation. This experiment used a programmed policy, proxy part/rack geometry and printed markers. Jetson and physical-rack performance remain unmeasured.

On the successful run, the other 14 parts showed less than 0.005 mm positional change after settling. The 50 Hz contact audit found brief contact between the hatch and its neighbor’s source divider, the index finger and the source crossmember/roof, and the hand and the destination divider/shoulder. Peak reconstructed penetrations were 0.61, 2.26 and 1.97 mm respectively. These measurements do not establish hardware collision forces. [Contact audit](r2r-hatch-win-contacts.json) · [Full trial measurements](full-source-trials.json) · [Film and physics provenance](film/G1-S03-to-D03.json)
