# Nissan simulation scorecard

The team tested a free-standing G1 with the right Dex3 on two 15-cell carts. Each attempted transfer uses contact physics, mapped travel, camera docking and local manipulation code. A placement counts only if the part is released, supported in the assigned pocket, within the project pose limits, and still there at the end of the run.

[Live scorecard](http://100.122.29.80:8770/whole-body?panel=kpis#developer) · [Trial-by-trial measurements](results/nissan-kpis.json) · [Nissan meeting notes](https://app.notion.com/p/Biweekly-Update-24-Nov-2026-421873e38c6e8002a6b0f2d007c8ebb9)

## Starting-pose test

Each trim was tested in its middle-row cell with two robot starts crossed with two stock poses. Robot offsets were ±35 mm forward, ±45 mm sideways and ±8° in yaw. Part offsets were ±8 mm forward, ±12 mm sideways and ±12° in yaw. Control code and tooling were frozen for each family. These are selected stress cases on approximate geometry. A separate test below covers all three rack heights. The full orientation range and factory tolerances remain unverified.

| Part | Accepted / attempted | Dropped | Needed an operator | Median successful cycle |
|---|---:|---:|---:|---:|
| B-pillar trim | 3 / 4 | 1 | 1 | 36.4 s |
| Upper hatch finisher | 1 / 4 | 1 | 3 | 37.84 s |
| Back-door finisher | 0 / 4 | 2 | 4 | — |
| All three | 4 / 12 | 4 | 8 | 36.42 s |

Quality counts a floor strike or at least 30 mm of unsupported descent after grasp. The audit samples the trajectory at 50 Hz and can miss shorter slips. A transfer that stops or fails its final placement check needs operator action. Replaying a saved trial does not count as a second trial.

## Cycle time and repeatability

Completed transfers had a median cycle of 36.42 s. Including time spent on failed attempts, the test used 93.93 simulated seconds per accepted part. Operator recovery and rework time are unknown.

The robot touched the rack during 4 of the 4 accepted varied-start placements. A seated part alone does not establish allowable contact force or absence of cosmetic damage.

- B-pillar · six stock positions. 5 of 6 attempted transfers passed, 0 dropped and 1 needed help. Elapsed simulation time was 216.84 s.
- Continuous three-part order. 2 of 3 attempted transfers passed, 1 dropped and 1 needed help. Elapsed simulation time was 113.46 s.
- Back-door prototype · S07 to D07. 1 of 3 attempted transfers passed, 0 dropped and 2 needed help. Elapsed simulation time was 124.4 s.
- Fixed thumb cover · continuous order. 1 of 2 attempted transfers passed, 0 dropped and 1 needed help. Elapsed simulation time was 80.26 s. The last requested part never started.
- Fixed cover with wrist retry · continuous order. 0 of 1 attempted transfers passed, 1 dropped and 1 needed help. Elapsed simulation time was 33.2 s. The last 2 requested parts never started.
- Finger clearance · varied B-pillar starts. 2 of 4 attempted transfers passed, 0 dropped and 2 needed help. Elapsed simulation time was 143.7 s.
- All 15 lanes · independent starts. 0 of 15 attempted transfers passed, 7 dropped and 15 needed help. Elapsed simulation time was 276.6 s.

## Coverage of the two racks

Each lane started independently with five loose parts of each family. In this test the hand controller had to locate each part in images and depth from the mounted head and wrist cameras. The middle-row pose study used simulated optical rays and depth. The 15 lanes used the cart and inserts from live mixed-order mode. Starting each lane separately let us inspect every cell. The uninterrupted shipment tests kept the robot, racks and parts in the same physical state between picks.

| Supplier → assembly | Part | Result | Stop |
|---|---|---|---|
| S01 → D01 | Back-door finisher | Failed | source observation missing |
| S02 → D02 | B-pillar trim | Failed | source observation missing |
| S03 → D03 | Upper hatch finisher | Failed | source observation missing |
| S04 → D05 | Back-door finisher | Failed | source observation missing |
| S05 → D06 | B-pillar trim | Failed | source observation missing |
| S06 → D10 | Upper hatch finisher | Failed | hatch seating not verified |
| S07 → D07 | Back-door finisher | Failed | dropped |
| S08 → D08 | B-pillar trim | Failed | dropped |
| S09 → D09 | Upper hatch finisher | Failed | hatch seating not verified |
| S10 → D13 | Back-door finisher | Failed | dropped |
| S11 → D11 | B-pillar trim | Failed | dropped |
| S12 → D12 | Upper hatch finisher | Failed | load lost |
| S13 → D04 | Back-door finisher | Failed | no pinch |
| S14 → D14 | B-pillar trim | Failed | no pinch |
| S15 → D15 | Upper hatch finisher | Failed | dropped |

The experimental finger-clearance controller placed 2 of four varied-start B-pillars and dropped 0. The original placed three of four and dropped one. The experimental controller is available for evaluation.

B-pillar timing was tested with identical initial stock seeds and two controllers. The experimental controller advances on measured wrist arrival. All times are simulated seconds.

| Seed | Original timing | Measured arrival |
|---|---|---|
| 51 | 33.22 s, failed | 32.98 s, failed |
| 52 | 35.28 s, placed | 38.44 s, placed |
| 53 | 35.72 s, placed | 35.84 s, placed |

Both controllers finished two of three trials. Waiting for measured wrist arrival increased the cycle time in both matched completions. The original timing remains in the station.

## Training and inference

These fixed-code evaluation trials used zero new teleoperation, human-video or simulation training episodes. The gait networks use pretrained weights. Controller development and fixture tuning required separate simulation experiments. The trials do not validate learning new pick-and-place programs from human video.

SONIC runs on the workstation’s Intel Core i9-14900K through ONNX Runtime. The Unitree docking gait uses NumPy on the same CPU. The RTX 5090 runs MuJoCo Warp and rendering. No Jetson Orin timing or minimum hardware requirement has been established. [Measured network latencies and hardware load](results/backend/inference-kpis.json)

## Factory acceptance

Nissan proposed five measures and has yet to supply numeric acceptance thresholds in the material available to us. Comparisons with factory performance also need measured rack and part dimensions, mass and friction, and timed operator cycles. The tested workcell uses proxy fixtures. No physical trial or factory acceptance is claimed. [Full-shipment outcomes](RESULTS.md)


[Engineering film with individual trial labels](../media/engineering-review.mp4) · [Seeded pose experiment](pose_trials.py) · [Mounted-camera rack test](shelf_trials.py) · [Live speed measurements on the RTX 5090](results/backend/live-scheduling/README.md)

[Mounted-camera recovery tests on the outer shelves](results/backend/source-reacquisition/README.md)

## Live operator test

An operator started the B-pillar transfer from S08 to D08 with a second browser watching the head camera. The order took 35.88 simulated seconds and 41.13 seconds of active wall time. The independent final-frame check accepted 1 placement. [Browser measurements](results/compact-ui/capacity-station-s08/browser-check.json) · [Final pose and hand separation](results/compact-ui/capacity-station-s08/verified-poses.json)
