# Scorecard — Nov 29–30 reach, gaze, receiving-insert and top-row work

Written 2026-11-30 00:30 EST. Every number is from real MuJoCo Warp physics runs listed in `results.json` /
`results-table.md` of the named study. Nothing here is a Nissan acceptance result. Nissan supplied KPI categories
but no numeric targets in the handoff, so no pass/fail is stated.

## What was tested

| Item | Value |
|---|---|
| Robot | Unitree G1 (29 DoF + Dex3 hands), right hand only; joint PD at 250 Hz on GPU, controller at 50 Hz |
| Physics | MuJoCo Warp 4.0.1 / Warp 1.19.0, RTX 5090, 1 world, 4 ms step, no resets, no mocap/weld, no applied external forces |
| Sensors consumed by the controller | 1 head RGB camera (640×360, 42° vertical FOV, ≤30 Hz, torso-fixed, pitched ~47° down); joint encoders (position, velocity); pelvis gyro and accelerometer. No depth, no wrist camera, no force/tactile. |
| Sensor idealizations | No encoder/IMU noise; camera latency modelled as zero; rendered images |
| Fiducials | 49 AprilTag 36h11 signs (22 per rack, 4 floor, 1 wall). Unchanged in all arms: no tag-count minimization was attempted in this work. |
| Part instrumentation | Proxy parts 85–99 g with 4 painted dots, 3 raised datum posts with coloured spheres, 2 badge marks, printed serial labels |
| Locomotion actually executed | Unitree RL walker (LSTM, `walk_weights.npz`) every tick; SONIC planner/encoder/decoder (ONNX, CPU) blended in only mid-carry (262 tracker calls in a typical full cycle) |
| Navigation actually executed | A* over a hand-built rack map + P-controller twist, AprilTag PnP fixes fused with IMU/foot odometry. Not Nav2, not RTAB-Map. |
| Manipulation | Scripted phase machine ("code as policy"); new in the candidate: waist + arm local IK, torso gaze servo, lower top-row entry |
| Training episodes | 0 human video, 0 teleoperation, 0 simulation episodes for this work; pretrained walker and SONIC checkpoints used as supplied |
| Inference compute | Controller on the workstation CPU (i9-14900K): policy update median 2.0 ms, p95 12.3 ms in one candidate run. Jetson: not measured. |
| Machine load | Shared with ~16–30 unrelated teammate GPU jobs throughout (GPU 95–96 %); wall-clock figures are contaminated. Simulated time is primary. |

## Single transfers, all 15 cells, 2 fresh seeds per cell (`nov29-stacked-holdout`, final)

Control = original system `stock-noparttag-bb` (pilot rack: receiving inserts in D07–D09 only).
Candidate = `stock-placegaze-bz` (waist + arm reach, held-load/placement gaze, lower top-row entry) **and** receiving
inserts in all 15 pockets. Not a single-factor comparison.

| KPI (per attempted part, n = 30 per arm) | Control | Candidate |
|---|---|---|
| Quality — drops (floor contact or ≥30 mm unsupported fall) | 11/30 (95 % CI 0.20–0.56) | 14/30 (0.28–0.66) |
| Performance — physically seated | 1/30 (0.001–0.17) | 5/30 (0.06–0.35) |
| Performance — verified unaided placements | 1/30 | 5/30 |
| Seated but robot asked for help | 0 | 0 |
| Interventions (robot help requests) | 29/30 | 25/30 |
| Help requested while the part was still securely held | 9 | 6 |
| Part lost at / never left the source rack | 6 | 1 |
| Cycle time of unaided placements, simulated s | 40.0 (n = 1) | median 36.3, range 33.5–41.2 (n = 5) |
| Throughput incl. failed attempts, unaided parts per simulated hour | 3.4 | 12.6 |
| Real-time factor under shared load | 0.65 | 0.59 |
| Sensor replay bit-exact (commands reproduced from recorded sensors) | 30/30 | 30/30 |

By family (seated/attempted): B-pillar 1/10 → 4/10; back door 0/10 → 1/10; hatch 0/10 → 0/10.
By destination row: top 0/10 → 0/10; middle 1/10 → 3/10; bottom 0/10 → 2/10.

With n = 30 per arm, 5 vs 1 seated is not a statistically reliable difference (two-sided Fisher exact p ≈ 0.19), and
drops did not improve. The candidate is not a reliability result.

## Reach solver alone (`nov29-whole-body-reach`, final, one factor)

| n = 30 per arm | `stock-noparttag-bb` | `stock-wbreach-bt` |
|---|---|---|
| Seated | 3/30 | 5/30 |
| Unaided | 3/30 | 4/30 |
| Drops | 15/30 | 10/30 |
| Left at source rack | 8 | 0 |
| Still held at help request | 5 | 10 |

## Continuous 15-part orders (`nov29-stacked-shipments`, final, 3 orders per arm)

No order in either arm got past its second part. Each arm: 4 parts attempted of 45 requested, 2 seated, 1 unaided,
1 drop, 41 unattempted. Completed 15-part orders: 0/3 and 0/3.

## Station

- Baseline through the real UI before any change (recipe "Full rack · three part families", S08): placed unaided,
  39.48 simulated s, 47.4 s wall, 8 s setup, live stream 15.5 fps to two simultaneous viewers (one 6.3 s stall at
  start), seven-view film rendered in 68 s.
- After registering the experimental recipe and restarting the service (user-approved, station idle): S08 placed
  unaided, 34.26 simulated s, 45.9 s wall, audit "Verified", seven-view film rendered in 58 s.
- Operator page shows live spectator frames during a run and recorded films afterwards; the controller's own camera is
  labelled separately from rendered replays.

## Root causes established, with evidence

1. Arm-only IK was asked for unreachable hand poses on top and bottom shelves (20–300 mm short with joints at limits)
   and answered with multi-radian single-tick jumps. Waist + arm local IK removed source-rack losses.
2. A joint-rate limiter on its own is harmful (0/8 seated, 5 drops; stopped for cause).
3. Held parts were cropped at the image corner during load checks; a torso gaze servo fixed this in pilots, and must be
   held through the joint-space wrist turn.
4. The pilot rack can hold the scored seated pose in only 7 of 15 destination pockets (scorer-side settle test);
   with inserts in every pocket it is 15 of 15.
5. Top-row insertion was commanded 80 mm above the place height, beyond reach; lower entry produced the first top-row
   seated placements in pilots (not reproduced in the 10 top-row holdout runs).

## Open problems (measured, unresolved)

- **Hatch (0/10):** grip is rigid and orientation good, but the hand lands 15–20 mm off laterally (roughly half
  localization bias, half arm tracking error); the part rides the V-receiver wall, cannot be lowered, and is dragged
  out on withdrawal. An encoder-based hand trim did not help in its first three pilots.
- **Back door (1/10):** the part pivots 35–45° inside the two-finger pinch after the wrist turn while the controller
  propagates its earlier camera measurement by encoders. A stiffer pinch gave 1 unaided placement in 4 pilots.
- **Top row (0/10):** the torso-fixed head camera cannot see a top-row pocket even at the waist pitch limit, so release
  cannot be confirmed; an added sensor (wrist or rack-mounted camera) is the likely requirement.
- **Continuous orders:** any help request ends the order; per-transfer reliability is far below what 15 consecutive
  transfers need.
- **Not attempted:** sensor/tag minimization, perturbation studies, 2 kg payload, Jetson timing, seven-view films for
  research runs, operator/developer UI changes.
