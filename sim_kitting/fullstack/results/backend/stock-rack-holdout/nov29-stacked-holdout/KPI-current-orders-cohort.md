# Nissan KPI categories — current orders cohort (`stock-opentop-fi`), as of 2026-12-02 17:43 EST

Simulation only. Proxy parts (about 85–99 g) and proxy rack geometry; idealized sensors; no Nissan thresholds have
been supplied, so no figure here is a pass or fail. Layout: one family per destination row (back doors top, hatches
middle, pillars bottom) on a 250 mm open-top rack — a proxy choice pending Nissan's layout. Sensors used by the
controller: head RGB-D camera, right-wrist RGB-D camera, joint encoders, IMU; 49 AprilTag 36h11 signs; painted
marks on the parts. No simulator ground truth in the controller; every run's commands replay exactly from its
recorded sensors (16 of 16).

**Evidence:** two preregistered sets of eight continuous 15-part orders on fresh seeds
(`dec02-orders-row-families`, row-per-family arm; `dec02-orders-sidestep`, control arm): 16 orders, 240 parts
ordered, no reset of robot, parts or inventory within an order.

| KPI | Figure | Basis |
|---|---|---|
| **Performance — verified unaided placements** | 101 of 225 attempted (44.9 %; 95 % interval 39–51 %); 101 of 240 ordered (42.1 %) | part seated in its assigned pocket, confirmed by the robot's own camera check, no help request |
| Physically seated but help requested | 10 of 225 (4.4 %) | seated per the scorer, not confirmed by the robot |
| **Performance — interventions (robot help requests)** | 122 of 225 attempted (54.2 %; 48–61 %) | one per part the robot could not complete or confirm |
| **Quality — drops** | 60 of 225 attempted (26.7 %; 21–33 %) | part touched the floor or fell 30 mm or more unsupported (scorer, ground truth) |
| Parts not attempted | 15 of 240 | orders that ended early |
| **Order completion** | 14 of 16 orders attempted all 15 parts; 0 of 16 placed all 15 unaided; unaided per order 1–11, median 6.5 | |
| How orders ended early | 1 robot tilted over, 1 lost its bearings | |
| **Cycle time (simulated)** | unaided placements: median 47.8 s, range 34.6–68.9 s, 90th percentile 55.7 s (n = 101) | start of the part's order to confirmed placement |
| **Throughput (simulated)** | 30.6 unaided parts per simulated hour, failures and give-ups included; a full order takes a median 767 s | 11,867 s simulated in total |
| **Wall-clock** | a full order takes a median 1,125 s of wall time on the RTX 5090 while sharing the GPU with another user's jobs; real-time factor median 0.68 (0.62–1.36); physics 1.20 s and controller 0.12 s of wall time per simulated second | not a measure of on-robot compute |
| **Inference compute** | RTX 5090 workstation host only. No Jetson or on-robot measurement exists; none is claimed. | |
| **Training episodes** | human video 0, teleoperation 0, simulation 0 for the manipulation and task logic (code-as-policy); locomotion uses Unitree's pretrained legs-only walking policy, not trained in this project | |

By family (attempted / seated / unaided / drops): pillar 76 / 43 / 43 / 23; hatch 75 / 40 / 39 / 24; back door
74 / 28 / 19 / 13.

**Not covered:** payloads near 2 kg, perturbations, sensor noise models, reduced sensor or sign sets, mixed
destination layouts on this rack (a registered comparison found them worse: 33 of 120 unaided), real part
geometry, on-robot timing.

## Update 2026-12-03 13:03 EST — two orders cohorts side by side

`stock-posture3-gh` is the current orders cohort (adopted 2026-12-03: both pick-side mechanisms confirmed, no placement gain shown). `stock-opentop-fi` is the previous one. Registered orders only, fresh seeds, every sensor replay exact.

| | Previous (`stock-opentop-fi`) | Current (`stock-posture3-gh`) |
|---|---|---|
| Registered 15-part orders | 32 | 8 |
| Parts attempted | 436 | 120 |
| Placed unaided | 207 (47.5%; 95% interval 43–52%) | 61 (50.8%; 95% interval 42–60%) |
| Robot help requests | 229 | 59 |
| Drops | 118 (27.1%) | 29 (24.2%) |
| Seated but help requested | 15 | 2 |
| Orders that attempted all 15 parts | 27 of 32 | 8 of 8 |
| Orders with all 15 unaided | 0 of 32 | 0 of 8 |
| Unaided per order: range, median | 1–11, 7.0 | 4–10, 8.0 |
| Unaided cycle time, median (simulated) | 46.9 s | 45.6 s |
| Unaided parts per simulated hour | 32.6 | 36.1 |
| Wall time per order, median | 1205 s | 1387 s |
| Unaided / attempted: lh_upper_b_pillar | 92 / 147 | 28 / 40 |
| Unaided / attempted: upper_hatch_finisher | 67 / 146 | 20 / 40 |
| Unaided / attempted: back_door_finisher | 48 / 143 | 13 / 40 |

The current cohort has one registered set of eight orders; its interval is wide and its totals include a set in which the previous cohort lost two orders early. On positions both attempted in that set the two are level (52 against 49 of 101).

## Update 2026-12-03 17:30 EST — orders that end early (walk-offs)
Six orders have ended early because the robot left its working area while its position estimate was correct: 4 of 32
with `stock-opentop-fi`, 0 of 16 with `stock-posture3-gh`, and 2 of 8 with `stock-shelfsigns2-gk` (the adopted code
plus six destination signs). Whether the signs played a part is not settled (0/16 v 2/8, p about 0.1). GPU physics is
not bit-reproducible, so the same seed does not replay a walk-off (`nov29-top-row-entry/mechanism/failure-map/README.md`).
