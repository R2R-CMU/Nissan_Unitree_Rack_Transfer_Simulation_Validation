# Where should the 13 rack signs go?

With d08 layout, the robot delivered 0 of 6 parts unaided. With rack-wide layout, it delivered 0 of 6.

Each layout uses seven signs on the source rack and six on the destination. A selection algorithm used the original head recordings from nine source cells. The six source cells evaluated here were held out of that selection. Historical trial outcomes were already available.

| Setup | Placed unaided | Physically seated | Dropped | Needed help | Successful cycle, median | Time to failure, median | Unaided parts/min |
|---|---:|---:|---:|---:|---:|---:|---:|
| D08 layout | 0/6 | 0/6 | 2/6 | 6/6 | — | 31.74 s | 0.000 |
| Rack-wide layout | 0/6 | 0/6 | 3/6 | 6/6 | — | 39.60 s | 0.000 |

Throughput includes the entire simulated time of every failed attempt. Operator recovery time between orders remains unmeasured. Each order started with 15 physical parts and requested one transfer.

| Subset | D08 layout, placed | Rack-wide layout, placed |
|---|---:|---:|
| Back-door trim | 0/2 | 0/2 |
| B-pillar trim | 0/2 | 0/2 |
| Upper hatch trim | 0/2 | 0/2 |
| Top row | 0/1 | 0/1 |
| Middle row | 0/2 | 0/2 |
| Bottom row | 0/3 | 0/3 |

## How far the orders got

| Setup | Started carrying | Started insertion | Physically seated | Confirmed and finished unaided |
|---|---:|---:|---:|---:|
| D08 layout | 4/6 | 2/6 | 0/6 | 0/6 |
| Rack-wide layout | 5/6 | 4/6 | 0/6 | 0/6 |

## What the camera could see

We decoded the original, unchanged head recordings. The counts below ask whether any sign kept by each layout was visible. The physical transfer results above come from separately executed trials.

| Frames | D08 layout, with a sign / all | Rack-wide layout, with a sign / all | Frames showing any of the 44 available rack signs |
|---|---:|---:|---:|
| Design | 1803/2371 (76.0%) | 1881/2371 (79.3%) | 1943 |
| Heldout | 953/1323 (72.0%) | 1045/1323 (79.0%) | 1170 |

## Recordings

Select a result to open the original head camera. All eight views cover the same trajectory through placement or the stop.

| Transfer | Part | Seed | D08 layout | Rack-wide layout |
|---|---|---:|---|---|
| S01 → D01 | Back-door trim | 351510092 | [Could not confirm lift · 12.3 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-351510092-head-rgb-s01&camera=policy-head) | [Lost rack position; dropped · 74.6 s](http://100.122.29.80:8770/history?run=stock-rackwide13-br-351510092-head-rgb-s01&camera=policy-head) |
| S05 → D06 | B-pillar trim | 745151753 | [Could not confirm placement; dropped · 43.7 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-745151753-head-rgb-s05&camera=policy-head) | [Could not confirm placement · 40.0 s](http://100.122.29.80:8770/history?run=stock-rackwide13-br-745151753-head-rgb-s05&camera=policy-head) |
| S06 → D10 | Upper hatch trim | 4097399136 | [Could not confirm part orientation · 33.6 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-4097399136-head-rgb-s06&camera=policy-head) | [Could not confirm part orientation · 34.0 s](http://100.122.29.80:8770/history?run=stock-rackwide13-br-4097399136-head-rgb-s06&camera=policy-head) |
| S12 → D12 | Upper hatch trim | 1455550702 | [Lost sight of the load · 29.9 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-1455550702-head-rgb-s12&camera=policy-head) | [Sensor execution timeout; dropped · 120.0 s](http://100.122.29.80:8770/history?run=stock-rackwide13-br-1455550702-head-rgb-s12&camera=policy-head) |
| S10 → D13 | Back-door trim | 2826597556 | [Could not confirm placement; dropped · 39.2 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2826597556-head-rgb-s10&camera=policy-head) | [Could not confirm placement; dropped · 39.2 s](http://100.122.29.80:8770/history?run=stock-rackwide13-br-2826597556-head-rgb-s10&camera=policy-head) |
| S14 → D14 | B-pillar trim | 3964273196 | [Source observation missing · 4.4 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-3964273196-head-rgb-s14&camera=policy-head) | [Lost sight of the load · 19.0 s](http://100.122.29.80:8770/history?run=stock-rackwide13-br-3964273196-head-rgb-s14&camera=policy-head) |

## Starting poses

| Item | Sampled yaw | Distance from nominal starting position |
|---|---:|---:|
| Robot | -10.5° to +9.9° | 25.6–78.0 mm |
| Requested part | -5.9° to +10.2° | 6.6–11.9 mm |

## Equipment and scope

The fixed signs were AprilTag 36h11 markers. One G1 head color camera supplied vision. The controller also received calibration, its work order, joint encoder readings and IMU data. The part fixtures retain three small raised colored markers, four dots and painted edges. The robot used no wrist camera, depth stream or part-mounted AprilTags. All paired runs started with identical physical states. Replaying the recorded sensors reproduced all motor commands exactly.

The code policy and SONIC ran with zero new human-video, teleoperation or simulation training episodes. The Intel i9-14900K ran policy inference and vision. The RTX 5090 ran MuJoCo Warp physics and rendered the camera views. Jetson performance remains unmeasured.

The rack and part dimensions are proxies. One start per cell measures the behavior on this test block. Nissan has yet to provide numeric acceptance targets. These results do not establish a minimum production sensor count or readiness to run on a physical robot.

[Open the comparison on the team station](http://100.122.29.80:8770/onboard?test=tag-placement#rack-tests)

### Simulator timing

The real-time factor is simulated seconds divided by active wall-clock seconds. Rendering archived replays and waiting in the work queue are outside this interval. Concurrent station work can affect these timings.

| Setup | Simulated time | Active wall time | Real-time factor |
|---|---:|---:|---:|
| D08 layout | 163.1 s | 124.7 s | 1.31× |
| Rack-wide layout | 326.8 s | 267.6 s | 1.22× |
