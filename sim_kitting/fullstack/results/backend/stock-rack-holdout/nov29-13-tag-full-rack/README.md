# Can the G1 service the full rack with 13 signs?

With 49 fixed signs, the robot delivered 1 of 15 parts unaided. With 13 rack signs, it delivered 0 of 15.

The 49-sign setup uses 22 signs per rack, four on the floor and one on the wall. The 13-sign setup keeps seven at the source and six at the destination. Those positions were chosen on two earlier trips to the middle B-pillar slot. This test uses the original 15-cell seed block, including the doors and hatches.

| Setup | Placed unaided | Physically seated | Dropped | Needed help | Successful cycle, median | Time to failure, median | Unaided parts/min |
|---|---:|---:|---:|---:|---:|---:|---:|
| 49 fixed signs | 1/15 | 1/15 | 8/15 | 14/15 | 40.88 s | 30.46 s | 0.128 |
| 13 rack signs | 0/15 | 0/15 | 7/15 | 15/15 | — | 29.86 s | 0.000 |

Throughput includes the entire simulated time of every failed attempt. Operator recovery time between orders remains unmeasured. Each order started with 15 physical parts and requested one transfer.

| Subset | 49 fixed signs, placed | 13 rack signs, placed |
|---|---:|---:|
| Back-door trim | 0/5 | 0/5 |
| B-pillar trim | 1/5 | 0/5 |
| Upper hatch trim | 0/5 | 0/5 |
| Top row | 0/5 | 0/5 |
| Middle row | 1/5 | 0/5 |
| Bottom row | 0/5 | 0/5 |

## How far the orders got

| Setup | Started carrying | Started insertion | Physically seated | Confirmed and finished unaided |
|---|---:|---:|---:|---:|
| 49 fixed signs | 9/15 | 5/15 | 1/15 | 1/15 |
| 13 rack signs | 8/15 | 5/15 | 0/15 | 0/15 |

![Outcomes by destination shelf and sign layout](rack-outcomes.png)

## Was the part still in the hand?

For stops caused by an unconfirmed lift or a lost view of the load, we reconstructed contacts during the last 0.30 seconds after the run. A verified pinch required thumb and opposing finger contact, no outside support and less than 8 mm of motion relative to the hand.

| Setup | Stops checked | Held clear of surroundings | Touching source | Touching floor | Other |
|---|---:|---:|---:|---:|---:|
| 49 signs + depth | 5 | 1 | 3 | 1 | 0 |
| 49 signs · color only | 7 | 0 | 3 | 4 | 0 |
| 13 signs · color only | 5 | 1 | 1 | 3 | 0 |

[Per-run contact evidence and definitions](load-at-stop.json)

## Recordings

Select a result to open the original head camera. All eight views cover the same trajectory through placement or the stop.

| Transfer | Part | Seed | 49 fixed signs | 13 rack signs |
|---|---|---:|---|---|
| S01 → D01 | Back-door trim | 351510092 | [Could not confirm lift · 12.2 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-351510092-head-rgb-s01&camera=policy-head) | [Could not confirm lift · 12.3 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-351510092-head-rgb-s01&camera=policy-head) |
| S02 → D02 | B-pillar trim | 3039155846 | [Lost sight of the load; dropped · 63.3 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-3039155846-head-rgb-s02&camera=policy-head) | [Lost rack position · 40.7 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-3039155846-head-rgb-s02&camera=policy-head) |
| S03 → D03 | Upper hatch trim | 4195496235 | [Lost sight of the load; dropped · 18.3 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4195496235-head-rgb-s03&camera=policy-head) | [Lost sight of the load; dropped · 18.4 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-4195496235-head-rgb-s03&camera=policy-head) |
| S13 → D04 | Back-door trim | 4086911384 | [Could not confirm lift · 12.4 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4086911384-head-rgb-s13&camera=policy-head) | [Could not close on the part · 24.0 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-4086911384-head-rgb-s13&camera=policy-head) |
| S04 → D05 | Back-door trim | 2528961609 | [Lost rack position; dropped · 48.2 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2528961609-head-rgb-s04&camera=policy-head) | [Lost sight of the load; dropped · 18.5 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2528961609-head-rgb-s04&camera=policy-head) |
| S05 → D06 | B-pillar trim | 745151753 | [Robot tilted; dropped · 41.1 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-745151753-head-rgb-s05&camera=policy-head) | [Could not confirm placement; dropped · 43.7 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-745151753-head-rgb-s05&camera=policy-head) |
| S07 → D07 | Back-door trim | 2338871477 | [Robot tilted · 22.0 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2338871477-head-rgb-s07&camera=policy-head) | [Could not confirm placement; dropped · 47.0 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2338871477-head-rgb-s07&camera=policy-head) |
| S08 → D08 | B-pillar trim | 2081721030 | [Placed · 40.9 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2081721030-head-rgb-s08&camera=policy-head) | [Could not confirm placement; dropped · 46.5 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2081721030-head-rgb-s08&camera=policy-head) |
| S09 → D09 | Upper hatch trim | 2427138255 | [Could not confirm placement; dropped · 36.3 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2427138255-head-rgb-s09&camera=policy-head) | [Could not confirm placement · 36.4 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2427138255-head-rgb-s09&camera=policy-head) |
| S06 → D10 | Upper hatch trim | 4097399136 | [Could not confirm part orientation · 36.0 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4097399136-head-rgb-s06&camera=policy-head) | [Could not confirm part orientation · 33.6 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-4097399136-head-rgb-s06&camera=policy-head) |
| S11 → D11 | B-pillar trim | 2692072022 | [Lost sight of the load; dropped · 32.9 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2692072022-head-rgb-s11&camera=policy-head) | [Could not close on the part · 26.2 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2692072022-head-rgb-s11&camera=policy-head) |
| S12 → D12 | Upper hatch trim | 1455550702 | [Lost sight of the load; dropped · 19.3 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-1455550702-head-rgb-s12&camera=policy-head) | [Lost sight of the load · 29.9 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-1455550702-head-rgb-s12&camera=policy-head) |
| S10 → D13 | Back-door trim | 2826597556 | [Could not confirm placement; dropped · 38.4 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2826597556-head-rgb-s10&camera=policy-head) | [Could not confirm placement; dropped · 39.2 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2826597556-head-rgb-s10&camera=policy-head) |
| S14 → D14 | B-pillar trim | 3964273196 | [Lost sight of the load · 18.5 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-3964273196-head-rgb-s14&camera=policy-head) | [Source observation missing · 4.4 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-3964273196-head-rgb-s14&camera=policy-head) |
| S15 → D15 | Upper hatch trim | 748496053 | [Could not close on the part · 28.0 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-748496053-head-rgb-s15&camera=policy-head) | [Lost sight of the load; dropped · 19.1 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-748496053-head-rgb-s15&camera=policy-head) |

## Starting poses

| Item | Sampled yaw | Distance from nominal starting position |
|---|---:|---:|
| Robot | -11.9° to +11.6° | 23.0–79.9 mm |
| Requested part | -11.8° to +10.2° | 3.9–12.3 mm |

## Could finger encoders have caught a lost part?

We replayed a potential warning from the three existing finger encoders on 12 other starting poses. It flags 0.25 seconds of low finger deflection. We used simulated contacts after each run to check whether the hand was actually empty. The warning did not control the robot.

| Setup | Reached withdrawal | Observed empty hands | Empty hands the warning detected | First warnings with opposing finger contact throughout |
|---|---:|---:|---:|---:|
| 49 fixed signs | 9/12 | 0 | 0 | 1 |
| 13 rack signs | 8/12 | 2 | 2 | 0 |

[Per-run encoder and contact evidence](finger-observer-holdout.json)

## Equipment and scope

The fixed signs were AprilTag 36h11 markers. One G1 head color camera supplied vision. The controller also received calibration, its work order, joint encoder readings and IMU data. The part fixtures retain three small raised colored markers, four dots and painted edges. The robot used no wrist camera, depth stream or part-mounted AprilTags. All paired runs started with identical physical states. Replaying the recorded sensors reproduced all motor commands exactly.

The code policy and SONIC ran with zero new human-video, teleoperation or simulation training episodes. The Intel i9-14900K ran policy inference and vision. The RTX 5090 ran MuJoCo Warp physics and rendered the camera views. Jetson performance remains unmeasured.

The rack and part dimensions are proxies. One start per cell measures the behavior on this test block. Nissan has yet to provide numeric acceptance targets. These results do not establish a minimum production sensor count or readiness to run on a physical robot.

[Open the comparison on the team station](http://100.122.29.80:8770/onboard?test=tag-count-all#rack-tests)

### Simulator timing

The real-time factor is simulated seconds divided by active wall-clock seconds. Rendering archived replays and waiting in the work queue are outside this interval. Concurrent station work can affect these timings.

| Setup | Simulated time | Active wall time | Real-time factor |
|---|---:|---:|---:|
| 49 fixed signs | 467.9 s | 734.3 s | 0.64× |
| 13 rack signs | 439.9 s | 349.1 s | 1.26× |

## Did the robot finish an uninterrupted shipment?

On two mixed 15-part orders with nine rack signs and pickup-face dots, the G1 finished 0/2 whole orders. It attempted 3 transfers and placed 1 unaided. It dropped 0, requested help 2 times, and left 27 parts unattempted.

Both stops occurred with a part still between the fingers. The original head image and the right-hand replay show the same instant from different viewpoints.

[Play the continuous orders](http://100.122.29.80:8770/onboard?test=nine-orders#rack-tests) · [See both camera angles](../nov29-face-sign-swap/nine/shipments/head-and-hand-at-stop.jpg) · [Compare the bottom-shelf withdrawal](http://100.122.29.80:8770/onboard?test=hatch-clearance#rack-tests)
