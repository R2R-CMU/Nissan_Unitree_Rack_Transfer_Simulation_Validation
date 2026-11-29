# Second 15-cell holdout on the original rack

The G1 completed **2 of 15 transfers without help**. It dropped 7 parts and 13 orders needed an operator. The same frozen software completed 0 of 15 on the first set of starts, with 8 drops and 15 requests for help. Each destination has two full-source trials on different starts across the two sets. [First scorecard](../full-rack.md)

The second set includes the four previously reported top-row orders and eleven additional starts. All runs use seed block 911290101 and the original 140 rack cell geometries. Each case starts at the source with a randomized robot pose and a randomized part pose. [Predeclared orders](protocol.json) · [Prior four orders](../nov29-upper-starts/README.md)

| Group | Orders | Unaided | Drops | Needed help |
| --- | ---: | ---: | ---: | ---: |
| Back-door | 5 | 0 | 3 | 5 |
| B-pillar | 5 | 2 | 1 | 3 |
| Upper hatch | 5 | 0 | 3 | 5 |
| Top row | 5 | 0 | 2 | 5 |
| Middle row | 5 | 1 | 2 | 4 |
| Bottom row | 5 | 1 | 3 | 4 |

Across the two top-row blocks the robot completed 0/10 without help. There were 5 drops and 10 requests for help. The two successful lower placements used different starting poses and destination heights. Their durations do not establish a speed advantage on matched successes.

## Each route

Elapsed time ends when the robot stops. A successful cycle time requires an unaided placement. The recording opens near the physical drop or the last approach. Each run has eight views.

| Source → destination | Part | What happened | Dropped | Elapsed | Recording |
| --- | --- | --- | --- | ---: | --- |
| S01 → D01 | Back-door | Lost sight of the load. Drop during extract | Yes | 18.62 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-351510092-head-rgbd-s01&camera=grip&time=13.3) |
| S02 → D02 | B-pillar | Lost rack localization | No | 68.87 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-3039155846-head-rgbd-s02&camera=policy-head&time=64.9) |
| S03 → D03 | Upper hatch | Could not verify part orientation | No | 29.00 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-4195496235-head-rgbd-s03&camera=policy-head&time=25.0) |
| S13 → D04 | Back-door | Could not secure the part | No | 23.98 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-4086911384-head-rgbd-s13&camera=policy-head&time=20.0) |
| S04 → D05 | Back-door | Stopped at the tilt limit. Drop during insert | Yes | 40.24 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-2528961609-head-rgbd-s04&camera=grip&time=35.2) |
| S05 → D06 | B-pillar | Could not verify placement. Released in cell, 15.9 mm and 27.1° off target | No | 42.04 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-745151753-head-rgbd-s05&camera=destination&time=38.0) |
| S07 → D07 | Back-door | Lost rack localization | No | 23.52 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-2338871477-head-rgbd-s07&camera=policy-head&time=19.5) |
| S08 → D08 | B-pillar | Placed. Released in cell, 11.9 mm and 5.3° off target | No | 37.88 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-2081721030-head-rgbd-s08&camera=destination&time=33.9) |
| S09 → D09 | Upper hatch | Could not verify placement. Drop during open | Yes | 37.98 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-2427138255-head-rgbd-s09&camera=grip&time=30.1) |
| S06 → D10 | Upper hatch | Could not verify placement. Drop during open | Yes | 49.71 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-4097399136-head-rgbd-s06&camera=grip&time=41.9) |
| S11 → D11 | B-pillar | Lost sight of the load. Drop during extract | Yes | 18.86 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-2692072022-head-rgbd-s11&camera=grip&time=12.4) |
| S12 → D12 | Upper hatch | Lost sight of the load | No | 19.28 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-1455550702-head-rgbd-s12&camera=policy-head&time=15.3) |
| S10 → D13 | Back-door | Could not verify placement. Drop during lower | Yes | 37.64 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-2826597556-head-rgbd-s10&camera=grip&time=29.0) |
| S14 → D14 | B-pillar | Placed. Released in cell, 18.7 mm and 8.1° off target | No | 35.58 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-3964273196-head-rgbd-s14&camera=destination&time=31.6) |
| S15 → D15 | Upper hatch | Lost sight of the load. Drop during extract | Yes | 19.18 s | [View trial](http://100.122.29.80:8770/history?run=stock-pilot-am-748496053-head-rgbd-s15&camera=grip&time=13.2) |

## A supported part can still be misaligned

On D06 the hand opened when the B-pillar touched one guide, 35.7 mm from the target and 19.2° off its required orientation. The part settled 16.0 mm from the target, supported by both guides and the shelf, but its angular error grew to 27.1°. The robot asked for help. [Measured release sequence](D06-seating.json)

![Two frames from the recorded D06 release](D06-release.jpg)


## Nissan measures and verification

- The robot dropped 7/15 parts (46.7%). An operator was needed on 13/15 orders (86.7%). Every requested part counts, including early pickup failures.
- Successful cycle times were 37.88 s, 35.58 s.
- Each trial used zero new human videos, teleoperation demonstrations or simulated training episodes. The robot ran the frozen control program and a pretrained SONIC locomotion model.
- Head RGB-D image processing and the policy ran on an Intel Core i9-14900K. Per-order 95th-percentile policy updates ranged from 5.53 to 18.16 ms. An RTX 5090 ran MuJoCo Warp and rendered the simulated images. These trials do not establish Jetson performance.

Every saved action was reproduced in an independent replay of head RGB-D, joint encoders and IMU (25,133 motor updates from 3,897 exposures, maximum motor difference zero). The physical scorer alone used world poses and contacts. The 120 station recordings cover the terminal state. Their hashes match the archived trajectory and each video decoded a frame near the end. [Per-order KPIs and starting poses](results.json) · [Physical release and drop evidence](physical-outcomes.json) · [Playback verification](playback.json)
