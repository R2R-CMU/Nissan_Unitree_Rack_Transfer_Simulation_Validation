# Five fresh transfers to the top row of the original pilot rack

The G1 attempted every top-row destination using a different, predeclared robot and stock starting pose. Each trial began at the source rack. All racks matched the 140 geometries in the pilot reference. The only vision sensor was the G1 head RGB-D camera.

| Route | Part | Result at stop | Dropped | Simulated time to stop | Recording |
|---|---|---|---|---:|---|
| S01 → D01 | Back-door trim | Lost sight of the load | Yes | 20.02 s | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-3142304106-head-rgbd-s01&camera=policy-head) |
| S02 → D02 | B-pillar trim | Lost rack localization | No | 66.15 s | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-2946971498-head-rgbd-s02&camera=policy-head) |
| S03 → D03 | Upper hatch trim | Robot tilted | Yes | 43.98 s | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-64420181-head-rgbd-s03&camera=policy-head) |
| S13 → D04 | Back-door trim | No confirmed pinch | No | 24.64 s | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-551592113-head-rgbd-s13&camera=policy-head) |
| S04 → D05 | Back-door trim | Lost rack localization | Yes | 51.95 s | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-2105861093-head-rgbd-s04&camera=policy-head) |

**Nissan measures.** Three of five parts dropped, all five trials required intervention, and none completed unaided. Successful cycle time could not be measured. These five trials consumed zero new human-video, teleoperation or simulation training episodes. The motor policy ran on the workstation Core i9-14900K CPU. The RTX 5090 ran MuJoCo Warp and the cameras. Jetson inference remains unmeasured.

Trial times above include motion before the stop. The cause can precede the final stop message. In S04 → D05 the hand lost the trim during insertion before the controller reported a localization failure. [Frame and contact analysis](s04-drop.json) · [Complete run records](http://100.122.29.80:8770/history?origin=all&q=stock-pilot-am)
