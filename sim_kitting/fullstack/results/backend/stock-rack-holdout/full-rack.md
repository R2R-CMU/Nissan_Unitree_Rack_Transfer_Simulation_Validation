# Independent 15-cell holdout on the original pilot rack

The G1 placed **0 of 15** parts without help. Every trial started at the source rack with a distinct, predeclared robot and stock pose. The 15 trials cover all three modeled trim families.

- Parts dropped: 8/15 (53.3%).
- Human intervention required: 15/15 (100.0%).
- Cycle time: No transfer completed unaided, so there is no successful cycle time.
- Simulated time across all trials, including failed attempts: 514.86 s.
- Training episodes for this fixed policy: 0 human video, 0 teleoperation, 0 simulation.
- Controller compute: Intel(R) Core(TM) i9-14900K. Physics and camera compute: NVIDIA GeForce RTX 5090. The Jetson was not tested.

| Source → destination | Part | Placed unaided | Dropped | Help | Elapsed (sim s) | Terminal event | Recording |
|---|---|---|---|---|---:|---|---|
| S01 → D01 | Back-door trim | No | Yes | Yes | 20.02 | load observation missing | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-3142304106-head-rgbd-s01&camera=policy-head) |
| S02 → D02 | B-pillar trim | No | No | Yes | 66.15 | head localization lost | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-2946971498-head-rgbd-s02&camera=policy-head) |
| S03 → D03 | Hatch trim | No | Yes | Yes | 43.98 | imu tilt limit | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-64420181-head-rgbd-s03&camera=policy-head) |
| S04 → D05 | Back-door trim | No | Yes | Yes | 51.95 | head localization lost | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-2105861093-head-rgbd-s04&camera=policy-head) |
| S05 → D06 | B-pillar trim | No | No | Yes | 39.28 | orientation unobserved | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-1521369334-head-rgbd-s05&camera=policy-head) |
| S06 → D10 | Hatch trim | No | Yes | Yes | 18.40 | load observation missing | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-788665695-head-rgbd-s06&camera=policy-head) |
| S07 → D07 | Back-door trim | No | Yes | Yes | 43.62 | placement unverified by camera | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-1753544247-head-rgbd-s07&camera=policy-head) |
| S08 → D08 | B-pillar trim | No | No | Yes | 26.14 | camera timeout load observation missing | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-2768965914-head-rgbd-s08&camera=policy-head) |
| S09 → D09 | Hatch trim | No | No | Yes | 22.34 | load observation missing | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-2671284695-head-rgbd-s09&camera=policy-head) |
| S10 → D13 | Back-door trim | No | No | Yes | 38.40 | placement unverified by camera | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-2625681282-head-rgbd-s10&camera=policy-head) |
| S11 → D11 | B-pillar trim | No | Yes | Yes | 39.28 | load observation missing | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-1712983280-head-rgbd-s11&camera=policy-head) |
| S12 → D12 | Hatch trim | No | No | Yes | 24.88 | no pinch | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-4103478220-head-rgbd-s12&camera=policy-head) |
| S13 → D04 | Back-door trim | No | No | Yes | 24.64 | no pinch | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-551592113-head-rgbd-s13&camera=policy-head) |
| S14 → D14 | B-pillar trim | No | Yes | Yes | 18.82 | load observation missing | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-2853246167-head-rgbd-s14&camera=policy-head) |
| S15 → D15 | Hatch trim | No | Yes | Yes | 36.96 | head localization lost | [Head camera](http://100.122.29.80:8770/onboard?trial=stock-pilot-am-4051748672-head-rgbd-s15&camera=policy-head) |

An independent reader of the saved trajectories identified the first qualifying drop by phase: carry (1), extract (3), insert (3), open (1).
All 15 head-camera movies were served from the team station. Seven additional full-length views were verified for 15 of 15 runs at publication. Replaying the recorded sensors reproduced 25,757 control updates. The contact, optical and proxy-geometry limitations are documented in the study notes. [Experimental conditions](README.md) · [Per-run scores](independent-results.json) · [Sensor and video receipts](replay-and-films.json)
