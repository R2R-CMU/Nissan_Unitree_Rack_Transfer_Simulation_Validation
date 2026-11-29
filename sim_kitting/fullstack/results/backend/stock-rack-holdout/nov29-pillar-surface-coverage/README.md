# B-pillar transfers at all three rack heights

The face-only layout seated 1 of five full orders. The raised layout seated 0. Both were tested on the same five varied starts, spanning all assigned upper B-pillar cells. Results on the single middle route used in earlier development are reported separately.

The G1 picked upper B-pillar trim from each of its five assigned source cells. Each pair used the original fixed rack poses and the same one head RGB camera, onboard motion sensors, right hand and 13 printed AprilTags across the two racks. The only visual change was removing three colored posts per part from the scene and the corresponding detector template. The four colored face dots and side paint remained.

| Source → destination | Rows | Layout | Placed | Dropped | Needed help | Time to outcome | Result |
|---|---|---|---:|---:|---:|---:|---|
| S02 → D02 | Top → Top | Raised + face dots | 0 | 0 | 1 | 40.70 s | [Rack position lost](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-3039155846-head-rgb-s02&camera=policy-head) |
| S02 → D02 | Top → Top | Face dots only | 0 | 0 | 1 | 120.00 s | [sensor execution timeout](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-3039155846-head-rgb-s02&camera=policy-head) |
| S05 → D06 | Top → Middle | Raised + face dots | 0 | 1 | 1 | 43.66 s | [Placement could not be confirmed](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-745151753-head-rgb-s05&camera=policy-head) |
| S05 → D06 | Top → Middle | Face dots only | 0 | 0 | 1 | 31.36 s | [Grasp could not be confirmed](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-745151753-head-rgb-s05&camera=policy-head) |
| S08 → D08 | Middle → Middle | Raised + face dots | 0 | 1 | 1 | 46.48 s | [Placement could not be confirmed](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2081721030-head-rgb-s08&camera=policy-head) |
| S08 → D08 | Middle → Middle | Face dots only | 1 | 0 | 0 | 37.88 s | [Seated](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-2081721030-head-rgb-s08&camera=policy-head) |
| S11 → D11 | Bottom → Bottom | Raised + face dots | 0 | 0 | 1 | 26.16 s | [Fingers did not establish a pinch](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2692072022-head-rgb-s11&camera=policy-head) |
| S11 → D11 | Bottom → Bottom | Face dots only | 0 | 0 | 1 | 19.34 s | [Grasp could not be confirmed](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-2692072022-head-rgb-s11&camera=policy-head) |
| S14 → D14 | Bottom → Bottom | Raised + face dots | 0 | 0 | 1 | 4.44 s | [Source part not located](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-3964273196-head-rgb-s14&camera=policy-head) |
| S14 → D14 | Bottom → Bottom | Face dots only | 0 | 0 | 1 | 4.40 s | [Source part not located](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-3964273196-head-rgb-s14&camera=policy-head) |

| Layout | Placed / attempted | Drops | Help | All trial time | Time on failures | Seats per simulated hour | Median successful cycle |
|---|---:|---:|---:|---:|---:|---:|---:|
| Raised + face dots | 0/5 | 2 | 5 | 161.45 s | 161.45 s | 0.0 | — |
| Face dots only | 1/5 | 0 | 4 | 212.98 s | 175.10 s | 16.9 | 37.88 s |

Seats per simulated hour includes every failed attempt through its terminal event. Reset, operator recovery and replenishment times are excluded. The five independent work orders were cold starts, each with all 15 parts stocked. Zero training episodes were added in these runs. MuJoCo Warp and rendering ran on an RTX 5090. Inference ran on the workstation CPU.

| Rack row | Source raised / face | Destination raised / face |
|---|---|---|
| Top | 0 of 2 / 0 of 2 | 0 of 1 / 0 of 1 |
| Middle | 0 of 1 / 1 of 1 | 0 of 2 / 1 of 2 |
| Bottom | 0 of 2 / 0 of 2 | 0 of 2 / 0 of 2 |

At 10 Hz, the independent physics trace saw the requested part contact a support in its assigned pocket on 1/5 raised-cue trials and 1/5 face-only trials. Contact alone does not count as a placement. [Per-order distances, support contacts and control phases](results.json)

**Where the failures happened.** During face-only D02 insertion, the robot accepted a rack position update on 683 of 683 actual head-camera exposures. The gripped part came within 100 mm of the target, including 94 mm left to travel into the rack. It never touched its assigned support at the sample instants.

At bottom cell S14 both controllers saw the rack (53/53 and 52/52 exposures), yet neither measured the part before pickup. S11 failed at the grasp or while verifying a load. These trials test different failure points from the high shelf at D02.

[Compare elapsed time and physical outcomes across the five starts](B-pillar-orders.jpg)

Full-length browser recordings verified for 80/80 views. For each order the original head camera and seven simulated observer views cover the terminal event. Independent sensor replays checked 10/10 complete jobs. [Protocol](protocol.json) · [Physical scores, terminal camera durations and sensor evidence](results.json)
