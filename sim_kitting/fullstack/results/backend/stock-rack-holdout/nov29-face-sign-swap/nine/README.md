# Keeping both receiving-rack signs

The G1 completed 2/3 left B-pillar transfers without help using nine fixed signs, compared with 3/3 with 13 and 2/3 with the original eight. The nine-sign layout had 0 drops and requested help on 1/3 attempts.

Both receiving-rack signs are present in this test. The ninth sign adds the small horizontal print, 344, to the original eight. Relative to the other eight-sign arrangement, the ninth sign restores the larger front print, 198. The floor, walls and all 15 parts carried no printed tags. Every part kept four small colored dots on its pickup face and its end-face paint.

## Matched transfers

| Starting seed | Layout | Seated | Unaided | Drops | Needed help | Time to outcome | Recording |
|---|---|---:|---:|---:|---:|---:|---|
| 2554518947 | 13 signs | 1 | 1 | 0 | 0 | 34.679 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-2554518947-head-rgb-s08&camera=policy-head) |
| 2554518947 | Original eight | 0 | 0 | 0 | 1 | 26.219 s | [head localization lost](http://100.122.29.80:8770/history?run=stock-face-eight-bp-2554518947-head-rgb-s08&camera=policy-head) |
| 2554518947 | Revised eight | 1 | 1 | 0 | 0 | 39.361 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-face-swap-bq-2554518947-head-rgb-s08&camera=policy-head) |
| 2554518947 | Nine combined | 1 | 0 | 0 | 1 | 36.740 s | [placement unverified by camera](http://100.122.29.80:8770/history?run=stock-face-nine-br-2554518947-head-rgb-s08&camera=policy-head) |
| 2071254244 | 13 signs | 1 | 1 | 0 | 0 | 39.581 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-2071254244-head-rgb-s08&camera=policy-head) |
| 2071254244 | Original eight | 1 | 1 | 0 | 0 | 34.740 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-face-eight-bp-2071254244-head-rgb-s08&camera=policy-head) |
| 2071254244 | Revised eight | 0 | 0 | 0 | 1 | 31.538 s | [orientation unobserved](http://100.122.29.80:8770/history?run=stock-face-swap-bq-2071254244-head-rgb-s08&camera=policy-head) |
| 2071254244 | Nine combined | 1 | 1 | 0 | 0 | 35.300 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-face-nine-br-2071254244-head-rgb-s08&camera=policy-head) |
| 1337048517 | 13 signs | 1 | 1 | 0 | 0 | 37.020 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-1337048517-head-rgb-s08&camera=policy-head) |
| 1337048517 | Original eight | 1 | 1 | 0 | 0 | 35.200 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-face-eight-bp-1337048517-head-rgb-s08&camera=policy-head) |
| 1337048517 | Nine combined | 1 | 1 | 0 | 0 | 41.882 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-face-nine-br-1337048517-head-rgb-s08&camera=policy-head) |

| Layout | Orders | Independent placements | Unaided completions | Drops | Requests for help | Unaided / active sim minute |
|---|---:|---:|---:|---:|---:|---:|
| 13 signs | 3 | 3 | 3 | 0 | 0 | 1.62 |
| Original eight | 3 | 2 | 2 | 0 | 1 | 1.25 |
| Revised eight | 2 | 1 | 1 | 0 | 1 | 0.85 |
| Nine combined | 3 | 3 | 2 | 0 | 1 | 1.05 |

The revised eight-sign layout has two runs. Its third starting pose was never tested. The rate counts completed orders per minute of active simulation, including unsuccessful attempts; workcell resets and waiting for an operator are outside that clock.

## What the head camera measured

| Starting seed | Head exposures during carry | Accepted rack positions during carry | Frames with sign 198 / 344 | Observed part poses / images checked during carry | Estimated orientation error before inserting |
|---|---:|---:|---:|---:|---:|
| 2554518947 | 41 | 40 | 27 / 7 | 1 / 3 | 4.42° from wrist encoders + last image |
| 2071254244 | 48 | 46 | 11 / 23 | 1 / 1 | 3.16° from wrist encoders + last image |
| 1337048517 | 98 | 96 | 26 / 49 | 1 / 1 | 7.40° from wrist encoders + last image |

On seed 2554518947, the physical scorer found the part released, 9.88 mm and 1.46° from its target. The G1 still requested help. During final verification it localized on 25 of 25 camera exposures, but confirmed a release on only 6 of 25 distinct exposures. [Recorded release checks](stock-face-nine-br-2554518947-head-rgb-s08-release-check.json)

The controller requires three camera-based part positions with each change under 6 mm. Its best three-position check had a largest change of 6.55 mm. [Stability checks by exposure](stock-face-nine-br-2554518947-head-rgb-s08-release-stability.json)

The pose counts come from rerunning the frozen controller on its original head images, joint encoder and IMU packets. An orientation estimate can also come from propagating a previous visual observation using measured wrist motion. Each case's optical decision file records those events and references its exact source image hashes.

The two original starts motivated the trial. The third had been selected in an earlier study, and its reference outcomes were known. This tests one part family on one route. A larger mixed-cell test is needed before choosing a minimum number of rack signs.

Every order has an exact motor-command replay and eight full-duration recordings. The RTX 5090 ran MuJoCo Warp physics and the head-camera renderer; the i9-14900K ran policy inference. New training episodes were zero for every run.

[Predeclared nine-sign layout and seeds](protocol.json) · [Scores, camera evidence and film checks](results.json)
