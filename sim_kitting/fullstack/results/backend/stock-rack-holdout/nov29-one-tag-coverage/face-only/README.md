# Four dots on the workpiece, fewer signs on the racks

Across three simulated transfers of the left B-pillar, 13 rack signs gave 3/3 unaided completions and eight signs gave 2/3. The independent physics check found the part seated in D08 on 3/3 and 2/3 attempts, respectively.

All three matched starts used the original G1, racks, head RGB camera, encoders and IMU. The part detector tracked four colored face dots, each 3 mm in radius. The part also retained its original end-face paint. Only the five removed fixed rack signs and their map entries differed between the two controller configurations.

## Same two starts, four fixture configurations

| Rack signs | Workpiece target | Seated | Unaided | Dropped | Needed help | Unaided cycle times |
|---:|---|---:|---:|---:|---:|---|
| 13 | Face dots and three raised markers | 1/2 | 1/2 | 1/2 | 1/2 | 40.94 s |
| 8 | Face dots and three raised markers | 2/2 | 1/2 | 0/2 | 1/2 | 36.24 s |
| 13 | Face dots only | 2/2 | 2/2 | 0/2 | 0/2 | 34.68 s, 39.58 s |
| 8 | Face dots only | 1/2 | 1/2 | 0/2 | 1/2 | 34.74 s |

The third start compared the two face-only layouts. Its raised eight-sign condition was never run. Every outcome below includes the time from startup to the recorded stop; only unaided completions have a successful cycle time.

## Each face-only transfer

| Starting seed | Rack signs | Seated | Unaided | Drop | Help | Time to outcome | Controller result, with all camera views |
|---|---:|---:|---:|---:|---:|---:|---|
| 2554518947 | 13 | 1 | 1 | 0 | 0 | 34.68 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-2554518947-head-rgb-s08&camera=policy-head) |
| 2554518947 | 8 | 0 | 0 | 0 | 1 | 26.22 s | [head localization lost](http://100.122.29.80:8770/history?run=stock-face-eight-bp-2554518947-head-rgb-s08&camera=policy-head) |
| 2071254244 | 13 | 1 | 1 | 0 | 0 | 39.58 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-2071254244-head-rgb-s08&camera=policy-head) |
| 2071254244 | 8 | 1 | 1 | 0 | 0 | 34.74 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-face-eight-bp-2071254244-head-rgb-s08&camera=policy-head) |
| 1337048517 | 13 | 1 | 1 | 0 | 0 | 37.02 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-1337048517-head-rgb-s08&camera=policy-head) |
| 1337048517 | 8 | 1 | 1 | 0 | 0 | 35.20 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-face-eight-bp-1337048517-head-rgb-s08&camera=policy-head) |

On seed 2554518947, the eight-sign robot stopped after losing its rack position. In the final three seconds, an independent reader detected a rack sign in 0 of 21 original head images. [Final images and controller timing](terminal-optics.json)

Keep the 13 signs for the next rack test. With eight signs, the G1 finished the two common successes 4.84 s and 1.82 s sooner, but the sign reduction also interrupted a carry that succeeded with 13.

Eight signs reduce the fixture hardware on this one route. These three starts do not establish the minimum markings for other cells or part families. The four face dots are applied features; the experiment did not test bare metal.

All ten orders in the comparison have exact motor-command replays and eight verified full-duration recordings. The RTX 5090 ran MuJoCo Warp. The i9-14900K ran the policy. New training episodes were zero for every order.

[Predeclared cases](protocol.json) · [Per-order results, measurements and film receipts](results.json)
