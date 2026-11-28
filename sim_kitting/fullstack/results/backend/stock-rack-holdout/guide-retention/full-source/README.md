# G1 transfer trials with two small supports in each tested upper pocket

The simulated G1 completed **0 of 2** transfers. Each part fell before it touched the destination rack. Neither the hand nor either part reached the two new support blocks. These trials measure the current pickup, carry, and insertion policy; they provide no new example of a part settling on the supports after delivery.

| Source → destination | Part | Last thumb and opposing finger contact | Closest to intended part center | Floor contact | Terminal result |
| --- | --- | --- | --- | --- | --- |
| S02 → D02 | Left upper B-pillar | 50.906 s, while turning the part | 403 mm at 49.746 s | 51.326 s | Help requested at 51.326 s after the head camera could not verify orientation |
| S04 → D05 | Back-door finisher | 33.199 s, during insertion | 213 mm at 31.678 s | 33.679 s | Help requested at 38.981 s after head localization was lost |

The right hand lifted the B-pillar 56 mm and the door finisher 183 mm. Neither run reached its commanded hand-opening phase. Contact times come from the independent evaluator sampling the physical trajectory every 20 ms. The missing physical contact means the new supports cannot be credited or blamed for either fall.

## Matched starts on three receivers

Each run began with the corresponding source, robot pose, part pose, and task command from the original stock-rack trial. Each receiver had the same 1.181 m top shelf. These are single physics runs for each condition, and their trajectories can diverge even with the same seed.

| Pocket | Original long guides | Guides removed | Guides removed and short support blocks fitted |
| --- | --- | --- | --- |
| D02 | With the part still in hand, contacted receiver and stopped at 66.150 s after losing localization | Dropped during insertion; stopped at 86.899 s on excessive tilt | Dropped while turning the held part; stopped at 51.326 s |
| D05 | Dropped during insertion; stopped at 51.946 s after losing localization | Stopped at 28.819 s when the camera could not confirm pickup | Dropped during insertion; stopped at 38.981 s after losing localization |

Every run requested help. With no successful transfer in this paired comparison, there is no completed cycle time to compare. D02's stock long-guide run came closest to the goal at 94 mm and continued to hold the part after it hit the rack. The modified receivers changed the hardware visible to the controller. These trials cannot attribute variation before contact to the mechanical effect of the supports.

## Robot, sensors and verification

MuJoCo Warp ran the full G1 with SONIC locomotion and the existing right-hand code-as-policy controller on the RTX 5090. Inspection compared each archived plant against its matched stock source scene. The only differences were the removal of the tested pocket’s two long strips and the addition of the two family-matched blocks copied from D08 or D07. The policies and settings were identical.

Independent empty-world replay used time-stamped head RGB-D, joint encoders, gyroscope, accelerometer and the work order. It reproduced all **2,567 motor commands from 413 exposures** for D02 and **1,950 from 294 exposures** for D05 with zero difference. When given dark camera frames the controller stopped at initial localization.

The [paired results](results.json) include the original, bare and supported cases, exact geometry identities, contact windows, closest approaches and verification. The [D02 recording](http://100.122.29.80:8770/history?run=stock-supports-aw-2946971498-head-rgbd-s02&camera=grip&time=49) and [D05 recording](http://100.122.29.80:8770/history?run=stock-supports-aw-2105861093-head-rgbd-s04&camera=grip&time=31) open at the last approach. Each recording includes the actual sensor images consumed by the controller and seven synchronized observer views.
