# A 10 mm rise during withdrawal from S12

On the new start, the G1 kept the hatch between its fingers until it was completely out of the source rack. It then lost its position while carrying the part and dropped it. On the repeated start, raising the hand stopped the shelf scrape but put the hand and hatch into the shelf above. Neither controller seated a hatch. Keep the original lower-row motion pending a better clearance check.

| Start | Controller | Pinch at shelf exit | Pinch at end of pull | Part touched overhead | Hand touched overhead | Dropped | Help | Elapsed |
|---|---|---|---|---|---|---|---|---:|
| 1455550702 | [Original](http://100.122.29.80:8770/history?run=stock-hatch-floor-ref-br-1455550702-head-rgb-s12&camera=grip) | no | no | no | yes | yes | yes | 19.299 s |
| 1455550702 | [+10 mm](http://100.122.29.80:8770/history?run=stock-hatch-floor10-br-1455550702-head-rgb-s12&camera=grip) | no | no | yes | yes | no | yes | 19.299 s |
| 3441150543 | [Original](http://100.122.29.80:8770/history?run=stock-hatch-floor-ref-br-3441150543-head-rgb-s12&camera=grip) | no | no | yes | yes | yes | yes | 18.739 s |
| 3441150543 | [+10 mm](http://100.122.29.80:8770/history?run=stock-hatch-floor10-br-3441150543-head-rgb-s12&camera=grip) | yes | yes | no | no | yes | yes | 48.845 s |

On the repeated start (1455550702), the original hatch struck the front edge with the last stable pinch 129 mm inside the opening. Adding 10 mm increased the minimum gap beneath the hatch from −3.8 to +4.3 mm up to the last pinch. The hatch still extended 201 mm inside when the pinch failed. The hand touched the upper shelf in 41 of 166 withdrawal samples, and the part touched it twice. The original hand touched it twice, after its last opposed grip.

On the prospective start (3441150543), the original let go while the hatch still extended 80 mm inside. The higher pull cleared the part and finished withdrawal with 77 mm to spare beyond the front edge. Neither the hand nor the hatch touched the shelf above during this pull. The order later stopped after losing head-camera localization.

## Nissan measures

| Two matched starts | Unassisted placements | Dropped parts | Jobs needing help | Total simulated time | Successful cycle time |
|---|---:|---:|---:|---:|---|
| Original | 0/2 | 2/2 | 2/2 | 38.038 s | No completed placements |
| +10 mm | 0/2 | 1/2 | 2/2 | 68.144 s | No completed placements |

Both trials used one head RGB camera, IMU and encoders. The 49 physical rack signs, part geometry, SONIC gait, manipulator, locations and initial states were paired. New training episodes were zero. Vision and policy ran on the station CPU. The RTX 5090 ran simulation and rendering. The controller used only the original robot sensor inputs, part family and nominal row from its work order.

The offset was limited to the bottom-row hatch extraction, ramped in over 0.24 s and reached 10 mm. Sensor-only command replay checked the outcome of every motor packet. Rerunning the modified program on each baseline sensor recording established when the arm command first changed. Geometric clearances and contact forces were unavailable to control. Small negative distances reflect compliant collision. All four were uninterrupted full-source orders with randomized poses; fresh GPU trajectories can diverge even with the same initial state.

5,313 controller packets reproduced; 853 original head images and 32/32 end-to-end camera recordings verified.

[Full results and camera hashes](results.json) · [Frozen test design](protocol.json) · [Controller change](candidate.patch) · [Earlier source-cell diagnosis](../README.md)
