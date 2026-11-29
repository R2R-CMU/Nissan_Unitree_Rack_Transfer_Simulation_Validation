# Getting a second look at the held B-pillar

The head camera could read the part again when the right arm brought it into view and waited for two clear images. Both starts still ended outside D02. On the second start, the hand lost its grip after the camera confirmed the part. This arm motion is experimental.

The three conditions start from the same two original, loaded G1 states, just before the existing AQ2 controller tries to see the part again outside the top pocket. All conditions used one head RGB-D camera, right-hand and arm encoders and the original IMU. MuJoCo Warp ran on the RTX 5090. The controller never received the part's simulated coordinates or contact forces. The recorded 2,290 and 1,260 upstream motor commands replayed exactly for each branch. The original stock rack and parts stayed in place. The restarted states contain qpos, qvel and motor controls; the solver warm start was unavailable.

| Starting seed | Hand motion during inspection | Frames with a readable part serial, first 2 s | Frames with a clear central view | Both central readings accepted after | Final distance to seat |
|---|---|---:|---:|---:|---:|
| 2946971498 | AQ2, return to last joint pose | 0 / 16 | 0 | — | 412 mm |
| 2946971498 | Bring a previously visible pose toward the image center; stop after first read | 1 / 16 | 0 | — | 464 mm |
| 2946971498 | Same movement, keep looking for two clear reads | 9 / 16 | 4 | 1.42 s | 510 mm |
| 170171903 | AQ2, return to last joint pose | 1 / 14 | 0 | — | 580 mm |
| 170171903 | Bring a previously visible pose toward the image center; stop after first read | 1 / 14 | 0 | — | 777 mm |
| 170171903 | Same movement, keep looking for two clear reads | 4 / 14 | 2 | 0.80 s | 5,373 mm |

The camera is 640 pixels wide. A clear central reading places the marker's center between x=160 and 512, with every corner at least 22 pixels inside the image. The controller also checks marker area, the RGB-D part estimate and finger undertravel before ending inspection. On the first seed, it read the label in nine consecutive exposures as the label moved from x=613 to x=378. On the second seed, improving the view did not preserve the grasp during the transition back to the entry command. The independent simulation score put the part 5.37 m from its intended seat. These six destination-phase comparisons add zero full-source orders to the KPI denominator.

[Machine-readable scores](matched-results.json) · [Test protocol](protocol.json) · [Best-margin head image from the first one-read test](2946971498-1-visible.jpg) · [Image after requiring two clear reads](2946971498-2-visible.jpg). Both images show RGB input from the robot head. The genuine original full-order recordings remain available in [trial 2946971498](http://100.122.29.80:8770/history?run=stock-bpillar-aq2-2946971498-head-rgbd-s02&camera=policy-head&time=45) and [trial 170171903](http://100.122.29.80:8770/history?run=stock-bpillar-aq2-170171903-head-rgbd-s02&camera=policy-head&time=24).

**Repeat with contact measurements.** A seventh destination-phase restart repeated the two-view condition on seed 170171903. It again read the serial in four images and confirmed it at 26.019 s, 0.80 s after starting inspection. The remainder diverged. This time, the thumb, index and middle finger were touching the part at the finish. The part never touched the receiver or floor and ended 521 mm from the seat. The 5.37 m separation in the first run did not repeat. Neither run reached insertion. The trial shows that two good images can confirm visibility but do not establish a stable route back to the rack.

The contact witness used a separate MuJoCo data object only after each Warp physics update. Its [contact log](witness/contacts.json) and [head exposure times and hashes](witness/frames.json) are available with the evidence. The station's diagnostic recording, `witness/D02-head-reinspection.mp4`, spans 6.4 seconds at original simulation speed; 46 actual head exposures are reproduced at their recorded times. Its [verification receipt](witness/media-receipt.json) identifies the file. The full-source team recordings linked above remain separate from this short diagnostic.
