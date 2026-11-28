# Choosing the shelf height and the supports inside each slot

For the next G1 prototype, keep the top receiving shelf adjustable and use the current 1.181 m height as the reference. Give the hatch trim a plain shelf. For the back-door and B-pillar trim, leave the entrance open and use two removable blocks shaped to support the underside of each part.

## Shelf height

The same three full-source orders ran with the top shelf at 1.181 m and at 1.101 m. Both heights produced zero unaided placements and three requests for help. All three robots on the lower shelves stopped before inserting the part. The original height had two drops and the lower height had one. Earlier stops reduced exposure to insertion, so that difference does not establish a safer height. The experiment lowered all three rows together and kept the shelf spacing constant. It did not establish a comfortable bottom-row working height. [Full transfers and recordings](lower-target-80mm/full-source-results.md)

The original hatch trial provides a direct check on vertical reach. While the thumb and an opposing finger still touched the hatch, its center came within 15.5 mm horizontally of its intended resting position and stood 77.6 mm above it. Lowering the shelves by 80 mm also preserved the 30.7 mm overlap between the D03 guide and the modeled hatch at the specified final pose. [Measured reach](top-row-reach.json) · [Fit at both heights](lower-target-80mm/installed-fit.json)

## What the rack needs to hold

The two long internal strips are optional. A shelf and dividers still separate the parts into letterbox compartments. The support under a thin part matters when the fingers open.

| Part | Support tested | Settled within tolerance |
| --- | --- | ---: |
| Upper hatch trim | Plain shelf | 205/205 |
| B-pillar trim | Shelf plus two removable blocks from D08 | 205/205 |
| Back-door trim | Shelf plus two removable blocks from D07 | 205/205 |

The test released a free part at 41 prescribed poses in each of its five assigned slots. The 615 placements used a stationary simulated rack. They test whether a part can come to rest in the correct pose after release. They do not include picking, carrying or inserting the part. [Measurements and release conditions](guide-retention/README.md) · [Back-door trim on a bare shelf and on two blocks](guide-retention/supports.png)

## What the robot demonstrated

At the original height, the G1 completed zero of three matched full-source transfers with the original guides and zero of three with the guides removed. The D03 hatch touched the empty shelf and tipped out before the scheduled opening of the hand. The D02 B-pillar never touched its receiving slot. The D05 back-door order stopped during pickup. [Matched orders and recordings](remove-receiver-guides/full-source-results.md)

Two further full-source orders used the support blocks that worked in the fixture tests. Both requested help and both parts dropped before reaching the blocks. The B-pillar came within 403 mm of its intended position. The back-door trim came within 213 mm. These runs tested the G1's approach but never loaded the blocks. [B-pillar trial](http://100.122.29.80:8770/history?run=stock-supports-aw-2946971498-head-rgbd-s02&camera=policy-head&time=47) · [Back-door trial](http://100.122.29.80:8770/history?run=stock-supports-aw-2105861093-head-rgbd-s04&camera=policy-head&time=31)

In a separate test we started MuJoCo Warp from the same recorded instant just before the G1 turned the hatch toward the destination. The hand already held the part. All branches reproduced the preceding 1,420 motor commands from sensor history. The original and lowered shelves with long guides both dropped the hatch. One trial without guides completed with the hatch on the shelf 12.01 mm and 9.02° from the intended pose. An independent repeat from that same checkpoint dropped it. The fixture can retain the hatch, but the hand still needs to deliver it onto the shelf reliably. [Original height](lower-target-80mm/checkpoint-hatch-original.json) · [Lowered height](lower-target-80mm/checkpoint-hatch-lowered.json) · [Completed placement from the checkpoint](lower-target-80mm/checkpoint-hatch-no-guides.json)

In the failed no-guide repeat, the fingers began to open with the hatch about 22 mm from its intended position. It touched the shelf 20 ms later, lost contact again and fell. In the successful trial, the hatch was already touching the receiver when the fingers began to open. Checking whether the shelf is supporting the load before the hand opens is the next control problem. [Contact and camera evidence from the repeat](lower-target-80mm/no-guides-repeat/release-support.json)

The B-pillar checkpoint tests also failed at both heights. At 1.181 m the G1 held the part and eventually lost sight of the rack. At 1.101 m it came closer to the target and dropped the part. Both tests used fresh head-camera images after restoring the same state, with an empty solver warm-start cache. [Original B-pillar trial](lower-target-80mm/checkpoint-pillar-original.json) · [Lowered B-pillar trial](lower-target-80mm/checkpoint-pillar-lowered.json)
