# Can the head camera confirm the hatch is seated?

The last 3 original head images after the part settled showed no readable hatch serial. The physical hand was only 74–81 mm from the part. The existing acceptance check requires 130 mm of clearance.

Both continuations restored the same robot and 15 free parts at 74.506 s. They reconstructed the controller with 3,585 original motor packets and 141 packets from the guarded lowering sequence. One kept the previous pose commands. The other pulled its closed hand back and turned the torso to aim the physical head camera.

| Restored branch | Head images with both rack and serial pose | Frames also meeting pose and hand clearance | Robot confirmed | Scorer found it seated | Final position error |
|---|---:|---:|---|---|---:|
| Stationary inspection | 13/33 | 12 | Yes | Yes | 3.5 mm |
| Retract the hand and aim the head | 0/50 | 0 | No | Yes | 5.2 mm |

To confirm delivery the head camera must read the requested serial against the surveyed rack. Three consecutive positions must be within 45 mm of the seat, within 20° of the intended angle and at least 130 mm from the gripper. Consecutive measured positions must differ by less than 6 mm.

Hold confirmed delivery at 79.103 s. The three head-camera position errors were 15.7 mm, 13.7 mm, 11.5 mm. Hand clearance in those images ranged from 208.6 to 215.9 mm.

Hold moved the head 101.4 mm and rotated it 10.7°. The pelvis travelled up to 178.2 mm horizontally. The hand-to-part gap grew from 77.5 to 216.3 mm. The hatch shifted at most 4.7 mm.

Active reposition moved the head 687.4 mm and rotated it 29.2°. The pelvis travelled up to 874.1 mm horizontally. The hand-to-part gap grew from 77.5 to 932.6 mm. The hatch shifted at most 15.1 mm.

The first software version recorded metric depth from the head camera but dropped it before the custom inspection step. Replaying those same head frames with routing corrected yielded 22/50 usable rack-and-serial poses during hold and 0/50 during the active reposition. The table above reports fresh physical continuations with depth routing enabled. The hold issued no new camera-aim command. The moving robot's balance controller still shifted the head and hand during both continuations.

A component result begins with the hatch already resting in D09. The preceding full shipment dropped that hatch. These inspection continuations are excluded from shipment success rates.

[Recorded frames](../recorded-visibility.json) · [Predeclared comparison](protocol.json) · [All physics and sensor checks](comparison.json)
