# Can the head camera confirm the hatch is seated?

The last 3 original head images after the part settled showed no readable hatch serial. The physical hand was only 74–81 mm from the part. The existing acceptance check requires 130 mm of clearance.

Both continuations restored the same robot and 15 free parts at 74.506 s. They reconstructed the controller with 3,585 original motor packets and 141 packets from the guarded lowering sequence. One continued to look from the same pose. The other pulled its closed hand back and turned the torso to aim the physical head camera.

| Restored branch | Head images with both rack and serial pose | Frames also meeting pose and hand clearance | Robot confirmed | Scorer found it seated | Final position error |
|---|---:|---:|---|---|---:|
| Stationary inspection | 0/50 | 0 | No | Yes | 3.5 mm |
| Retract the hand and aim the head | 0/50 | 0 | No | Yes | 4.5 mm |

To confirm delivery the head camera must read the requested serial against the surveyed rack. Three consecutive positions must be within 45 mm of the seat, within 20° of the intended angle and at least 130 mm from the gripper. Consecutive measured positions must differ by less than 6 mm.

The custom inspection wrapper discarded the recorded head depth before the optical rack fit. The subsequent [matched test with actual head depth](routed/README.md) isolated and fixed that routing error.

A component result begins with the hatch already resting in D09. The preceding full shipment dropped that hatch. These inspection continuations are excluded from shipment success rates.

[Recorded frames](recorded-visibility.json) · [Predeclared comparison](protocol.json) · [All physics and sensor checks](comparison.json)
