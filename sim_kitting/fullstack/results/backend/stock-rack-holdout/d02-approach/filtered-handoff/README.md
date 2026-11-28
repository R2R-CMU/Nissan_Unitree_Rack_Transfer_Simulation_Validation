# Earlier test with a missing depth handoff

The original delivery controller removes the head depth array in its private input until the placement check. The first candidate read that filtered input too early. Its head-camera height reader therefore returned zero observations in the restored test and held outside the rack. Its two full-source runs are retained under `stock-bpillar-aq`.

| Full-source seed | Result |
|---|---|
| 2946971498 | B-pillar dropped before arrival at D02. The requested part was no longer seen in the hand at 19.10 s. |
| 170171902 | Picked up the B-pillar and held it outside the pocket. The entry check had no depth readings. |

The corrected handoff lives in the parent folder under `stock-bpillar-aq2`. It consumes the timestamped raw head depth alongside the original delivery controller, and checks the measurement on a genuine archived G1 input stream before running physics.
