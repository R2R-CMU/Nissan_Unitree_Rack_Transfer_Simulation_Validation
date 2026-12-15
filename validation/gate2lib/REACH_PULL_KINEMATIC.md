# Right-arm pull reach from the docked stance, S01–S12 (kinematic only, no part, no dynamics)

Simulation only. Method: the workcell's `tools/check_reach.py` (`Tester`, read-only import; its stance builder, IK and validation). For each source slot the recorded docked qpos (`reach.json`) is restored, the grasp site is checked at the slot target, and a straight −x pull is solved in 10 mm steps with the same wrist orientation. Accept: IK residual ≤ 2 mm and ≤ 1°, check_reach joint margin (0.03 rad buffer), no validation collision. Scripts: `reach_pull.py`, `reach_stance.py`, `reach_grid.py` (private store). Data: `REACH_PULL_KINEMATIC.json`.

## Results
- **Grasp at the slot** (end of the recorded approach): reachable and collision-free at all 12 slots (grasp residual ≤ 0.08 mm).
- **Arm A, candidate 13 end grasp, pull to d1 = 0.36 m:** not reachable. The longest pull with the recorded stance is **0.11 m (S01–S06) and 0.12 m (S07–S12)**, stopping on an IK residual. The joint-margin reading at the first step is already 0.03 rad, i.e. the arm is at its buffer.
- **Arm B, 114009-c120 at d1 and the remaining pull to 0.865 m:** not evaluable, because arm A did not reach d1. Any remaining pull beyond 0.12 m is also out of reach from the recorded stance.
- **Step-back:** a base offset of −0.1 m (backward, away from the rack) makes the grasp itself unreachable at every slot. A grid over forward base offsets (+0.10, +0.05, 0), knee (0.3 to 0.9) and waist (0 to 0.2) found no grasp that IK solves within the collision and residual rules at any slot, so the grid returned nothing. This may be a solver artifact: the IK re-solves from the grasp seed, and the recorded configuration is the only one I verified collision-free at s = 0. The step-back question is therefore **not resolved** by this search.

## Discrepancy with the earlier record
The coordinator note cites a maximum planted pull of about 0.51 m. This kinematic check does **not** reproduce that. With the recorded docked stance the reachable pull is 0.11 to 0.12 m. The 0.51 m figure may come from a different stance or a different IK; I did not find its source in the records I read.

## Limits
- Kinematic only. No part, no contact model for the trim, no balance, no walking. Collision uses check_reach's sampled validation.
- Orientation is held at the recorded wrist pose. Other wrist poses were not searched.
- Arm B's hand offset from candidate 13 is applied as a world-frame delta, an approximation.
