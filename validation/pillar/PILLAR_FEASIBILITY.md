# Pillar trim (part3) extraction: feasibility, questions 1-2 (simulation only)

Branch `dev/pillar` from `main` (cef65812). Scope: geometry, static physics and kinematic reach only. No dynamic bench was run. Sanitized numbers only: `PILLAR_FEASIBILITY.json`. Sources are the workcell `scene.json`, `motion.py`, `reach.json`, the grasp library `pinch_01/part3.json` (dev store) and the study tools in private stores.

## Result
**No plausible extraction path from the current docked stance.** Question 3 (floating-hand dynamic bench) was not run, because the gate in the brief was not met.

## 1. Geometry and physics
- Pillar: 0.494 (X, into rack) x 0.244 (Y) x 0.071 m (Z); mass 0.459 kg (weight 4.50 N); CoM 0.21 m from the grasp candidates.
- Slot `insert` mode: 0.824 x 0.275 x 0.080 m. Lift room is **8.7 mm** vertically and 15.7 mm across the width.
- Full extraction distance, from `motion.py` (`size[0] + 0.0585`): **0.553 m**. The Pick guard rejects any pull above **0.54 m**, so a full pillar extraction raises `ValueError`. Also, the full-extraction branch applies only to sling (`hang`) slots. Pillar slots are `insert`, so the default pull is 0.085 m, and the planner never requests a full pillar extraction.
- Library: 6 experimental candidates in two families (113-1, thumb+middle; 357-0, thumb+index). All sit at the same end, about 0.21 m from the CoM. Status: diagnostic draws only, `validated` false, `bench_full` false, `bench_short` true, adverse pass false, `transport_qualified` 0, no holdout.
- Static LP residual, once shelf support ends:
  - Gate friction profile (mu_s 1.7, mu_t 0.015, `lp.py`): residual **0** for all six. The static LP does not predict a roll failure at this profile. The trim reference at the same profile gave 0.55 N·m.
  - Material friction (0.65): residual **0.33 N·m** (113 family) and **0.66 N·m** (357 family), against a gravity moment of about 0.95 N·m. Under this friction the end grasp is statically unbalanced.

## 2. Kinematic reach (check_reach solver, empty rack, docked stance from `reach.json`, slots S25–S30)
- 113 family: grasp IK fails at every slot (grasp residual 31–37 mm). Zero pull.
- 357 family: grasp IK solves (residual ≤ 0.2 mm), but the closed hand collides with a shelf at the grasp. The middle-finger link hits S_shelf4/5/6, so the stance is invalid before any pull.
- Pull reach with collisions ignored, 357-c80: **0.46 m** at row 5 (S25–S27) and **0.40 m** at row 6 (S28–S30), against the 0.553 m full extraction.

## Discrepancy to resolve
The library records positive sampled rack clearance (2–5 mm), but check_reach reports shelf contact at the same closed pose. The library was generated against its own rack layout. The check_reach collision masks are the station's physical masks. I treat the station check as authoritative until the two are reconciled.

## Decision
Under questions 1–2 there is no path with the current candidates and stance: the full pull exceeds both the kinematic bound (0.40–0.46 m) and the Pick guard (0.54 m); the 113 family is unreachable; and the 357 family collides with a shelf at its grasp pose. Not tested: other grasps, a different stance (step-back and posture were not searched), and a loaded or dynamic test. Any reopening needs new candidates generated against the station's masks, and a stance search beyond the recorded docked posture.
