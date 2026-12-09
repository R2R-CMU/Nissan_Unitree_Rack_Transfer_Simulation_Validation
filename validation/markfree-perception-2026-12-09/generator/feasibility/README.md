# Per-cell walk-in feasibility of a grasp entry (geometric, 2026-12-09)
Why generated entries stall at some source cells (recorded trajectories, contacts via mj_forward):
- p13 (pinch pillar) at source 5: the right index finger rests on the source cart's top crossmember
  (`source_crossmember_0_1`, underside z 1.243, full width, top-row cells 1-5) for the whole walk-in; the body never
  reaches the grasp. At sources 8/14 the finger pad is 20-40 cm lower; the shipped block grasp passes ~5 cm under.
- b3 at source 7: the index finger on a shelf front lip; stuck v executed differ by ~3 cm of hand height.
`feasibility.py`: right-arm + waist IK along the pipeline's pick path from recorded docks; walk-in gate = no
x-facing penetration > 0.5 mm over reach_pre + base displacement 0-0.175 m, 16 seat perturbations.
Validation (out/feasibility_validation.json, out/feasibility_accept.json): per-run accuracy 0.94 (182 runs);
shipped entries feasible at cells 4,5,7,8,13,14; p13 at 5 marginal (0.25), at 8/14 1.00; bd1 at 4/7/13 1.00;
b3 at 7 NOT caught (arm sag of 1-2 cm, not modelled, exceeds that margin). Docks exist only for cells 4,5,7,8,13,14.
Use: a prefilter with a clearance margin; the pipeline's 15 s blocked-walk-in fallback (genlib-multi-hf) is the net.
