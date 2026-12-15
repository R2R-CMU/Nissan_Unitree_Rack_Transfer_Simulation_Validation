# Run4 kinematic screen (no trials)

**No trials were run. No pre-registration was written.** This is a kinematic screen of mouth clearance for near-CoM grasps.

## Result
- Control (run3 window, d1 0.36): 0 of 28 pass. Residuals match the committed prediction.
- Wide window, d1 0.36: 0 of 203 pass (screen rerun with fixed code was not completed; see notes).
- d1 0.37: 0 of 343 pass. d1 0.38: 0 of 601 pass. Both are pre-fix results.
- Best grasp-open clearance: -15.4 mm (d1 0.36), -9.4 mm (d1 0.37). Closed clearance reaches +5.6 mm at 0.37, but the open posture still fails.
- Mechanism: the Dex3 index and middle distal links extend about 5 cm past the pad sites toward the mouth. Pad centres match planned contacts within about 11 mm.
- Site-to-CoM distance at most 0.10 m and CoM at least 0.03 m inside the shelf edge are jointly infeasible with 10 mm hand clearance under this generator.

## Joint limits (compiled model)
thumb_0 -1.0472..1.0472 (actuator +-2.45); thumb_1 -1.0472..0.7243; thumb_2 -1.7453..0; index_0 0..1.5708; index_1 0..1.7453; middle_0 0..1.5708; middle_1 0..1.7453 (all others +-1.4). All 28 run3 closure variants are joint-admissible.

## Seeds (drawn, not used)
default_rng(20261215).choice over range(1000) minus 14 excluded seeds: 353, 344, 516, 106.

## Notes and open items
- Reviewer fixes (5 mm retreat lift; exact box extent) are applied to screen4.py but not re-verified. Pass counts could move only upward.
- The 0.37 and 0.38 reruns with fixed code were blocked by a permission denial and not completed.
- The trade-off run (d1 0.36, sites out to 0.15 m) was killed by PID before completion. No trade-off result exists.
- Run3 per-trace sha256 not computed.
