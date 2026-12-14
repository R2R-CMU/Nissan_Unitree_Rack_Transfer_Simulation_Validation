# Retention and extraction diagnosis, 13 December 2026

Simulation only. These are development diagnostics. They are not KPI attempts and do not qualify any grasp for transfer. Raw logs, trajectories and scripts stay on the workstation.

## Short trim: in-hand drift is mainly solver creep

| Measure (S13, nominal, native MuJoCo) | Released solver (impratio 5) | impratio 50 (bracket) | noslip 5 (diagnostic) |
|---|---:|---:|---:|
| Hold drift, wrist-relative | 19.9 mm / 6.96° | 3.31 mm / 1.34° | 1.87 mm / 0.59° |
| Drift from grip closure to end of turn | 25.9 mm / 8.0° | not measured | 11.0 mm |

- **Drift profile over the 12 archived holds:** it decays exponentially with a time constant of 4–7 s. There are no step-like slip events.
- **Pad contacts:** they stay inside the friction cone on average, with mean cone ratios of 0.12 (thumb), 0.65 (middle) and 0.16 (index). Even so, they slide at 0.3–1 mm/s. That pattern is soft-contact creep rather than Coulomb sliding.
- **Fingers are not back-driven:** the peak hold torque is 0.75 of 1.4 Nm.
- **Most of the reported origin displacement is rotation:** a 7–8° in-hand rotation, magnified by the lever arm from the thumb to the part origin.
- **On an inclined plate below the friction angle,** the released settings creep at 0.01–0.05 mm/s. Raising impratio or adding noslip removes the creep. Timestep and iteration count do not.

Under amendment 1 of the [study plan](../STUDY_PLAN.md), the released solver settings remain the pass criterion. The higher-impratio profile is reported only as a bracket. About 11 mm of drift before the hold remains even without creep, so gate 1 is **not** passed.

## Static grip capacity, right Dex3-1 only

This is a linear program over pad contacts, the friction cone, torsional friction and the hand joint torque limits. The load multiple is the multiple of the part weight the grasp can resist; 1 means the grasp just holds the part.

| Part | Library end grasps | Load multiple (actuator limit) | Verdict |
|---|---:|---:|---|
| Short trim | 13 | 2.9–25.8 for 11 of 13 | Statically feasible |
| Long trim | 14 | 0 (torsional friction binds) | Full-draw end pinch infeasible |
| Pillar cover | 6 | 0.47–0.56 | Full-draw end pinch infeasible |

Known modelling simplifications bias these margins upward, so the two infeasible verdicts are conservative. A pull with the rear still supported needs only friction-level force and is feasible for all three parts.

**Next primitive, under test:** pull with the part still supported, release, regrasp near the centre of mass, then complete the withdrawal. Insertion runs the same steps in reverse.
