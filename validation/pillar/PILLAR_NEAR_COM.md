# Pillar trim (part3): near-CoM regrasp feasibility at pull d1 (simulation only)

Branch `dev/pillar`, after `6e0fdaf2`. Geometry, static balance, and kinematic reach only. No dynamic trials, no hardware. Sanitized numbers only: `PILLAR_NEAR_COM.json`.

## Decision
**No near-CoM regrasp candidate was generated.** Zero candidates pass all four checks. The binding constraint is the generation screen at the open grasp posture (open-contact and fixture rejections), which comes before checks (a) to (d). Checks (a) to (d) were not run on any candidate. Q3 (dynamic bench) is not run.

## 1. d1 and static stability
- d1 = **0.210 m**. The CoM sits **34 mm** inside the shelf front plane, which meets the >= 30 mm rule (d1 <= 0.214 m).
- Static check: the CoM projects inside the shelf support patch, with a 34 mm margin to the front edge. This is a static check only, not a settling simulation.

## 2. Generator change (private copy, not in release)
- `grasp_pinch.wall_targets` and `search` take an optional `window`. With it, the three fixed near-mouth sections are replaced by a grid over the window, and `max_sections` is spread evenly across that grid. `window=None` keeps the original behavior.
- Window: sections within 0.08 m of CoM along the part length, intersected with surface outside the pigeonhole mouth at d1. The strip is **43 mm** wide. The 80 mm band would otherwise reach into the mouth.
- The source design check is skipped at the pulled pose. The bench runs `validate=False` (no dynamic tests).

## 3. Generation result
| Run | Attempts | Rejections | Candidates |
|---|---|---|---|
| Primary (8 seeds x 8 sections x 2 digit orders) | 128 | blocked-approach 44, open-contact 42, fixture 42 | **0** |
| All 40 section targets, 2 seeds (run used for the decision) | 160 | blocked-approach 34, open-contact 64, fixture 62 | **0** |
| Diagnostic, straight-line approach test removed (not counted) | 128 | open-contact 42, fixture 42, one-sided 28, oblique 14, closing-on-rack 2 | 0 |

Open-contact and fixture together account for 126 of 160 attempts in the full-target run (79%). They are rejections at the open grasp posture, so the hand geometry touches the part or rack before the fingers close. The cause was not decomposed further.

## 4. Regression checks on the pipeline
- The friction LP reproduces the prior minimum squeezes: **123.2 N** (113 family) and **161.8 N** (357 family), under the gate profile (mu_s 1.7, mu_t 0.015).
- The station pipeline on the old 357 end grasp, at zero pull, reproduces the prior reach: **0.463 m** at row 5 and **0.231 m** at row 6, where the stop is the hip roll and middle finger collision. The earlier values were 0.462 m and 0.231 m, within one 0.01 m step.

## Limits
- Pads are lateral opposed pairs only. Top and bottom pinches were not generated, and that would be a larger change than a minimal window.
- The station part proxy is a bounding box. Part-to-rack contact is exempt as shelf support.
- The Bench geometry has no robot arm. Reach uses the station model with the part proxy.

## Next step
A near-CoM pinch needs a different pad pairing or a different hand-side approach. Options: top/bottom faces, or a shorter overhang. Neither was tried here, and no grasp was tuned to pass.

## Known defects (found by review, not fixed)
These did not affect the result, because no candidate reached checks (a) to (d). Fix before reuse:
- `checks.py`: the palm geom sits on `right_wrist_yaw_link`, which is not in the hand-body set. Palm contacts and palm-to-rack gaps are therefore mis-scored.
- `checks.py`: a grasp collision on the first IK seed stops the search instead of trying the other 11 seeds.
- `checks.py`: rounding a None stick-LP result raises an error.
- `lp.py` and `lp_minforce.py`: the torsion variable is non-negative only. This makes the LP stricter than the friction model. Changing it would alter the physics LP, so it was left as is.
