# Pre-declared loss-classification rule (gate 2 re-run), committed before any new data

Scope: long-trim floating-hand bench, stick profile, evaluator-side logs. Diagnosis only, no policy change.

Driver: `underhook_dynamic.trial` at commit 05d942e9 (this reproduces the v2 records exactly; `dyn_trial.py` does not).

Definitions, per simulation step (1 ms):
- `rack_n(t)`: sum of part-to-rack normal forces, excluding the floor geom.
- `rack_t(t)`: sum of part-to-rack tangential force magnitudes.
- `v(t)`: part x speed (finite difference over 50 ms).
- `lever(t)`: |CoM x - pinch centroid x|.
- `rot(t)`: wrist-relative rotation from the closure reference.
- `t_loss`: first step where wrist-relative drift from closure exceeds 20 mm or 0.2 rad (the bench criterion, checked each step).

Thresholds (fixed here):
- k = 2.0 for the spike test.
- Spike at sample t: `rack_n(t) >= 0.5 N` and `rack_n(t) > k * median(rack_n over the 500 ms before t)`.
- Stall: mean `v` over the 50 ms before `t_loss` is below 0.2 times mean `v` over the 200 ms that ended 200 ms before `t_loss`.
- Friction-level: `rack_t(t) >= 0.5 * rack_n(t)` at the spike sample.

Classes, applied in order:
1. SNAG: a spike occurs in the 200 ms before `t_loss`, AND (friction-level OR stall).
2. GRAVITY_MOMENT: no spike in the 200 ms before `t_loss`, AND rotation grows by at least 1 deg over those 200 ms, AND lever grows over those 200 ms.
3. OTHER: everything else. Loss without any of the above is reported as OTHER, not forced into a class.

Bound (separate, step-wise): `N_req = m * g * lever / span`, with `span` = distance between the thumb and the index/middle pad-contact centroids. `N_cap` = sum over the two pinch digits of `min over that digit's joints of (fmax_j / r_j)`, where `r_j` = |((p - anchor_j) x n) . axis_j| for the digit's pad point p, contact normal n, joint anchor and axis. Ratio = N_req / N_cap. A ratio above 1 at a given pull means that grasp site cannot resist gravity at that pull, regardless of control. No friction credit.

Declared sample sizes: 8 poses x 2 draws, stick. No other trials will be counted.
