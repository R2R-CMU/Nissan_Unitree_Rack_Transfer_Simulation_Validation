# Independent review of `stock-carryon3-dx`, received after registration (2026-12-01)

Requested before launch, delivered while the orders were running. No code was changed in response; the cohort ran as registered.

**Integrity of the counts (confirmed from code):**
- Every attempted part gets exactly one controller decision and one scorer row.
- A part that was given up is always recorded as a robot help request and is never counted in `completed_without_help`.
- Unattempted parts stay unattempted.

**Fields that need care when reading the score (apply when reporting):**
- `accepted` includes a part that was given up at the placement check but is physically seated. Report `completed_without_help` as the headline and show seated-but-help-requested separately.
- `parts_given_up` counts only failures the robot continued past. When an order ends on a failure it could not continue past (the last part, or the tilt limit), help requests exceed `parts_given_up` by one.
- `operator_interventions` is one low when the robot stops while leaving a rack, because that stop has no part row. The order's `stop` field carries it.

**Behaviour gaps (quality, not counting):**
- Step-back after giving up a part: not triggered when the failure is a lost localization with the hand in a pocket, nor for hatch-withdrawal failures during `extract`; skipped when the robot already stands inside the planner's inflated margin; can end early when a sign fix shifts the odometry.
- While the arm joints are held during the 1.1 s hand opening, waist offsets from other modules unwind, so the hand can swing.
- Latent, not reachable in this protocol (one top-row hatch per order): the dedicated top-row hatch inspection keeps its outcome between orders.
