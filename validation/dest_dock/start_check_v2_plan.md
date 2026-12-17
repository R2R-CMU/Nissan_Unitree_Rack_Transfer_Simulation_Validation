# Start-check v2 held-out comparison: pre-registration (2026-12-16)

Simulation only. Written and committed before any run on these seeds.

## Code
- dev/start-tag, at the commit that adds this file.
- Runs use a frozen copy made by `git archive`.

## Seeds
- 3220–3299 (80 seeds), checked unused before this test and never used for development.

## Arms
All arms use `--solver stick --turn-offset 0.04 --sensor-error`.

| Arm | Extra flags | Configuration |
|---|---|---|
| S0 | none | Head camera only; no rack tags |
| SB | `--tag-board` | Tag board in the scene; policy unchanged |
| V2 | `--tag-board --start-check-v2` | Tag fallback when depth fits are < 3; rack-tag arbitration when the depth fit and odometry disagree by > 0.30 m; per-check fit-count log |

The correction-walk stop compensation tried in 18f3be17 is not part of V2. It was removed after dev seed 3122 showed overshoot and added yaw.

## Primary comparison: V2 vs SB, paired by seed

Pass requires all three:
1. V2 full loops exceed SB full loops, with exact McNemar p < 0.05.
2. V2 start-check failures are at most half of SB start-check failures.
3. No increase in:
   - falls;
   - rack or invalid contacts;
   - median full-loop time, by more than 2 s.

## Secondary comparison: SB vs S0
Does the board alone change anything (scene only)?
- Report identical traces and outcome differences.
- No pass rule.

## Reporting
For every arm, report:
- full loops with Wilson 95% CI;
- failure reasons;
- median and p95 loop time;
- falls and contacts;
- V2 path counts: fallback, arbitration verdicts, and the fit-count distribution.

All failures are reported. A run that crashes is counted as a failure, with its reason.
