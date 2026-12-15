# Stage (a) failures in run5: candidate 13 classes (descriptive)

Source: run5 traces (68 trials; 13 did not reach d1 within the 10 mm gate). Every trial uses library candidate 13 for stage (a), so these 13 are candidate 13's failures in 68 draws (19%). Data: `near_com_run5_summary.json` (stage rows) and the private traces.

## Classes (13 trials)
1. **Grip loss during stage (a), before d1: 6 trials.**
   - 5 during the a_pull segment, at pull 0.009 to 0.075 m, which is near the start of the pull.
   - 1 during a_lift (pull about −0.010 m).
   - Digit loads at the loss: 3 trials with thumb 0 and index 0 (contact lost entirely: 83-48076 c80 seed 353, 83-48076 c120 seed 516, and 46610-c80 seed 106 has thumb 28 N with index 0). The other 3 keep opposition at the loss (thumb 1 to 4 N with middle or index 0.4 to 3.5 N).
   - All 6 show closure-referenced drift of 20 mm (the loss criterion) at the loss.
2. **Stopped at the stage-(a) gate edge (0.344 to 0.350 m, 0.5 to 6 mm short of d1 − 10 mm), no loss in stage (a): 7 trials.**
   - 6 continued into the d stage and then lost (d_pull at 0.27 to 0.64 m, or e_hold at 0.85 m).
   - 1 (46610-c80 seed 516) continued and ended at 0.8485 m, short of 0.855 m, without a loss.
   - These are not grip failures in stage (a). They are the gate edge the pre-registration already flagged.

## Notes
- The stage (a) trials are all the same grasp, so the class rates are per draw, not per candidate.
- Descriptive only. The thresholds are the pre-registered internal diagnostics.
