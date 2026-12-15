# Observability refusal, S20 seed 5431 (gate 1 confirm-100, profile stick)

Simulation only. Evaluator-side analysis. Ground truth is used only for scoring, never by the policy. Numbers and run IDs only: `obs-refusal-5431.json`. Policy code is unchanged (run revision cecb999, analysis checkout afc174d3).

## Answers

1. **Refusal correct?** Reproduced in the original run and in two reruns, all with reason "observability refused: half-surface fits disagree" and split 11.41 mm. The replay of recorded inputs is exact (651/651 ticks). Scored against sim truth in the camera frame, the final full fit is 5.38 mm / 1.15 deg (inside 10 mm / 5 deg). The low-y half is 3.46 mm / 0.41 deg. The high-y half is 14.65 mm / 4.82 deg (outside the gate). The split of 11.41 mm exceeds the 8 mm threshold. The check refused a full estimate that was inside the gate, because one half-fit was out. In pass 1 (no wall band) the split was 8.71 mm and the full fit was 3.01 mm / 2.72 deg.
2. **Independent of clearance flag?** Yes. With `TRIM_INDEX_CLEAR_DEV` unset, the run refuses identically at 0.651 s. The bus controls, sensor stream, trajectory and event list are bit-identical to the flag-on run and to the original.
3. **Base rate.** Trials that ran the split check: 1 refusal in 783 (Wilson 95% 0.02% to 0.72%). Stick: 1/637 (0.03% to 0.88%). Release: 0/146. Stick S20: 1/16. Confirm-100: 1/100, with 7 other trials between 6.5 and 8 mm. Passing confirm trials have split max 7.84 mm and median 3.35 mm. Copies made for this study are excluded.
4. **Why do the fits disagree?** Not the depth noise draw: the docked frame is a noiseless render. Not the rack edge or walls: removing the 2 cm wall band makes the split worse (8.71 to 11.41 mm). Not hand contamination: 0 of 8880 mask points lie more than 5 mm from the true part surface. The right fingers do cover the lower right of the slot ROI in the head image. The disagreement is mostly lateral in the image (-11.2 of 11.4 mm), with 4.5 deg of rotation. The split is sensitive to tiny perturbations: camera jitter of 1e-6 to 1e-5 m moves it between about 3 and 12.6 mm. The decision therefore depends on which local fit minimum is reached. Part placement is typical for the S20 confirm trials.
5. **Recovery.** No vision-refusal recovery exists. The engine has a single recapture channel (one tick after a request). The policy requests it only for index-pad retry. A vision refusal ends the trial at once. Per-look compute is 1.7 to 3.3 s (median). On the recorded frame with jitter, refusal is 15/50 at 1e-6 m and 6/50 at 1e-5 m (21% pooled). Accepted looks are within 6.0 mm and 2.9 deg. The real end-of-trial frame, one tick later, registers at split 6.64 mm with 4.89 mm / 0.98 deg. A kinematic waist-yaw/pitch teleport (not an executed motion; 9 views, clean and noisy) registered in all views, with final error up to 6.3 mm. Motion time for a waist move was not simulated.

## Recommended Amendment 8 (design only, not implemented)

- Trigger only on "observability refused: half-surface fits disagree". Other refusals are unchanged.
- Re-look at most twice. Each re-look uses the next frame or a small waist change (yaw +/-3 deg, pitch +/-4 deg). Reuse the existing recapture channel, extended to vision refusals.
- Keep every gate unchanged, including the 8 mm split. Do not loosen the threshold. Each look must pass all existing checks on its own.
- Log every look. Stop after the second refusal.
- Before adopting: measure the waist move time in sim, and measure the effect on the 100 confirm seeds. Passing trials are unchanged on the first look. Compare the real re-look rate against the independence estimate (0.21 squared, 4.4%), since looks on one scene are correlated.
- Also consider a stability check on the half-fits (for example, a multi-start that shares a fixed seed) to address the basin sensitivity. That needs its own development run.

## Caveats

- An early sweep used the wrong nominal base (`motion.dock_qpos` rather than the policy's `observe_qpos`). Its numbers are not cited.
- One sweep wrote a file into the workcell root by mistake. It was moved out, and `SHA256SUMS` still verifies.
- Confirm-trial truth uses the trajectory sample at 0.64 s, not the final state, because later states differ for trials that continued.
