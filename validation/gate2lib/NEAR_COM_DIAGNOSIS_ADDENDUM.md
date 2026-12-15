# Near-CoM study run3: diagnosis (descriptive, dev, no new rule)

Source: run3 (driver `5e9d3bc7`, seeds 101 and 928). Diagnostic replay (`run5`) reproduced all 30 run3 trials exactly (pull, pass, loss, hold drift, stage records), so the logged forces are those of run3. Read-only contact logging added, no physics or driver change. Data: `diag_run3.json` (scalars, no coordinates). Raw traces and contact logs stay in the private store.

Note: the `passed` flags use the pre-registered rule. The loss labels use the `regrasp_bench` lost criterion (closure-referenced drift > 20 mm or > 0.2 rad).

## 1. Stage (d) losses (19): classification over the 200 ms before loss

Rules, applied in order: (i) hand or palm contact > 0.5 N with the rack or part in the window; (ii) shelf friction on the part (measured tangential) > grip tangential capacity Σ μ_pad N_digit, with μ_pad = 1.7; (iii) rotation about the centroid pinch axis ≥ 70% of the rotation change over the window; (iv) other.

- **Roll within pinch: 13.** Shelf friction is always below the grip capacity. The part rotated about its long axis, and the 0.2 rad criterion fired at 11.5–12.2° in 12 of these 13. The exception is 114009-c42/928, which fired on translation (21 mm, rotation 6°).
- **Palm–part contact: 6** (no hand–rack contact in the window). The wrist link (`right_wrist_yaw_link`, geom 131) carried 9–15 N against the trim as the part rolled into it. Whether the palm contact causes the roll or follows it cannot be separated from these data.
- **Shelf drag exceeding grip: 0.** Shelf normal was 2–24 N, which is above the part's 2.3 N weight. The part is still supported by the shelf until about 0.82 m, and the shelf is loaded in its rear, not dragged. Shelf friction (1–16 N) stays below grip capacity (8–72 N) in every case.
- **Other: 0.**
- **Relative slip at loss:** hand–part translation changed by < 3 mm over the 200 ms window in 17 of 19 losses. The loss is rotational, not slip.

Caveat: the loss label is set by the 0.2 rad criterion. A part rolled to about 12° may still be physically held. Whether these trials were really dropping is not established here.

## 2. Why deeper closure helps on 83-48076

- **Contact locations are identical across c42, c80 and c120.** The static contacts are the same for all three: thumb at the part's leading end and index at about the centre of mass. Only the commanded closure changes. The summed close-minus-open joint angle is 1.02, 1.15 and 1.27 rad.
- **Digit forces rise with depth (mean over the d stage, before loss or end):** c42 about 3–5 N thumb, 2–4 N index; c80 about 5–8 N thumb, 4–5 N index; c120 about 12 N thumb, 8–9 N index.
- **Shelf normal rises with depth** (c42 about 2 N, c120 about 3–7 N), and grip tangential capacity rises from about 8–14 N to 34–37 N.
- **Result:** the roll fraction stays at about 0.97 for all three depths. What changes is how far the part rolls before the criterion fires. Only c80 (seed 101, lost at 0.62 m) and c120 (seeds 101 and 928, lost at 0.65 m, or passed) reach the full pull. c42 loses at 0.56–0.59 m.
- **Comparison with other base grasps at c120:** 28971-c120 closes less (summed 0.66 rad, versus 1.27 for 83-48076-c120). It has higher digit forces (about 14 and 13 N) but fires the roll criterion earlier, at 0.51 m. Its own deeper closure does not carry the same benefit. The depth comparison is therefore within a base grasp. The commanded closure sums are not comparable across bases.

## 3. Flags: 29 of 30 trials

Counts are trials with the flag at any stage (Trace flags):

- **rack: 18 trials.** These are hand–world contacts. They are almost all at the near-CoM grasp stage (c), where the index and middle fingers and the wrist press the rack lip: index_0 (geom 145) up to 44 N in c_approach2, 93 N in c_confirm, and 91 N in c_close; middle_0 (geom 140) up to 131 N in c_close; and the wrist (geom 131) up to 162 N in c_transit_x. The large forces are consistent with the fingers reaching into the mouth plane. The mouth check (1 of 30 trials fully outside) matches this: contacts reach 0.8–1.7 cm inside the mouth.
- **palm: 19 trials.** Wrist–part contacts, mostly in stage (d) at 5–25 N (11 trials), and in c_close (4 trials).
- **floor: 9 trials.** All in stage (d), at 66–100 N. These follow the loss, so they are consequences, not causes.
- **lost: 24 trials** (the criterion itself).
- Part–shelf contacts (S_shelf1, S_divider, S_back, S_header, S_cheek) are not flagged. They are the expected support.

## 4. Stage (a) failures to reach d1 (8 of 30)

- **Four losses in the first 0.06 m of the pull** (candidate 13, the library grasp): 83-48076-c80/928 (stopped at 0.045 m), 28971-c42... in fact 28971/101 (0.059 m), 46610-c120/928 (0.14 m), and 114009/101 (−0.004 m). In each, the hand lost the part before the pull started: digit forces 1–4 N, opposition 0.1–0.4, translational drift 200–350 mm. These are real grip failures of candidate 13 in these draws.
- **Four short stops at 0.345–0.350 m**, 0.5–5 mm under the 0.35 m gate: 28971-c120/101, 46610-c42/928, 114009-c42/101 and 114009/928. All held with opposition ≥ 0.99 and small drift. These are gate-edge cases (the 10 mm gate), not grip failures.

## Not claimed

- The mechanism of roll within the pinch is not identified. It is observed (roll fraction 0.7–0.98) and not explained.
- No candidate is validated. The thresholds are the pre-registered internal diagnostics.
- The results are descriptive, on dev seeds 101 and 928.
