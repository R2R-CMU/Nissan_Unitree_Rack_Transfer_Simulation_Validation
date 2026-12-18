# Amendment 4f: slot-specific 4e calibrations for S19 and S24 (dev, 14 December 2026)

Rule: the in-force Amendment 4f rule of commit 746346bc (K = 5, W = 0.5 s, M = 3, S = 10.5 mm), applied through `trimstack/inhand_filter.py` to the per-frame estimates. Truth is used only for the 5 mm / 3° gate. Dev draws 5000 to 5009.

What differs from row (c): (c) reused the S13 calibration for S19 and S24. Here each slot's calibration is run on its own dock posture (`handeye_sim.simulate_board` with the slot's `observe_qpos`), with the same 4e QA and inflation rules. Every calibration passed the leave-one-pose-out QA on the first attempt (0 retries, 10 of 10 per slot). Inflation was 1.00 on all draws.

Result: zero issued estimates out of gate, on all 20 slot-draws. The per-frame estimates had 0 to 2 raw out-of-gate frames per draw, and the filter removed all of them from the issued stream. Availability was 93 to 97 % (65 to 68 of 70 hold frames). Latency from the first hold frame to the first issued estimate was measured per draw in the JSON.

Side by side with the reused calibration (c): availability differed by at most 2 frames per draw, and the zero-out-of-gate verdict agrees on every draw. So the reuse did not change the verdict for these two slots under this rule.

Limits. This is simulation only. The calibration and the slot postures are simulated, not measured on the robot. The 4e calibration error is not independent of the 4e QA, and the leave-one-out check cannot see a bias shared across poses (Amendment 4f addendum). These results therefore do not give a calibration route for S19 or S24 on the robot. The S13 row (a) under the same rule has one issued out-of-gate estimate (draw 5005), so this slot-specific pass is not a claim for S13.

Files: `4f_slot_cal_eval_20261214.json` (per-draw table, both rows, and the calibration QA per draw).
