# Result: `dec05-orders-baseline` (registered `protocol.json`, checksum in `registered.sha256`; no pass bar, adopts nothing)

16 continuous 15-part orders of the adopted controller `stock-posture3-gh` on 2026-12-05, all completed (return code 0;
`launches-*.jsonl` logs GPU utilisation at each launch, 0-81%). Read with `read.py` (`result.txt`, `stops.txt`).
Unaided = accepted without the robot requesting help and without operator intervention.
(The first version of `read.py` looked for a `help` key that the score files do not have and counted the 4 new
seeds as "earlier"; corrected before anything was reported.)

**1. Seed dependence (four Dec 3 seeds rerun, same code):** unaided 11 -> 9, 10 -> 9, 9 -> 10, 7 -> 9 (mean absolute
change 1.5 parts). Across the 16 earlier orders the spread between seeds is sd 1.96. Within-seed repeat sd is about 1.1
(from the four differences), so the seed accounts for roughly two thirds of the order-to-order variance (4 repeats
only; uncertain). Implication for paired order tests: the sd of a same-seed difference is about 1.6 parts per order
against about 2.8 unpaired, so 16 paired orders per arm detect about 18 unaided parts of 240 (80% power, 5%, two-sided),
not 31 as in `../dec04-hatch-withdraw/resolution.txt`. The S11 fix's ceiling (about 8 of 240) is still below that, so
the recommendation against an order test for it stands.

**2. Fresh held-out seeds:** 11, 10, 7, 7 unaided (mean 8.75). Pooled with the 16 earlier orders: 8.45 unaided per
15-part order over 20 orders (56%).

**3. Head camera only (wrist camera removed), same eight seeds:**

| seed | full | head only |
|---|---|---|
| 2499749267 | 9 | 5 |
| 3518014120 | 9 | 8 |
| 1373938591 | 10 | 6 |
| 4091639023 | 9 | 5 |
| 1010434453 | 11 | 6 |
| 1993931242 | 10 | 5 |
| 17780641 | 7 | 8 |
| 935642964 | 7 | 8 |
| **mean** | **9.0** | **6.4** |

Removing the wrist camera cost a mean 2.6 unaided parts per order (6 of 8 orders worse, by 1-5; 2 better, by 1).
Over the 8 orders the head-only arm stopped on `orientation_unobserved` (the in-hand orientation check before
insertion) 14 times v 3, and on `source_observation_missing` 4 v 0 (`stops.txt`). **Keep the wrist camera**; with this controller, fewer cameras means
fewer placements. A sensor-reduction candidate would first need the in-hand orientation check to work from the head
camera.
