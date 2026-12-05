# Result: `dec05-orders-baseline` (registered `protocol.json`, checksum in `registered.sha256`; no pass bar, adopts nothing)

16 continuous 15-part orders of the adopted controller `stock-posture3-gh` on 2026-12-05, all completed (return code 0;
`launches-*.jsonl` logs GPU utilisation at each launch, 0-81%). Read with `read.py` (`result.txt`, `stops.txt`).
Unaided = accepted without the robot requesting help and without operator intervention.
(The first version of `read.py` looked for a `help` key that the score files do not have and counted the 4 new
seeds as "earlier"; corrected before anything was reported.)

**1. Seed dependence (four Dec 3 seeds rerun, same code): unresolved.** Unaided 11 -> 9, 10 -> 9, 9 -> 10, 7 -> 9
(mean absolute change 1.5 parts). The reruns came out 9-10 whatever the first run gave; across the four pairs the
correlation is -0.1. Four repeats cannot say whether a seed's result carries over (the earlier paired reads were 0.79
for the shelf-sign study and 0.31 for posture trim, and both used the faulty `help` key; see the correction below).
No change to the sample-size table in `../dec04-hatch-withdraw/resolution.txt`; the recommendation against an order
test for the S11 fix does not depend on it.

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
insertion) 14 times v 3, and on `source_observation_missing` 4 v 0 (`stops.txt`). Removing the wrist camera **without a replacement** costs about 2.6 parts per order with this controller. This
does not test a rack-mounted camera in its place (profile `head-rack-rgbd`).

**Deviation from the protocol (found in review, 2026-12-05):** `run.py` was meant to alternate which arm of a seed
runs first, but with 2 workers the flip follows the pair index, and each worker only receives pairs of one parity.
So worker 0 (lease 1) always ran the full profile first and worker 1 (lease 2) always ran the other arm first. Every
case ran exactly once. Both workers ran concurrently on the same GPU throughout, so run order is unlikely to matter,
but it was not alternated as registered. A future runner should flip on `(k//WORKERS)%2`.

**Sensor replay (run after the batch; `run.py` does not replay):** every order of `dec05-orders-baseline` and
`dec05-orders-rackcam` (32: 16 full profile, 8 head camera only, 8 rack cameras) was replayed from its recorded sensor
inputs with `sim_kitting.fullstack.onboard_replay`, which re-runs the controller on the recorded sensor data alone.
All 32 passed with largest command difference 0.0 (`sensor-replay.json` in each run folder). This is the first
replay of the head-only and rack-camera profiles on `stock-posture3-gh`.
