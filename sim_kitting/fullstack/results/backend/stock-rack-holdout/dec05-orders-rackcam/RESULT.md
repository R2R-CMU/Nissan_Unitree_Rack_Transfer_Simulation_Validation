# Result: `dec05-orders-rackcam` (registered `protocol.json`, checksums in `registered.sha256` verified; no pass bar, adopts nothing)

16 continuous 15-part orders of the adopted controller `stock-posture3-gh` on 2026-12-05, all completed (return code 0).
Read with `read.py` (`result.txt`). Unaided = accepted without the robot requesting help and without operator
intervention.

**1. Rack cameras instead of the wrist camera (profile `head-rack-rgbd`), same 8 seeds, same day:**

| seed | full (head + wrist) | rack cameras (head + rack, no wrist) |
|---|---|---|
| 805464039 | 8 | 4 |
| 1892103298 | 9 | 7 |
| 1925061810 | 6 | 8 |
| 1942839293 | 9 | 8 |
| 2113781293 | 6 | 9 |
| 3540767296 | 11 | 1 (order ended at part 4: `sensor_execution_timeout`) |
| 3585438031 | 9 | 6 |
| 3634087648 | 6 | 6 |
| **mean** | **8.0** | **6.1** |

Rack cameras placed fewer: mean -1.9 unaided parts per order (worse on 5 seeds, better on 2, equal on 1). One
rack-camera order ended at its fourth part; without that seed the difference is -0.7, within what 8 orders can
resolve. Stops over the 8 orders (full v rack cameras): `orientation_unobserved` (the in-hand orientation check
before insertion) 3 v 14; `placement_unverified_by_camera` 31 v 20 (fewer, on fewer attempted parts: 12 parts were
never attempted); back doors unaided 16 v 13 of 40. With dev order 1010434453 (11 v 5) the same direction.

What it shows: this profile's rack cameras watch the **destination pocket only**; they are used for the release
check. The checks that need a view of the part in the hand or at the supply rack read the wrist camera when it is
fitted, and otherwise only the head camera: `orientation_unobserved` 14 v 3, `source_observation_missing` 4 v 0,
`lift_unverified_by_camera` 2 v 0. The head-camera-only arm of `../dec05-orders-baseline` has the same counts (14, 4,
2) and a similar level (6.4 v 6.1 unaided per order, different seeds). Losses at these checks are spread over all three
part families and most sources. So **destination-pocket cameras add nothing measurable over the head camera alone;
the loss without the wrist camera comes from checks this profile has no camera for.** This does not test the agreed
rack-camera plan as a whole (cameras at the supply rack for the pick, or one that sees the held part before
insertion). With this controller, keep the wrist camera.

`sensor_execution_timeout` (the order that ended at its fourth part) is a simulated-time limit (`onboard_control.py`:
more than 120 s of simulated time on one part), not a wall-clock or machine-load effect.

**2. Seed dependence (12 repeat pairs: these 8 + the 4 in `../dec05-orders-baseline`).** First run (Dec 3/4) v rerun
(Dec 5), same code and seed: correlation 0.07 (95% interval about -0.5 to 0.6 with 12 pairs), mean absolute change
2.0 parts, sd of first runs 2.15. **No pairing detected:** plan order comparisons with the unpaired sample sizes in
`../dec04-hatch-withdraw/resolution.txt`.

**3. The adopted controller's level:** the 8 full-profile reruns average 8.0 unaided (the same seeds' first runs 7.5).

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
