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

What it shows: the rack cameras do not replace what the wrist camera does before insertion. The in-hand orientation
check fails 14 v 3 times without the wrist camera, as in the head-camera-only arm of `../dec05-orders-baseline`
(14 v 3). The rack cameras watch the pocket, not the part in the hand. **Keep the wrist camera with this
controller.** Dropping it would need the in-hand orientation check to work from the head camera, or a camera that
sees the held part (for example at the destination rack's approach).

**2. Seed dependence (12 repeat pairs: these 8 + the 4 in `../dec05-orders-baseline`).** First run (Dec 3/4) v rerun
(Dec 5), same code and seed: correlation 0.07, mean absolute change 2.0 parts, sd of first runs 2.15. **An order's
seed does not predict its result.** Two runs of one seed differ about as much as two different seeds. Same-seed
pairing does not sharpen order comparisons; the unpaired sample sizes in `../dec04-hatch-withdraw/resolution.txt`
stand.

**3. The adopted controller's level:** the 8 full-profile reruns average 8.0 unaided (the same seeds' first runs 7.5).
