# Nov 29 evening: reach, gaze, receiving inserts and top-row entry (interim record)

Status at 2026-11-30 00:30 EST. The holdout, the reach comparison and the shipments are final; see `SCORECARD.md`,
`results.json` and `results-table.md`. Nothing here is a Nissan acceptance result:
parts, racks, inserts, tags and part markings are team proxies, sensors are idealized (no encoder/IMU noise, zero camera
latency), and the workstation was shared, so wall-clock times are not clean.

## Studies and the cohort source each one used

Each cohort's source is stored as a patch against `stock-noparttag-bb` plus a SHA-256 manifest of the whole tree, in the
study's `source/` folder. `protocol.json` is the preregistration; `registered.sha256` fixes it; `launches*.jsonl` lists
every launch; `AMENDMENT-1.md` records early stops.

| Study | Control → candidate | State |
|---|---|---|
| `nov29-arm-slew` | `stock-noparttag-bb` → `stock-armrate-bs` (joint-rate limit on arm commands) | Candidate stopped for cause after 8 runs: 0/8 seated, 5 drops. Control completed 30. |
| `nov29-whole-body-reach` | `stock-noparttag-bb` → `stock-wbreach-bt` (waist + arm local IK) | Complete, 30 per arm: control 3/30 seated, 15 drops; candidate 5/30 seated (4 unaided), 10 drops. |
| `nov29-held-load-gaze` | `stock-wbreach2-bu` → `stock-wbgaze-bv` (torso gaze at the held part) | Stopped for cause at 8 per arm (cohorts superseded). |
| `nov29-full-receiving-inserts` | `stock-wbgaze-bv` → `stock-fullinserts-bw` (inserts in all 15 pockets) | Stopped for cause at 8 / 7 runs. `settle-test.txt`: pilot rack holds the scored pose in 7 of 15 pockets, full inserts in 15 of 15. |
| `nov29-top-row-entry` | development pilots only (`stock-toprow-bx`, `stock-toprow2-by`, `stock-placegaze-bz`) | Disclosed pilots on throwaway seeds, `pilots.jsonl` (also `stock-doorgrip-ca`, `stock-handtrim-cb`). Not holdout evidence. |
| `nov29-stacked-holdout` | `stock-noparttag-bb` → `stock-placegaze-bz` (all of the above stacked) | Complete, 30 per arm: control 1/30 seated, 11 drops; candidate 5/30 seated (5 unaided), 14 drops. Not a statistically reliable difference. |
| `nov29-stacked-shipments` | same arms, continuous 15-part orders, 3 seeds | Complete: each arm seated 2 of 45 requested parts; every order stopped at part 1 or 2. |

## What the evidence supports so far

- The arm-only IK was asked for hand poses beyond reach on the top and bottom shelves; the waist + arm solver removed
  losses at the source rack but did not, by itself, raise seated placements by a measurable amount.
- Held parts were cropped at the corner of the head image during load checks; a torso gaze servo passed those checks in pilots.
- The pilot rack cannot hold the scored seated pose in 8 of 15 destination pockets, independent of the robot.
- Open problems: hatch and back-door parts are lost at insertion or release (in the traced case the part stayed ~47 mm
  above its seat and came back out with the hand); the torso-fixed head camera cannot confirm a top-row placement; any
  robot help request ends a continuous order.
