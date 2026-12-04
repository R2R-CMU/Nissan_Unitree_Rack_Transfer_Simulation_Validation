# Where the time goes: adopted controller `stock-posture3-gh`, 16 registered orders (2026-12-04; scorer-side)

`budget.py` / `budget.txt`: simulated seconds per controller phase. `walk.py` / `walk.txt`: true base motion during the
walking phases.

- A 15-part order takes a median 766 s simulated (711-784): about 51 s per part attempted, 90.5 s per unaided
  placement (134 of 240).
- Walking is about half: to the supply rack 170 s per order (22%), carrying 138 s (18%), backing out to the aisle
  62 s (8%). Then turning the part in the hand 52 s, inserting 49 s, extracting 49 s, entering the shelf 45 s,
  withdrawing 39 s; every other phase is 25 s or less. Lost parts take about as long as placed ones up to release.
- Walking is slow mostly near the end of each leg:

| leg (per visit) | time | path (start to end) | moving > 0.15 m/s | last 0.3 m before the stop | mean speed |
|---|---|---|---|---|---|
| to the supply rack (empty) | 11.3 s | 1.61 m (1.21) | 4.6 s | 3.3 s | 0.14 m/s |
| carry | 9.7 s | 1.86 m (1.39) | 6.1 s | 3.8 s | 0.19 m/s |
| back out to the aisle | 4.4 s | 0.50 m (0.21) | 1.1 s | 4.0 s | 0.11 m/s |

- Correction (the first version of this file said docking takes about 11 s per part and the aisle back-out is
  nearly all settling; neither was measured correctly): covering 0.3 m at each leg's own cruise speed already takes
  1-2 s, and the aisle back-out's whole net move is 0.21 m, so "last 0.3 m" counts almost all of it.
- **The walking legs are turn-limited** (`legs.py`, `legs.txt`). Every walk to the supply rack and every carry turns
  the robot about 90 deg (median 92 and 91 deg); the robot turns at 0.18 rad/s or more for a median 5.6 s and 4.8 s of
  those legs, and each leg takes 4.0-4.7 s longer than its path at its own cruise speed (0.25 and 0.32 m/s). The empty
  walk's turn rate is capped at 0.22 rad/s, with planar speed cut to 60% while turning faster than 0.12 rad/s
  (`calm_empty_walk`, added because faster empty walks leaned back and ran away in earlier orders); a 90 deg turn at
  that cap takes about 7 s.
- The aisle back-out cannot end before 2.2 s (it also waits for the navigator's docking check); median 3.6 s, 90th
  percentile 7.3 s, longest 15.3 s. Recoverable at most about 1.4 s per part (about 20 s per order, 3%), more in the tail.

Speed is the second priority after reliability. The largest lever is the turn on each walking leg, which sits behind
a stability cap; any change there should first pass the walker-fault harness (`nov29-top-row-entry/walk_pilot.py`)
and then an order test with seconds per part as the primary and walker faults, pelvis tilt and
`source_observation_missing` as guards fixed in advance (eight orders per arm cannot resolve placement changes;
`../dec04-hatch-withdraw/resolution.txt`). Nothing built yet.
