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

- Docking (the last 0.3 m of each leg) takes about 11 s per part, roughly a fifth of the part's time. The empty walk
  is capped at 0.20 m/s on purpose (`calm_empty_walk`: faster empty walks leaned back and ran away in earlier orders).
  Backing out to the aisle spends 4.4 s for 0.21 m net, nearly all of it settling at its end point.

Speed is the second priority after reliability; any change here must keep placements (resolution: `../dec04-hatch-withdraw/resolution.txt`).
Candidate directions, not built: let the aisle back-out flow into the next leg without settling at its point; looser
or shorter docking tolerance on legs where the next phase re-measures the rack anyway.
