# S11 pillar drag (2026-12-03 evening; adopted controller `stock-posture3-gh`; diagnosis, scorer-side)

## Failure budget of the adopted controller (`mechanism/where.py`, `gh-where.json`; 16 orders on disk, 240 parts)
134 of 240 placed unaided. By position (`mechanism/slip.txt` and the per-part table in this README's history):
top-row back doors D01/D03/D05 3/16 each (studied in `../dec03-backdoor-release`), part 7 (S11 pillar -> D11)
5/16, hatches D07/D09/D10 8-9/16, the rest 11-14/16. Part 7 fails mostly one way: 8 of 16 orders stop with
`load_observation_missing` in the carry phase at the destination (the head camera cannot match the held pillar),
the robot gives the part up and it falls.

## Mechanism
1. **The pillar has turned in the hand.** Rotation of the part in the grasp frame from the start to the end of the
   carry: part 7 median 48.6 deg, over 45 deg in 8 of 16 orders, every one of the 8 failures (60-63 deg; 30-45
   mm shift); every other position over 45 deg in at most 1 of 16 (`slip.py`). Relative to the end of the grasp,
   failures end the carry at 83-93 deg, successes at 32-51 deg (`slip7.py`, `trace7.py`). The head camera's held-part
   fit starts from the expected in-hand pose, so a pillar turned by about 90 deg is not recognised.
2. **It turns while being dragged along the source rack.** In the failures the pillar touches the source cart
   (shelves and dividers of cells 6-15) for 5-12 s of the carry while its rotation climbs to about 90 deg; in the
   successes contact ends within 1-3 s and the rotation stays at 32-45 deg (`trace7.txt`).
3. **Why only S11.** At carry start every pillar is clear of the source rack (deepest point 30-55 mm outside the
   mouth, `depth.txt`). During the first 6 s of carry the S11 pillar goes a median 70 mm into the rack (14-115 mm);
   other pillars stay outside (median -55 to +4 mm). S11 is the end pocket farthest from the corner the robot walks
   to: the pelvis moves 0.4-0.7 m sideways along the rack front, 0.07-0.17 m TOWARD the rack, and turns 13-35 deg
   toward the destination at the same time (`depth7.txt`). The navigator's first stop when leaving a rack is only
   0.29 m out from the rack face (`compact_navigation.py` ~143) and it starts the turn toward the destination's
   heading immediately (heading command from the first tick).

## Lanes and candidates
- Single transfers from S11 on the adopted controller reproduce the loss without rack fill: 5 of 20 placed (seeds
  401-408: 3 of 8; 411-422: 2 of 12); 14 stops `load_observation_missing` (2 with a camera timeout), 1 sensor
  timeout; rotation in the hand over 45 deg in every loss (`mechanism/trace7l.txt`, `control-411-422-rotation.txt`).
- First candidate `stock-srcexit-go` (back straight out to 0.45 m before the route) was **rejected in review and
  never run** (it mixed the destination heading with the supply-rack position during the exit). Patch kept in
  `source/` for the record.
- The review found that the onboard controller does not reset its measured-velocity filter when the navigation
  frame changes; recorded leg commands show the damping term spiking at every carry start (`mechanism/flip.txt`).
  Candidate `stock-framereset-gp` reset it and **failed** (`pilot/RESULT-gp.md`: 2 v 2 of 12 placed; the pelvis went
  further toward the rack). The spike is real but not the push.
- Candidate `stock-uniformleg-gq` scales the loaded departure speed as a whole instead of clipping each body axis
  (the per-axis clip tilts the walk into the rack while the robot turns). Pilot: 7 v 2 of 12 placed, over-45-deg
  rotation 3 v 10, pillar depth into the rack +39 v +68 mm; it **missed the registered bar** by one on rotation
  and on a stop-type criterion (`pilot/RESULT-gq.md`). Registered confirmation on fresh seeds 431-454 **passed**
  (placed 13 v 7 of 24, rotation > 45 deg 5 v 17; `pilot/confirm/RESULT.md`). Registered guard lanes on other
  sources **failed** (S01 6 v 2 unaided after the 2026-12-05 recount, first read 6 v 3; S15 5 v 2 of 6; `pilot/guard/RESULT.md`). Post hoc at S01 the option changes the
  carry's path and the load trim the robot brings into insertion (no overlap between arms). Not adopted; no orders
  study registered (draft in `../dec03-orders-uniform-departure`).
- Candidate `stock-pathleg-gr` keeps the route's cross-track correction (split along/across the route segment).
  Registered test (Amendment 6, 168 runs): pillar over 45 deg in the hand 0 v 8 of 24 at S11, but placed 19 v 17
  (bar +6) and guard 38 v 42 of 60 as first read, 37 v 35 unaided after the 2026-12-05 recount (`pilot/unaided-recount.txt`): **not passed** (`pilot/a6/RESULT.md`). A rerun shows the control's
  71% belongs to that batch, not its seeds (same seeds rerun: 3 of 12; `pilot/a6/diag.txt`); single transfers are
  not reproducible run to run, so only interleaved comparisons within a batch count. The in-hand rotation is fixed;
  a placement gain is not shown.
