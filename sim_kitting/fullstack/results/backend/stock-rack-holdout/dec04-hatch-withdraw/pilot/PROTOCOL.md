# Registered protocol: `stock-openfollow-gs` against `stock-posture3-gh` (hatch release)

Registered before any run below. Preconditions as found: the control test bed (`lanes/ctl.sh`, 22 of 30 done)
shows the outward pull in single transfers at a lower rate than orders (3 of 21 moved outward > 20 mm; orders 15 of
66); the candidate passed review (one fix applied: the follow is added outside `_move_hand`'s blend); two
development runs (`lanes/dev.sh`, seeds 691-692, not part of this test) showed the hand reaching 13-18 mm deeper
and hand-rack contact within the control range. Source patch: `../source/openfollow-gs.patch`.

- Arms: adopted `stock-posture3-gh` (control) v `stock-openfollow-gs` (hand moves 25 mm into the pocket while the
  flange-grasp fingers open; withdraw starts from there). Hatches only.
- Transfers: sources S03, S06, S09; seeds 621-632 each; 36 per arm; control and candidate interleaved on two GPU
  leases (same seed run back to back on the same lease).
- Primary (per placement that reaches 'open'): the part's outward displacement during 'open' (target-local depth,
  first to last 'open' tick; read with `../mechanism/lanedisp.py`). Pass: candidate median outward displacement smaller
  than control's by at least 5 mm, and the count of placements moving outward > 20 mm not higher.
- Non-inferiority on outcome: unaided placed, candidate >= control - 2 (of 36).
- Guard if passed: order-level test in a separate registered protocol.
- Runs that do not reach 'open' count for the outcome only. All runs reported, including crashes. No reruns of individual seeds.
- Runner: `../lanes/pair.sh` (per seed and source: control, then candidate, same lease).
