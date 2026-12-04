# Hatch losses at withdraw (adopted controller `stock-posture3-gh`; diagnosis, scorer-side; 2026-12-04 01:08 EST)

In the 16 adopted-controller orders hatches (upper hatch finisher, D06-D10) were placed unaided 48 of 80; 17 losses
end with `placement_unverified_by_camera` after the hand opened at the destination (`gh-where.json` in
`../dec03-s11-pillar-drag/mechanism`). Per placement that reached withdraw (66: 48 placed, 18 lost;
`mechanism/hw2.py`, `hw2.txt`, `hw2.json`; `hw.py`/`hw.txt` are a first pass whose cell index was off by one):

| | placed (48) | lost (18) |
|---|---|---|
| part height above its cell at hand-open, median (settled parts rest at about +19 mm) | +26 mm | +31 mm |
| hand open at the first withdraw tick (sum of finger joint angles) | 0.00 rad | 0.00 rad |
| a finger or the wrist touching the part on the last tick of 'open' | 13 | 8 |
| robot contact with the part at any time in withdraw | 22 | 12 |
| part moved more than 20 mm during withdraw | 11 | 14 |
| part ended on the floor (moved > 0.8 m) | 0 | 5 |

- The fingers are fully open before the robot backs away in every placement, so this is not an early pull.
- Contact at the start of withdraw is common in placed hatches too (27%); what differs is the dose. All 5 hatches
  that fell had a finger link (mostly the base of the middle finger) on the part from the first withdraw tick (4 of
  them already on the last tick of 'open'), and were
  carried out by the level back-out that the controller already uses for flange-grasped hatches
  (`physics.py` ~605-625: hand still while opening, then 120 mm level, then rise).
- Lost hatches were released a little higher (median +31 v +26 mm); 5 of the 18 were not touched in withdraw and
  were lost with small displacement (14-24 mm) and large tilt; that group looks like a release/seating problem
  (as found for back doors), not a withdraw problem.
- Ceiling for a withdraw-side fix: about 9 of 80 hatch placements in these orders.

Not yet done: the same readout for back doors and pillars (37 and 9 lost in withdraw); hatch lane test bed check;
a candidate. Any candidate will be judged first on contact share and part displacement in withdraw (signal in
every run), with placement as non-inferiority, interleaved, and a guard on the other families.
