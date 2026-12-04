# Pilot result: `stock-uniformleg-gq` v adopted `stock-posture3-gh`, S11 single transfers, seeds 411-422 (2026-12-03 22:18 EST)

**Verdict: did NOT pass the registered bar (criteria 1 and 3). Not adopted on this pilot; a fresh confirmation is
registered in PROTOCOL.md Amendment 4.** Independent review before runs; no bug found.

| | control gh | candidate gq | bar | met |
|---|---|---|---|---|
| 1. rotation in hand > 45 deg (last trace sample) | 10 of 12 | 3 of 12 | <= 2 and 3 fewer | no (by one) |
| 2. placed unaided | 2 of 12 | 7 of 12 | >= control + 3 | yes |
| 3. no stop type absent from the control | | insert_not_completed (415), placement_unverified_by_camera (417) | | no |
| 4. median carry duration | 17.2 s | 14.7 s | at most +5 s | yes |
| Pillar's deepest point into the supply rack, first 6 s (median) | +68 mm | +39 mm | | |
| Max pelvis travel toward the rack, first 6 s (median, range) | +98 (66..156) mm | +78 (7..183) mm | | |

Seeds 411-422 also served gp; the control was seen before both candidates.

Post hoc (selected after the result; read with care):
- In gq, the placed runs reached a median depth of +30 mm into the rack (-1..+57) and the lost ones +66 mm (+38..+74).
  Pelvis travel fell less than pillar depth, so "the walk no longer tilts into the rack" is not shown. What is
  shown is that the pillar went less deep and turned less.
- The two criterion-3 stops (415, 417) came after a carry with 25-31 deg rotation, i.e. the pillar survived the
  carry and was lost at insertion. The same two stop types end 3 of the 8 part-7 placements that survived the carry
  in the 16 adopted-controller orders (`../mechanism/gh-where.json`: 5 of 8 placed). In gq lanes, 7 of 9 that
  survived the carry were placed. Criterion 3 as worded confounds "a new failure" with "got further".
Files: `rotation-gq.txt`, `depth-gq.txt`, `carrydur.py`, `carrydur.txt`, `../source/uniformleg-gq-vs-posture3-gh.patch`.
