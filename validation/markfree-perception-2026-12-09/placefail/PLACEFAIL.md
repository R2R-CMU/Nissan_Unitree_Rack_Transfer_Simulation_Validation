# Where placements fail (gh cohort, 32 orders) - 2026-12-09
`phases.py`: part angle to the goal attitude and position offset at the end of each phase, misplaced
(stop = placement_unverified_by_camera, truth: not within 50 mm / 20 deg) v accepted. Offsets are taken relative to
the accepted orders' final offset (my goal point carries a constant frame offset; angles are absolute).
| family | n fail / acc | insert deg (fail/acc) | lower | open | withdraw | displacement from a good seat, median (end of lower / open / withdraw) |
|---|---|---|---|---|---|---|
| back door | 55 / 71 | 13 / 10 | 23 / 8 | 31 / 4 | 53 / 4 | 47 / 42 / 61 mm, part ~25 mm HIGH and 20 mm short at lower |
| pillar | 20 / 113 | 14 / 9 | 21 / 8 | 36 / 3 | 54 / 2 | 74 / 81 / 86 mm, part ~57 mm HIGH at lower |
| hatch | 32 / 99 | 2 / 2 | 2 / 3 | 13 / 5 | 62 / 4 | 16 / 39 / 648 mm: dragged out by the hand on withdraw |
Reading:
- Hatch: seats correctly; it goes wrong when the hand opens (shifts ~34 mm sideways) and especially on withdrawal,
  where in more than half of the failures the hand carries the part out of the pocket (hundreds of mm).
- Back door and pillar: already wrong at the end of 'lower': the part sits high (on the saddle/lip, not in the
  seat) and tilted; release and withdrawal then let it tip further.
Next: contacts during open/withdraw (contacts.py), then targeted fixes in a new fork with lane runs.

## Already studied (found after this readout)
`stock-rack-holdout/dec04-hatch-withdraw` (2026-12-04) has the full mechanism study for hatches and back doors:
the hatch is pulled out by the opening fingers (base of the middle finger), ceiling for a fix about 7-10 of 80
hatch placements; the "press the hand into the pocket while opening" candidate (`stock-openfollow-gs`, 25 mm) was
piloted and NOT passed (unaided 24 v 28 of 36). Back doors: lost doors are released high (robot's own hand error;
`dec03-backdoor-release`). A 12 mm press variant (`onboard-frozen-stock-hatchpress-gx`) was drafted on 12-09 and
abandoned unrun as a repeat of a failed idea (folder left in place, ~unused; safe to delete).
