# Hatch losses at withdraw (adopted controller `stock-posture3-gh`; diagnosis, scorer-side; 2026-12-04 01:08 EST)

**Correction 2026-12-05** (`mechanism/recount.py`; `*-corrected.txt` beside each original output): `hwlane.py`,
`leave.py` and `opendisp.py` decided a lane run was placed with a `help` key the score files do not have, so seven
assisted lane placements (Amendment 6 guard lanes of the adopted controller: five hatch, two back door) were counted
as placed. Lane counts below are corrected (back-door lanes 45 placed / 15 lost, not 47 / 13; hatch lanes 18 / 14,
not 23 / 9). Order rows came from `gh-where.json` (correct fields) and do not change; no conclusion changes. The
pilot (`pilot/`) and test bed lanes had no assisted placements.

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
- ~~Ceiling for a withdraw-side fix: about 9 of 80~~ (withdrawn: from a superseded pass; the unified readout below
  finds only 2 lost hatches leaving their spot in withdraw).

Not yet done: the same readout for back doors and pillars (37 and 9 lost in withdraw); hatch lane test bed check;
a candidate. Any candidate will be judged first on contact share and part displacement in withdraw (signal in
every run), with placement as non-inferiority, interleaved, and a guard on the other families.

## Same readout for the other families (`mechanism/hw3.py`, `hw3-*.txt`)
| | back doors placed (31) | back doors lost (37) | pillars placed (55) | pillars lost (12) |
|---|---|---|---|---|
| height at hand-open, median | +76 mm | +90 mm | +71 mm | +75 mm |
| finger/wrist on the part on the last tick of 'open' | 5 | 18 | 0 | 1 |
| robot contact in withdraw | 19 | 35 | 5 | 2 |
| part moved > 20 mm in withdraw | 13 | 31 | 38 | 10 |
| ended on the floor | 0 | 8 | 0 | 0 |

(Heights are relative to each cell's reference point, so compare within a family only.) Back doors show the same
pattern as hatches, more strongly: the hand is still on the part as withdraw begins in about half of the lost back
doors (18 of 37) against 5 of 31 placed. For back doors the earlier study (`../dec03-backdoor-release`) found that
lost doors are released higher and touch a V plate before the hand opens, so contact at withdraw may be partly a
consequence of a poor release rather than its cause. Pillars are not lost this way.

## Single transfers (first pass, different sampling; superseded by the unified readout below) (`mechanism/hwlane.py`, `lane-*.txt`; adopted-controller lanes already on disk)
- Hatches (sources 3, 6, 9, 12, 15; 32 that reached withdraw): robot contact with the part in withdraw in 7 of 9 lost
  v 3 of 23 placed.
- Back doors (sources 1, 4, 7, 10, 13; 60): 12 of 13 lost v 17 of 47 placed; part moved > 20 mm 7 v 2.
Back doors reproduce in single transfers; hatches mostly do not (no lane hatch fell; finger on the part at the
last open tick 2 of 32 lane runs v 21 of 66 in orders).

## Unified readout: when does the part leave its spot? (`mechanism/leave.py`, `leave.txt`, `leave.json`)
One script for orders and lanes. "Left its spot" = first tick after hand-open where the part is more than 30 mm from
its position at hand-open; "touched" = robot contact with the part in the 0.2 s before. "Outward" = displacement
toward the pocket mouth from hand-open to the end of withdraw.

| | where lost/placed parts left their spot | outward > 20 mm |
|---|---|---|
| hatch, orders, placed (48) | stayed 40; in 'open' touched 6; in withdraw touched 2 | 5 |
| hatch, orders, lost (18) | **in 'open' touched 9**, untouched 1; in withdraw touched 2; later 1; stayed 5 | 9 |
| back door, orders, placed (31) | stayed 22; in 'open' 9 (all moved *deeper*, outward -43..+15 mm) | 0 |
| back door, orders, lost (37) | **in 'open' touched 16**; in withdraw 12 (9 touched); stayed 8 | 12 |
| back door, lanes, lost (15) / placed (45) | in 'open' 8 / 6; in withdraw 4 / 2 | 4 / 0 |

Correction to the sections above: most parts that are lost after release leave their spot **while the fingers
open**, before the robot backs away, not during withdraw. ("Left" uses a 30 mm
threshold that includes the drop on release, and "touched" in 'open' includes the grasp itself; see the per-axis
readout below, which supersedes this paragraph.)

For back doors the controller backs the hand off 25 mm while the fingers open (`physics.py` 'open' branch:
`self.place+[-.025,0,.003]`, by design; hatches with the flange grasp already keep the hand still, after a scorer
trace showed that retreat drags the part 40-55 mm). 

## Per-axis motion during 'open' (`mechanism/opendisp.py`, `opendisp.txt`): hand v part, first to last 'open' tick
Target-local mm, x = into the pocket (negative = outward toward the mouth). Medians.

| | hand x | part x | part moved outward > 20 mm | of those, hand also outward > 20 mm |
|---|---|---|---|---|
| hatch, orders, placed (48) | -1 | +7 | 5 | 0 |
| hatch, orders, lost (18) | -4 | -20 | **10** | **0** |
| back door, orders, placed (31) | -21 | +8 | 0 | - |
| back door, orders, lost (37) | -30 | +4 | 5 | 5 |
| back door, lanes, placed (45) / lost (15) | -10 / -15 | +5 / +7 | 0 / 2 | - / 1 |

Back doors, orders, by release height above the cell reference at hand-open:

| height | placements | placed | part outward > 20 mm in 'open' |
|---|---|---|---|
| under 80 mm | 25 | 20 | 0 |
| 80-90 mm | 21 | 9 | 1 |
| 90-100 mm | 19 | 1 | 4 |
| 100 mm and over | 3 | 1 | 0 |

**Conclusions (replace the earlier ones in this file):**
- **Back doors:** the 25 mm back-off while the fingers open pulls the door out in at most 5 of 37 lost doors in
  orders (and 1 of 15 in lanes). Pooled over pockets, release height goes with the outcome: 20 of 25 seated when released under
  80 mm, 2 of 22 at 90 mm or more. Not stratified by pocket here; the earlier study (item 22) found no height gap
  within a pocket in single transfers, only in orders. See `../dec03-backdoor-release` (lost doors are released high, from the
  robot's error about its own hand). A still-hand release for back doors has a small ceiling; not built.
- **Hatches:** in 10 of 18 lost hatches the part moves outward more than 20 mm while the fingers open and the hand
  does not move (it is commanded still for this grasp). The pull comes from the fingers as they open, or from the
  release state, not from the hand path. Not yet understood; parked.
- The earlier plan to clear the fingers before backing away is superseded: few parts are lost in withdraw itself.

## Hatches: the part moves outward while the fingers open (`mechanism/fingerpull2.py`, `fingerpull2.txt`)
(Supersedes `fingerpull.py`, which counted contacts rather than ticks and classified from a top-three printout.)
Per placement, share of 'open' ticks with the base of the middle finger (`right_hand_middle_0`) touching the part;
the 40% threshold was chosen after seeing the rows.
- On the part for at least 40% of 'open' ticks: 2 of 9 placed; under 40%: 46 of 57 placed.
- Time course (four hooked losses, D06, D08, D08, D09): the part moves outward 20-41 mm exactly while the
  middle-finger joints open (summed angle 1.3 -> 0.02 rad, 0.25-0.65 s into 'open'), with the hand commanded still.
  middle_0 contact is often intermittent during that motion and continues after it, so which finger surface pushes
  is not yet pinned down.
- The part's pose in the hand at the first 'open' tick does not separate hooked from not hooked (grasp frame medians
  within 6 mm, rotation 10.6 v 12.6 deg), so there is no pre-release readout from the grasp. Lost hatches that were not
  hooked sit lower in the hand (z -33 v -18 mm) and more rotated (19.6 v 12.6 deg).
- The ceiling for a fix to the opening motion is at most about 7-10 of 80 hatch placements in these orders.
Test bed: 30 adopted-controller single transfers from S03, S06, S09 (D06, D08, D09 in orders) are running
(`lanes/ctl.sh`, label `stock-posture3-gh-hatchbed`, seeds 601-610).

## Test bed: adopted-controller single transfers from S03, S06, S09 (`lanes/ctl.sh`; `mechanism/hatchbed.txt`)
30 transfers (seeds 601-610): placed 21 of 30; 29 reached hand-open; the part moved outward more than 20 mm while
the fingers opened in 6 of 29 (orders: 15 of 66), median depth change -3.8 mm. The pull occurs in single
transfers at about the orders' rate. Candidate pilot registered in `pilot/PROTOCOL.md`; result in `pilot/RESULT.md`.

## Pilot result: `stock-openfollow-gs` not passed, not adopted (`pilot/RESULT.md`)
Moving the hand 25 mm into the pocket while the fingers open cut pull-outs during 'open' from 12 to 1 of 35/33, but
the median shift was +3.6 mm (bar 5) and unaided placements 24 v 28 (bar: at least 26). Post hoc, 7 of the candidate's 9 lost
hatches had moved out by the end of withdraw; the cause (fingers or a hand push during 'open') was not measured.
Recommendation: park this line; no order-level run (losses after release 9 of 33 v 7 of 35, ceiling about 10 of 80).
Any further variant needs a new tree, new seeds and a new registration; an order-level run is a user decision.

## What our tests can resolve (`resolution.txt`)
- Adopted controller, 16 orders: unaided parts per 15-part order mean 8.4, sd 2.0. Comparing N orders per arm, the
  smallest difference in total unaided parts detectable with 80% power (5%, two-sided) is about 22 of 120 at N=8,
  31 of 240 at N=16, 44 of 480 at N=32 (about 1.4-2.7 parts per order). About half an hour per order per lease.
- Paired 36-per-arm single-transfer pilots: about 12 discordant pairs, detectable difference about 10 of 36. An
  identical controller would fail a "control - 2" non-inferiority margin about 1 time in 5.
- The ceilings of the fixes tried today are smaller than both: S11 pillar (`gr`) at most about 8 of 240 order
  placements; hatch opening at most about 10 of 80. So single transfers can test a mechanism and catch gross harm,
  and an order test of either fix could not show its placement effect at any affordable size.
