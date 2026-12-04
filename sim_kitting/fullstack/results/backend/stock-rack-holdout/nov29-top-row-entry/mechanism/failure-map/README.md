# Failure map by transfer (source pocket to destination pocket), 2026-12-03 15:40 EST

Scorer-side readout. Ground truth comes from each order's `trajectory.npz` and `onboard-score.json` after the order
ended. The controller never sees any of it. Scripts in this folder: `where.py` (final place and the phase where each
part last left the hand), `table.py` (per-transfer table), `slip.py`/`slip2.py` (movement of the part in the hand),
`check.py` (pocket at hand-open; pillar pivot in the grip), `trip_all.py` (robot contact with parts lying on the floor,
every order). Raw rows: `all.json`, `slip.json`, `trip_all.txt`; tables: `tables.txt`.

Orders included: every finished 15-part order of the two orders cohorts, `stock-opentop-fi` (32 orders: station and
registered studies) and `stock-posture3-gh` (12 orders: 8 from the posture-and-trim study, 4 control orders of the
running shelf-sign study). The candidate `stock-shelfsigns2-gk` is excluded until its registered study is complete.

## Layout
Both racks have three rows of five pockets. Pocket numbers run 1-5 on the top row, 6-10 in the middle, 11-15 at the
bottom, column 1 to 5. The source rack mixes the families (back doors in S1, S4, S7, S10, S13; pillars in S2, S5, S8,
S11, S14; hatches in S3, S6, S9, S12, S15). The destination rack has one family per row: back doors on the top row
(D1-D5), hatches in the middle (D6-D10), pillars at the bottom (D11-D15). Every order moves the same fifteen
pairs in the same sequence, so a transfer's pair and its place in the order are the same thing.

## Outcome classes (columns of the table)
| code | meaning |
|---|---|
| ok | seated in the assigned pocket, accepted, no help requested |
| flag | seated and accepted, but the robot's camera could not confirm it and asked for help |
| mis | in the assigned pocket but outside tolerance (tilted 27-73 degrees, typically resting on the V insert) |
| fellD | released at the destination, then fell out of the pocket to the floor |
| quitD | robot gave up at the destination (insert or release position not reached) and set the part down |
| dropC | fell out of the hand while walking or turning with it |
| quitC | robot gave up while carrying (it lost sight of the part in the hand, or could not turn it to the insert orientation) |
| slipS | slipped out of the hand while being pulled out of the source pocket |
| quitS | robot gave up at the source (lift not confirmed, source pocket not seen after touching) |
| pickX | the hand touched the part but never carried it away (no pinch, lift not achieved) |
| nreach | the hand never reached the part (source pocket not seen, or the order timed out first) |
| na | not attempted: the order had already ended |

## Both orders cohorts together (44 orders, 660 parts, 616 attempted)
```
#   family from           to               ok  flag   mis fellD quitD dropC quitC slipS quitS pickX nreach    na  unaided/attempted
1   pillar S08 mid c3     D13 bot c3       37     .     5     .     1     .     1     .     .     .     .     .   84%
2   hatch  S09 mid c4     D09 mid c4       18     .     2     8     .     1     3     7     2     3     .     .   41%
3   door   S07 mid c2     D02 top c2       19    11     5     4     1     .     .     3     .     1     .     .   43%
4   pillar S05 top c5     D15 bot c5       23     .     8     1     2     5     2     .     .     1     2     .   52%
5   hatch  S06 mid c1     D06 mid c1       23     .     2     5     .     2     2     7     .     2     .     1   53%
6   door   S04 top c4     D04 top c4       21     3    10     4     2     1     .     .     .     .     .     3   51%
7   pillar S11 bot c1     D11 bot c1       19     .     2     .     1     4    14     .     .     .     .     4   48%
8   hatch  S12 bot c2     D07 mid c2       18     1     4     1     .     2    11     3     .     .     .     4   45%
9   door   S10 mid c5     D05 top c5        9     2    15     6     1     1     5     .     .     .     1     4   22%
10  pillar S02 top c2     D12 bot c2       24     .     6     3     .     3     .     .     1     1     2     4   60%
11  hatch  S03 top c3     D08 mid c3       21     .     4     3     1     .     2     3     2     4     .     4   52%
12  door   S01 top c1     D01 top c1        8     1    16     6     3     .     1     .     .     1     3     5   21%
13  pillar S14 bot c4     D14 bot c4       29     .     8     .     .     1     1     .     .     .     .     5   74%
14  hatch  S15 bot c5     D10 mid c5       23     2     2     2     1     3     4     1     .     .     1     5   59%
15  door   S13 bot c3     D03 top c3       13     .    13     8     2     .     3     .     .     .     .     5   33%
total                                   305    20   102    51    15    23    49    24     5    13     9    44   50%
```

## Adopted controller alone (`stock-posture3-gh`, 12 orders, 180 parts, all attempted)
```
#   family from           to               ok  flag   mis fellD quitD dropC quitC slipS quitS pickX nreach    na  unaided/attempted
1   pillar S08 mid c3     D13 bot c3       10     .     2     .     .     .     .     .     .     .     .     .   83%
2   hatch  S09 mid c4     D09 mid c4        6     .     1     2     .     .     .     2     .     1     .     .   50%
3   door   S07 mid c2     D02 top c2        6     2     .     3     .     .     .     1     .     .     .     .   50%
4   pillar S05 top c5     D15 bot c5        9     .     2     .     .     .     .     .     .     1     .     .   75%
5   hatch  S06 mid c1     D06 mid c1        9     .     .     3     .     .     .     .     .     .     .     .   75%
6   door   S04 top c4     D04 top c4       10     .     1     .     1     .     .     .     .     .     .     .   83%
7   pillar S11 bot c1     D11 bot c1        3     .     1     .     1     .     7     .     .     .     .     .   25%
8   hatch  S12 bot c2     D07 mid c2        6     1     2     .     .     .     3     .     .     .     .     .   50%
9   door   S10 mid c5     D05 top c5        2     2     3     .     1     .     3     .     .     .     1     .   17%
10  pillar S02 top c2     D12 bot c2        9     .     2     .     .     .     .     .     1     .     .     .   75%
11  hatch  S03 top c3     D08 mid c3        7     .     2     1     1     .     .     .     .     1     .     .   58%
12  door   S01 top c1     D01 top c1        1     .     8     3     .     .     .     .     .     .     .     .    8%
13  pillar S14 bot c4     D14 bot c4        9     .     3     .     .     .     .     .     .     .     .     .   75%
14  hatch  S15 bot c5     D10 mid c5        8     .     .     .     1     .     2     .     .     .     1     .   67%
15  door   S13 bot c3     D03 top c3        3     .     3     4     1     .     1     .     .     .     .     .   25%
total                                    98     5    30    16     6     0    16     3     1     3     2     0   54%
```

## Previous controller alone (`stock-opentop-fi`, 32 orders, 480 parts, 436 attempted)
```
#   family from           to               ok  flag   mis fellD quitD dropC quitC slipS quitS pickX nreach    na  unaided/attempted
1   pillar S08 mid c3     D13 bot c3       27     .     3     .     1     .     1     .     .     .     .     .   84%
2   hatch  S09 mid c4     D09 mid c4       12     .     1     6     .     1     3     5     2     2     .     .   38%
3   door   S07 mid c2     D02 top c2       13     9     5     1     1     .     .     2     .     1     .     .   41%
4   pillar S05 top c5     D15 bot c5       14     .     6     1     2     5     2     .     .     .     2     .   44%
5   hatch  S06 mid c1     D06 mid c1       14     .     2     2     .     2     2     7     .     2     .     1   45%
6   door   S04 top c4     D04 top c4       11     3     9     4     1     1     .     .     .     .     .     3   38%
7   pillar S11 bot c1     D11 bot c1       16     .     1     .     .     4     7     .     .     .     .     4   57%
8   hatch  S12 bot c2     D07 mid c2       12     .     2     1     .     2     8     3     .     .     .     4   43%
9   door   S10 mid c5     D05 top c5        7     .    12     6     .     1     2     .     .     .     .     4   25%
10  pillar S02 top c2     D12 bot c2       15     .     4     3     .     3     .     .     .     1     2     4   54%
11  hatch  S03 top c3     D08 mid c3       14     .     2     2     .     .     2     3     2     3     .     4   50%
12  door   S01 top c1     D01 top c1        7     1     8     3     3     .     1     .     .     1     3     5   26%
13  pillar S14 bot c4     D14 bot c4       20     .     5     .     .     1     1     .     .     .     .     5   74%
14  hatch  S15 bot c5     D10 mid c5       15     2     2     2     .     3     2     1     .     .     .     5   56%
15  door   S13 bot c3     D03 top c3       10     .    10     4     1     .     2     .     .     .     .     5   37%
total                                   207    15    72    35     9    23    33    21     4    10     7    44   47%
```

## What fails, ranked by parts lost (both cohorts: 311 of 616 attempted parts not unaided, plus 44 never attempted)
1. **Back doors into the top destination row (D1-D5): 133 of 203 attempted lost.** Mostly `mis` (59: in the pocket
   but tilted, median 44 degrees, 10-90% range 27-73) and `fellD` (28), plus 17 seated parts the camera could not
   confirm. Worst pairs: S01 to D01 (21% unaided; 1 of 12 with the adopted controller), S10 to D05 (22%), S13 to D03
   (33%). Known mechanism (`../README.md`, back-door landing): the robot's own position estimate at hand-open is off
   by more than 8 mm because the chassis signs leave the head camera about 2 s before release and the robot is still
   creeping. The running registered study `dec03-orders-shelf-signs` tests six added shelf signs against this.
2. **Hatches (S3, S6, S9, S12, S15 to D6-D10): 103 of 206 attempted lost.** 21 slipped out while being pulled from
   the source pocket (S09 7, S06 7, S12 3, S03 3, S15 1); the hatch moves 12-19 mm in the hand during lift and extraction,
   against 2-7 mm for pillars and doors (`slip.json`). 22 were given up while carrying, 15 of them from the bottom
   source row (S12 11, S15 4), mostly because the turn to the insert orientation was not reached. 19 fell after
   release in the middle destination row (D09 8, D06 5, D08 3).
3. **Pillars (to D11-D15): 75 of 207 attempted lost.** 29 `mis`; S11 to D11 (bottom-left source pocket) is given up
   in carry 14 times: the head camera no longer finds the pillar at the load inspection (`load_observation_missing`).
   The pillar pivots 20-38 degrees in the grip by then, but parts that go on to seat pivot 5-38 degrees too, so the
   pivot alone does not explain it; open. Adopted controller 7 of 12 v previous 7 of 28 attempted. In the
   seed-paired posture-and-trim study the previous controller seated S11 where the adopted one did not in 3 orders,
   never the reverse (sign test p 0.125): a lead, not a finding. Prediction written before the four remaining
   control orders of the shelf-sign study finish: if the lead is real, at least 2 of those 4 lose S11 in carry.
4. **Released at the destination, then on the floor (`fellD`, 51).** Whether they were released inside the pocket is
   not shown: the pocket-volume test in `check.py` also counts every seated part as inside (review finding 6), so it
   cannot separate the two. 3 of these were still in their pocket at the end of their own order and were knocked out
   later.
5. **Orders that ended early (5 of 32 previous-controller orders, 44 parts never attempted; none of 12 adopted).**
   Four of the five are the robot walking 1.7-5.9 m out of its usual working area during carry, load inspection or
   orienting, losing every sign, holding for localization 8 s, then ending (`head_localization_lost` 3,
   `sensor_execution_timeout` 1). The fifth is an IMU tilt stop 3 s after setting a part down, with many foot and knee
   contacts with parts on the floor. Parts lying on the floor are touched in 38 of 39 orders that finished all 15
   parts, so floor contact on its own does not predict an early ending.
6. **Not picked (13 touched but not carried away, 9 never reached).**

## Caveats
Ground truth here is scorer-side only. Pair and order position are confounded by design. Per-pair counts come from
44 orders (12 for the adopted controller), so a single pair's percentage has a wide interval; the family and stage
totals are firmer. Percentages are unaided over attempted; never-attempted parts are counted only in `na`. Classes are decided from the final resting place and the last phase in which the part was within
0.22 m of the right wrist; `abandon_part` cases are split by the controller's stop reason.

## Walk-off check, order `fi` 1925061810 (sensor replay with hook `wander.py`, replay exact)
The robot's own position estimate stayed within 0.16 m of the truth for the whole walk-off, so a bad sign sighting
did not pull it away. From 224 s the carry turn ran at the command limits (forward 0.3, sideways 0.32, yaw 0.32);
from 228.4 s the commands were small and pointed back toward the destination (-0.03 to -0.23 m/s), yet the robot
kept moving about 0.15-0.3 m/s the other way, from (-1.43, 1.43) to (-2.27, 1.98), until no sign was in view. So the
walking controller stopped following its velocity commands while carrying; localization was a consequence. Next:
the same readout on the other three walk-off orders, and the commanded-versus-actual body velocity in all orders.

## Review (2026-12-03, independent reviewer; files in `review/`)
Headline columns (ok, flag, mis, na and the percentages) come straight from scorer fields and reproduce exactly. The
split among the failure columns was corrected after review: parts still in the hand when the order ended are now
counted as given up, not dropped or mis-seated; never-reached parts have their own column; parts on the source shelf
after a source give-up count as given up at the source. Remaining known limits: "lost phase" uses a 0.22 m
wrist-to-part proxy (true right-hand contact changes at most 4 of 616 classes, `review/gt.py`); final positions are
taken at the end of the whole order, so floor coordinates include later kicks; the `_off` suffix in `all.json` is
unreliable and unused.

## Walk-off, all four orders (replays exact; `wander-*.json`)
The frame check holds: in normal walking the commanded and actual ground velocities point the same way (median cosine
0.89-0.93 over 717 samples, order 1925061810 before the walk-off). In all four walk-off orders the position estimate
stayed close to the truth when the robot left its area (error 0.02-0.08 m at that moment; worst over the whole order
0.18-0.53 m), and the robot moved at 0.2-0.8 m/s roughly against its own commands for several seconds. The divergence
starts while pulling the part out of the source pocket in three orders (805464039 at 269 s, 1925061810 at 221 s,
1000131398 at 233 s) and while turning the part at the destination in one (2552178964 at 180 s). So the robot is
pushed or stumbles off its commanded path while handling the part, and the walking controller does not bring it back
before the signs leave view. Localization loss is the consequence, not the cause. None of the 12 adopted-controller
orders left its area. Next: the forces on the hand and the foot placement over those seconds, to tell a part
snagging on the rack from a balance stumble.

### Part-to-rack contact during the walk-off (`snag.py`, kinematic contact every 0.5 s)
- 805464039 and 1925061810: the held part was touching the source cart through the extraction while the pelvis was
  pushed sideways (+0.14 to +0.27 m/s), then the robot lurched backward at 0.4-0.76 m/s once the part came free;
  in 805464039 the pelvis dropped from 0.77 to 0.70 m (a stumble).
- 1000131398: one brief touch during extraction, then a steady backward drift at 0.3-0.4 m/s.
- 2552178964: no contact at all; the drift began during the turn at the destination with the part free in the hand.
So a part snagging in the source pocket on the way out explains two, possibly three, of the four; the fourth is a
balance drift with the part free. Contact here is kinematic (overlap at sampled states), not measured force.

## How often the walking policy moves against its command (`drift.py`; command logs from `wander.py` replays)
Episode: true ground speed above 0.15 m/s pointing more than 90 degrees away from the commanded direction for at
least 1 s.
- Ordinary orders (8 control orders of `dec03-orders-shelf-signs`, adopted controller, all finished): 7 episodes, all
  1.2-1.7 s and 0.2-0.5 m/s, then recovered; most during `verify_placement` (3, 4% of that phase's time), then carry 2.
- The six walk-off orders: 15 episodes, the longest 2.8-5.5 s at 0.4-1.1 m/s (carry, empty walk to the source,
  orient, inspect, verify).
So short reversals are routine and self-correct; a walk-off is one that lasts past about 2.5 s and speeds up instead.
Candidate fix to build and register: a drift watchdog in the controller, using only the robot's own estimate, that
stops issuing motion and re-stands when the estimated velocity opposes the command for about 0.8 s, then re-plans
from the current estimate.

## Correction and premise checks (2026-12-03 17:40)
"Moves against its command" needs a qualifier: the leg command is the navigator's request minus 0.77 x the robot's
own measured velocity plus an integral trim, clipped per axis (physics.py around line 455). Once the robot drifts,
the damping term alone makes the command oppose the motion, so opposition shows the gait failing to brake against a
saturated command, not that it was asked to go the other way. Checks (`checks.py`, `onset.py`):
- Heading estimate in the walk-off windows was within 6 degrees of truth (19 only in the unphysical end of
  shelf-signs 4091639023), so the damping points the right way.
- A zero leg command (holding for localization, or setting the part down) slowed four walk-offs to about 0.1 m/s
  within 2 s but not 805464039 (0.45 m/s after 8 s) or shelf-signs 4091639023 (1-2 m/s): a re-stand alone is no fix.
- The final planar command saturates (0.44 m/s, both axes at their clip) in 1-4% of walking ticks in every order and
  about 1 s before most fast episodes, walk-off or not: saturation does not single out the walk-offs.
Next: a reproducibility pilot of seed 4091639023 (`../../repro_pilot.py`) to see whether a walk-off recurs at the same
point and can serve as a paired testbed for a fix.

## Reproducibility pilot (2026-12-03 17:25)
Seed 4091639023 re-run on the unchanged `stock-shelfsigns2-gk` tree (`stock-shelfsigns2-gk-repro-4091639023`, disclosed
pilot, `../../repro_pilot.py`): all 15 parts attempted, 7 unaided, 3 drops, no walk-off. The two runs differ from the
first control tick (state difference above 1e-9 at 0.02 s, above 1 mm at 3.1 s): GPU physics is not bit-reproducible,
so a seed fixes the initial conditions and the scenario but not the trajectory. Walk-offs cannot be replayed on demand;
testing a fix for them needs a provoked trial (a disturbance that reliably starts a drift) or many orders.
