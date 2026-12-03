# Result: six added destination shelf signs (`stock-shelfsigns2-gk`) v the adopted controller (`stock-posture3-gh`)

Registered 2026-12-03 13:48 EST, 8 continuous 15-part orders per arm on the same seeds; complete 16:21.
Integrity: `sha256sum -c registered.sha256` OK for protocol.json and run.py; all 16 orders replay exactly from their
sensors (`sensor-replay.json`, and again in the logging replays below). Every figure below is printed by `paired.py`
(`paired-out.txt`). Reviewed by an independent reviewer before publication; changes listed in `AMENDMENTS.md`.

**Verdict: mechanism confirmed in direction, outcome not improved. Not adopted.**
The added signs roughly doubled the share of head frames with two or more signs in view, and the robot's position
estimate near hand-open was within 8 mm more often for every family; no seed went the other way (per seed: candidate
ahead on 5, tied on 3, behind on 0). Parts placed unaided did not rise: 63 v 70 on the 109 positions attempted in
both arms, orders 1 better / 2 equal / 5 worse (sign test p about 0.22, so not evidence that the candidate is worse).

## Primary outcomes (as registered)
Estimate readout: planar error of the robot's own position estimate against the recorded truth at the **first
head-camera fix after hand-open** (the camera runs every 0.14 s, control every 0.02 s, so this is 0.02-0.12 s after
the hand starts to open and usually right after a fix; the error at the true first tick is often a few mm larger and
grows during the open phase). Both arms are measured the same way.

| | control (gh) | candidate (gk) |
|---|---|---|
| Back doors: median / 90th pct / within 8 mm | 5.7 / 19.4 mm / 20 of 34 | 5.3 / 13.4 mm / 21 of 27 |
| Pillars | 6.1 / 11.1 mm / 17 of 33 | 4.0 / 14.5 mm / 23 of 30 |
| Hatches | 4.4 / 13.2 mm / 23 of 34 | 3.8 / 8.0 mm / 26 of 30 |
| Back doors seated, of those physically released anywhere (registered wording) | 22 of 39 | 19 of 36 |
| Back doors seated, of those that reached hand-open at the destination | 22 of 34 (65%) | 19 of 27 (70%) |
| Parts placed unaided, all attempted | 73 of 120 | 63 of 109 |
| Paired by seed: candidate more / equal / fewer unaided | | 1 / 2 / 5 |
| How orders ended | all 15 attempted in 8 of 8 | all 15 in 6 of 8; IMU tilt limit after part 10; sensor timeout after part 9 |

The pillar 90th percentile rose while its median and within-8 mm share improved.

## Secondary outcomes
- Positions attempted in both arms (109): unaided back doors 18 v 19 (n 36), pillars 25 v 23 (n 37), hatches 27 v
  21 (n 36); drops 5 v 10, 6 v 7, 7 v 11. These differences are within chance for 8 orders.
- Post-hoc, positions reaching hand-open in both arms (selected after treatment, so read with care): within 8 mm back
  doors 14 v 19 of 23, pillars 14 v 20 of 26, hatches 17 v 25 of 27. Two or more signs in view in the 2 s before
  hand-open: back doors 38% v 59%, pillars 23% v 62%, hatches 37% v 76%.
- Back doors by estimate error (all positions): within 8 mm seated 16/20 control, 17/21 candidate; beyond 8 mm 6/14
  and 2/6. Consistent with the evidence that motivated the change; a correlation, not a test.
- Back doors within 8 mm that did not seat: control 4, all tilted in the pocket (21-103 degrees); candidate 4, two
  tilted in the pocket and two fell out.
- Cycle time of unaided placements: median 46.6 s (n 73) v 46.8 s (n 63); positions unaided in both arms 47.5 v 46.9 s.
- Per order (unaided/attempted, control v candidate): 2499749267 11/15 v 8/15; 3518014120 10/15 v 11/15;
  1373938591 9/15 v 8/15; 4091639023 7/15 v 6/10; 3634087648 6/15 v 6/9; 4150717757 10/15 v 7/15;
  3730974609 9/15 v 9/15; 3585438031 11/15 v 8/15.

## Early endings (scorer-side; not registered; `mechanism/wander.py` replays)
- 4091639023 (candidate): walking empty-handed to the source rack, from 470 s the robot moved at 0.1-0.4 m/s against
  its forward commands and left its working area at 478.8 s; up to then the estimate error was at most 0.12 m. From
  478.8 to 489.4 s it then travelled about 13 m upright at 1-2 m/s while holding for localization with a zero
  command, which is not physical, and fell in the last 0.2 s (IMU tilt limit). Parts 11-15 not attempted.
- 3634087648 (candidate): just after releasing a part (withdraw and verify, empty hand), the robot moved mainly
  sideways against a lateral command and left its area at 417.7 s, estimate error at most 0.09 m up to then (later up
  to 0.19 m); it stopped on a sensor timeout about 1.2 m outside its area.
In both, as in the four walk-offs of the previous controller (`../nov29-top-row-entry/mechanism/failure-map/README.md`),
the robot moved against the command its legs received (`physics._leg(self.cmd)`; the velocity integral is already in
`cmd`, and so is a 0.77 x measured-velocity damping term, which by itself makes the command oppose any drift) while
its estimate was correct. The difference: the earlier four began while handling a part (two with the
part snagging on the source rack); these two began with the hand empty. The new sign ids were in 4 of 71 and 3 of 48
sightings in the 10 s before divergence. No sign-specific mechanism was found, but the signs change the estimates and
so the commands; with 0 walk-offs in 16 adopted-controller orders without the signs and 2 in 8 with them (p about
0.1) this is weak evidence either way. One control order (3634087648) had a 0.45 m sideways excursion with a pelvis
dip at about 583-587 s at the destination and recovered; it was not classified (no command log for control orders).

## What this means
The signs improve the position estimate as intended, but placements did not rise in these 8 orders; drops, tilted
back doors and walk-offs account for most losses. Next reliability work: the walking policy holding its commanded
path (six walk-offs across both controllers: four while handling a part, one just after a release, one walking
empty-handed), and the pull-out from the source pocket. The signs stay a candidate to combine with a walking fix.

Files: `paired.py`, `paired-out.txt`, `results.json`, `results-table.md` (report.py), `mechanism/fixq-control`,
`mechanism/fixq-candidate` (logs from `fixq.py`), `mechanism/wander.py` and its two replays.
