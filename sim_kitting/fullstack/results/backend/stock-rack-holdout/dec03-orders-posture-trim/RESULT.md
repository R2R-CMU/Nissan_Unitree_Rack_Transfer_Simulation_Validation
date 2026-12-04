# Arm posture and walking trim between parts — registered result (2026-12-03 10:07 EST)

Control `stock-opentop-fi`, candidate `stock-posture3-gh`; the same eight fresh 15-part orders each; all 16 sensor replays exact; registration hashes verified.

**Verdict: both mechanisms are confirmed; no gain in placements is shown. The candidate becomes the orders cohort because two measured faults are removed at no cost on any registered outcome in two studies.**

| | Control | Candidate |
|---|---|---|
| Unaided / attempted | 49 / 101 | 61 / 120 |
| Seated / attempted | 53 / 101 (52.5%) | 63 / 120 (52.5%) |
| Unaided per order (orders 1–8) | 7, 5, 7, 9, 3 (of 6), 7, 10, 1 (of 5) | 8, 8, 6, 10, 9, 4, 9, 7 |
| Paired by seed | — | 5 better, 0 equal, 3 worse |
| Orders that reached part 15 | 6 of 8 | 8 of 8 |
| On the six seeds where both reached part 15: unaided | 45 | 45 |
| On the 101 positions attempted in both arms: unaided | 49 | 52 |
| On those 101 positions: drops | 32 | 25 |
| Drops, all | 32 | 29 |
| Arm at hand-close, largest joint difference from the single-transfer reference, parts after the first (median) | 93° | 21° |
| — within 40° | 9 of 73 | 77 of 88 |
| Sideways stance error against single transfers, parts after the first | 51 mm | 32 mm (first parts 21 and 14 mm) |
| Spread of true pelvis pitch at the end of the walk to the source, parts after the first | 2.78° | 1.65° |
| Arm-to-body contact while empty-handed between racks (sampled ticks) | 12 of 16,746 | 0 of 18,427 |

- **The 12-part lead is not a placement gain.** All of it comes from orders 5 and 8, where the control ended early (4 unaided against 16). Where both ran to the end it is 45 against 45, and the share of attempted parts seated is identical.
- **Early endings (primary outcome).** Control orders 5 and 8 both ended the same way: while carrying a part the robot walked off its route for 11–35 s, lost the rack signs, gave the part up and stopped. The candidate changes the empty walk and the arrival at the source, not the carry, so these endings are not attributable to the difference either way. Across this study and `dec03-orders-arm-posture`, the control and the reset family each had 13 of 16 orders reach part 15.
- **Trim rule.** It fired 100 times, never on a first part; the trim removed was 0.098 m/s at the median (79 of 100 at 0.05 m/s or more, 2 under 0.02), pointing away from the dock in 98 of 100. The stance error fell from 51 to 32 mm.
- **Where the failures are now.** Of the candidate's 59 parts not placed unaided, 38 were placements the camera did not confirm (control: 26 of 52), 8 a held part not observed.

Known limits as registered. The final form of the trim rule was reviewed after the runs (see the mechanism notes).


**By family, on the 101 positions attempted in both arms**

| Family | Arm | Positions | Unaided | Seated, help asked | Unseated in the rack | Dropped |
|---|---|---|---|---|---|---|
| lh_upper_b_pillar | control | 34 | 24 | 0 | 5 | 5 |
| lh_upper_b_pillar | candidate | 34 | 25 | 0 | 4 | 5 |
| upper_hatch_finisher | control | 34 | 15 | 0 | 1 | 18 |
| upper_hatch_finisher | candidate | 34 | 16 | 1 | 6 | 11 |
| back_door_finisher | control | 33 | 10 | 4 | 10 | 9 |
| back_door_finisher | candidate | 33 | 11 | 1 | 12 | 9 |
