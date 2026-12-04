# Back doors into the top destination row: why they end tilted (diagnosis, 2026-12-03, adopted controller `stock-posture3-gh`)
Back doors into D1-D5 are the largest loss in the failure map (133 of 203 attempted lost across both cohorts; mostly
left tilted in the pocket, median 44 degrees, or fallen). Data: the 16 adopted-controller 15-part orders (scorer-side
truth from `trajectory.npz`), plus four sensor replays with a hook (`mechanism/stall.py`, all replay exactly).

1. **When the tilt appears** (`mechanism/tilt.py`; tilt = angle from the mean seated pose in that pocket):
   seated (n 36) 6 / 11 / 6 / 5 / 3 degrees at insert / lower / hand-open / withdraw / end; tilted (n 21) 7 / 13 / 22 /
   31 / 44; fallen (n 19) 10 / 19 / 22 / 34 / fell. Seated doors straighten during lowering, the others do not, then
   gain more while the hand opens and backs out.
2. **Not the grip** (`mechanism/grip.py`, `s10.py`): every back door turns 20-30 degrees in the hand during lift and
   pull-out, seated or not, and the controller measures and corrects that before the turn. Only S10 has extreme cases
   (up to 58 degrees, then a 26-30 degree jump while inserting). D1 and D3 fail with a normal grip.
3. **Where the door is at hand-open** (truth): lost doors sit 12-23 mm to one side along the rack (same sign in D1, D2,
   D3, D5) and 22-28 mm higher than seated ones' 8-18 mm, and stay 16-27 mm up after the hand opens (seated: 0).
   For D1 and D3 the in-hand pose is normal; the **hand** is off (-14 mm along the rack, +11-18 mm in depth).
4. **The controller's belief** (shelf-sign study replays, control arm): at hand-open the robot's error about its own
   hand is median 4.2 mm for seated v 9.4 mm for lost back doors, mostly base position (3.4 v 10.6 mm); heading adds
   1.8 v 4.6 mm at the hand.
5. **The release rule** (`release_arrival_check`: open at the first tick after 1 s of lowering when the sensed hand is
   within 20 mm of the release point): sensed miss at hand-open for back doors, seated median 12.1 mm, lost 18.5 mm
   (quartiles 17.7-19.2). Seated share by sensed miss: under 6 mm 4/6, 6-10 mm 9/9, 10-14 mm 8/10, 14-20 mm 15/41.
6. **The hand at release** (`mechanism/stall/`): during lowering the commanded path arrives at 0.75 s, but the
   real hand trails it by 20-30 mm in height at 1.0 s; during the open phase both the sensed and the true hand move
   10-30 mm (standard deviation), partly by design (the hand backs off 25 mm while the fingers open). The rule opens on
   the first tick under 20 mm, so misses just under 20 mm are selected by the rule itself. 12 of 17 top-row
   back-door places in four orders had an arm joint within 0.05 rad of a limit (mostly the elbow fully bent), but
   joint limits do not separate seated from lost (D4 seats with shoulder roll at its limit; hatches reach within
   2-8 mm with the wrist yaw at its limit).
7. **Per pocket** (sensed miss at hand-open, seated of placements): D1 under 14 mm 2/2, 14 mm or more 1/14; D2 6/6 v
   5/9; D3 0/3 v 3/10; D4 11/12 v 3/3; D5 2/2 v 3/7. D1 hardly ever gets close, and D1 placements that waited longer
   for the hand seated 0 of 9, so waiting is not the remedy there.
8. **The controller's belief about its own hand** (`mechanism/decomp.py` on 16 sensor replays that log the estimated
   base pose, all replay exactly; 68 back-door places; counterfactual FK with one estimated quantity at a time):
   at hand-open the robot is wrong about its hand by median 9.5 mm (90th percentile 25) for seated doors and 22.5 mm
   (44) for lost ones. From base position 5.8 v 16.0 mm; from body tilt (attitude error about 1 degree) 8.5 v 11.6 mm;
   from heading 2.8 v 5.7 mm. By pocket (median total; base-position part): D1 15 (14), D2 9 (6), D3 34 (20), D4 8 (5),
   D5 23 (18) mm, matching where doors are lost. The earlier planar readout at the first sign fix after hand-open
   (shelf-sign study) missed most of this: the error that matters is the dead-reckoned one at hand-open, before that fix,
   plus tilt.
9. **Receiver geometry** (from the scene generator, `compact_cell.build_rack`; same for every row, D1 not different):
   the back door's lower arm (an 18-22 mm strip) sits in a V of two 7 mm plates rolled 21 degrees (`_dunnage0/1`,
   depth x 0.395-0.539), 20 mm apart at the floor and 67 mm apart at their top 63 mm up: about 0-2 mm sideways
   clearance at the floor, and the part's angled return probably rests on one plate. Pocket dividers leave 62 mm per
   side, so the V is the only sideways guide. Saddle posts 33.4 mm high, 3 mm below the grasp face. No chamfer or
   lead-in at the pocket mouth. A door released 12-23 mm to one side and 22-28 mm up (item 3) meets a plate edge or
   lands outside the V. Fixture option to test: flare the back-door V wider at the top while keeping its floor width
   (the hatch cradle helper `onboard_fixture.install_wide_hatch_cradles` rolls its cheeks 0.52 rad); `TOP_ROW_ENTRY_LIFT`
   (0.078 m for back doors, `onboard_top_entry.py`) is tied to the guide top height.

## Pilot of a fixture fix (flared V guides): not adopted
See `pilot/RESULT.md`: 9 v 14 of 24 seated on the three worst pairs as single transfers (within chance; no benefit
shown). Post hoc, seated doors ended squarer; the lost ones were mostly released too deep, too shallow or too high, which a wider V does not fix.
The single-transfer baseline (58%) is far above the same pairs in orders (21-33%), for S01 and S13 (11 of 16 v 6 of 32), so
for those pairs the test bed did not reproduce the failure; time in the order, rack fill and pocket are confounded.

## Where the base-position error comes from (2026-12-03 evening; scorer-side, existing replays only)
10. **Not accumulated time in the order.** Base-position error at hand-open by order position (`stall2` replays):
    pillars and hatches placed late are as accurate as early ones (parts 13 and 14: 5.3 and 10.7 mm median); only
    back doors at D5, D1, D3 (parts 9, 12, 15) are large (17.6, 13.3, 18.8 mm) against D2, D4 (parts 3, 6: 6.0,
    4.5 mm).
11. **Not missing sign fixes.** In the shelf-sign study's control-arm replays (`fixq-control`), every top-row back
    door had a sign fix at or within 0.3 s of hand-open (two at 2.1-2.2 s) and about 40 fixes in the 6 s before.
    The fixes themselves are noisier at D1, D3, D5: within-placement scatter 13-14 mm (sd) against 5-8 mm at D2, D4,
    while each placement's mean fix offset is only 4-8 mm. Averaging the last 3 s of fixes against known motion would
    give 4.1 / 4.0 / 7.9 mm at D1 / D3 / D5 instead of the estimate's 12.2 / 10.8 / 12.2 mm.
12. **But a slower blend does not get there** (`mechanism/gain.py`, exact offline re-run of the estimator from the
    logged estimate and fixes): blending each fix at 0.30, 0.15, 0.08 instead of 0.55 from insertion onward makes the
    error at hand-open worse at every pocket (back doors median 5.7 -> 7.4 -> 9.4 -> 14.7 mm): the stepping-in-place
    odometry between fixes drifts faster than averaging removes scatter. Remedies must make each fix less noisy at
    D1/D3/D5, or keep the feet still at the rack.
13. **Attitude bias** (`mechanism/attitude_filter.py`, offline re-run of the onboard complementary filter on the
    recorded IMU stream reproduces the logged bias, roll +0.54 v +0.51 deg): estimated roll is +0.5 deg off in every
    order (true roll -0.2 to -0.7; the estimate reads almost level), pitch +0.5 deg with more scatter, worth about 5 mm
    at the hand each. Compensating the accelerometer for its 0.083 m offset from the pelvis halves the roll bias but
    moves pitch to -0.4 deg; removing the magnitude gate makes roll worse. Cause not yet found.

## What limits localization at the rack (2026-12-03 evening; existing replays only)
14. **Ceiling** (`mechanism/ceiling.py`): with perfect localization (each door shifted by the hand's sensed-minus-true
    error at hand-open), 9 of 32 lost doors would fall inside the 10-90% box where seated doors were released
    (now 3); depth and lateral only, 14 (now 5). So better localization might save up to about a
    third of lost top-row doors, and that estimate is soft: the box holds only 18 of 36 seated doors and none of the
    3 seated at D1. Height error also keeps doors out (with depth and lateral only, 14), which signs cannot fix.
15. **Fix scatter is set by how many signs are in view, not by attitude** (`mechanism/fixatt/`, a replay hook on
    every head-camera fix, four orders, 5264 at-rack fixes). The solver holds the odometry roll and pitch fixed, but
    attitude error explains only 9-19% of the fix variance (5-6 mm per degree). By signs in view: one sign only, sd
    9-18 mm and 90th percentile 26-33 mm; two large signs only, lateral sd 18 mm, 90th percentile 40 mm; three or more
    large signs, sd 2-4 mm. Top-row placements at D1, D3, D5 have more one- and two-sign fixes.
16. **Gating out weak fixes does not help** (`mechanism/gate.py`, exact offline re-run): using only fixes with 2+ or
    3+ signs from insertion to hand-open makes the error at hand-open worse at every pocket. Between fixes, the
    foot-based odometry is off by about 4 mm per camera interval (90th percentile 6.5-8 mm) while the body moves about
    15 mm, so skipping fixes costs more than their noise. Errors at hand-open come from both noisy few-sign fixes and
    noisy stepping odometry; the remedy that the data favour is more signs in the head camera's view during
    insertion and lowering at the top row (three or more large signs gave 2-4 mm), not a different blend.
17. **Single transfers v orders** (same decomposition on the 21 adopted-controller pilot lanes that reached hand-open,
    `stall.py` + `decomp.py`): hand error at hand-open, median, lanes v orders: D1 11.0 v 15.4 mm (seated 5 of 5 v 3 of
    16), D3 10.1 v 34.1 mm (6 of 8 v 3 of 13), D5 21.5 v 23.3 mm (3 of 8 v 5 of 9). Localization tracks the outcome on
    both sides: where the lane gap in seating exists (D1, D3) the lane hand error is lower; where it does not (D5),
    the error is high in both. In orders something makes D1/D3 localization worse; rack fill (neighbouring doors
    already placed at D2/D4 when D1/D3 are placed) is the leading suspect, to be checked against signs in view.
18. **Rack fill hides the small in-rack signs during lowering at D1 and D3** (fix-logging replay on the 16 S01/S13 pilot
    lanes v four orders, insertion, lowering and hand-open pooled): small signs (337-344, 52 mm, 0.39 m deep on the
    middle and bottom shelves) per at-rack fix at D1 / D3, lanes v orders: 1.91 v 1.43 and 2.00 v 0.74. But large
    signs rose in orders (1.99 v 2.64, 1.77 v 2.16), as did the share of fixes with three or more large signs, and the
    share of one-sign fixes is about the same (29 v 27%, 24 v 31%); pooled over insertion, lowering and hand-open,
    these counts do not show the orders' fixes to be worse. The phase-specific test below does show covering. The six
    small signs added by `stock-shelfsigns2-gk` are of the same kind and could be covered the same way (not measured).
    **Test** (`mechanism/tagscan/cover.py`, offline render of the head camera at every third control tick of
    top-row lowering and hand-open, existing signs only, detections counted with and without the parts already in the
    rack): orders D1 0.78 signs per instant as recorded v 1.55 with placed parts removed; D3 0.42 v 1.10; D2 1.65 v
    1.64; D4 1.20 v 1.49; D5 1.10 v 1.09. Lanes (no other parts): D1 1.36, D3 1.59, D5 0.34 (D5 includes lane s10-301, where the door had
    already fallen and the hand was empty, 63 of 324 instants). So during lowering and
    hand-open, parts already placed hide about half the signs at D1 and D3, which is where orders fall behind lanes;
    at D5 few signs are visible in either setting, matching D5 failing in both. In these phases, the large signs
    are almost never seen (0-0.26 per instant).
19. **Where a sign stays in the head camera's view at the top row** (`mechanism/tagscan/`, offline render, no
    controller change): visual-only 50 mm test tags on the destination rack's front plane, the recorded full state
    (robot, held door, parts already placed) set at head-camera instants of the four orders, head camera rendered as
    on the robot. During insertion the camera sees the rack front from 0.45 to 0.95 m. During lowering and hand-open
    (636 instants) it sees only a band from about 0.93 to 1.09 m, just below the top-row floor; the existing signs
    give 1.0 detected sign per instant there. With the test grid, 95-100% of those instants see at least one test
    tag and 81-100% (by pocket) see three or more; no single position is seen more than 36% of the time overall,
    so the signs must be spread along the band. Caveat: that band is the front of the middle-row pockets' mouths,
    so a real fixture must sit on structure (divider front edges, rails, side posts), which this scan has not yet
    checked for clearance.
20. **A buildable sign set: accurate but not buildable at the front** (`mechanism/tagscan/fixsub.py`, `clear.py`).
    Fifteen 50 mm signs, three each on four posts at the column boundaries (rack y = +/-0.1125, +/-0.3375 m) and on a
    bracket outside the rack (y = 0.68 m), at 0.93, 1.01 and 1.09 m, on the front plane. On re-rendered frames of
    top-row lowering and hand-open (504 instants, four orders), the robot's own `localize` with the attitude it used
    gives fixes at 98% of instants (now 89%), median planar error 0.3 mm and 90th percentile 4.0 mm (now 6.1 and
    17.5 mm; D1 13.4 -> 0.3, D3 8.8 -> 0.7, D5 10.0 -> 0.4). This is ideal simulated imaging, so the real gain would
    be smaller; and only instants with a logged robot fix within 0.15 s are included (504 of 636; D3 52 of 125),
    which overstates the as-built fix rate. **But the four posts collide**: with each post added as a collision box and the eight control orders'
    recorded states set, every one of the eight orders passes through a post: typically 9-16 mm (torso, wrist or
    hand), up to 25-45 mm in one bottom-row pillar placement, and 7-29 mm by the wrist and hatches while inserting
    middle-row hatches.
    Nothing can stand on the front plane at that height. The bracket outside the rack is clear (nothing within 30 mm
    in eight orders) but is seen only from D4 and D5.
21. **Which parts hide the signs, in fixes** (`mechanism/tagscan/cover3.py`: the robot's `localize` on re-rendered
    frames at every third control tick of top-row lowering and hand-open, all instants, with the true pelvis attitude
    standing in for the odometry one, which item 15 shows matters little). With the recorded state v with the parts
    already in the middle and bottom rows removed: D1 fix at 55% v 93% of instants (median/90th percentile error
    8.3/37.4 v 6.1/13.7 mm); D3 36% v 81% (8.9/13.7 v 7.6/11.1 mm); D4 89% v 94%; D2 and D5 unchanged. Removing top-row
    doors already placed changes nothing. So covering by lower-row parts mainly takes away fixes at D1 and D3
    (more time on stepping odometry), and makes the remaining fixes somewhat worse at both. (`cover2.py`, which kept
    only instants with a logged robot fix nearby, understated this: it dropped exactly the instants without a fix.)
    No contact between the held door or the right hand and any other part at any sampled lowering or hand-open
    instant (all five pockets, four orders): neighbouring doors do not touch the door being placed.
22. **Height at release: partly lateral, partly localization; the release rule is not singled out**
    (`mechanism/offsets.py`, `rest.py`; door offset from the pocket centre and door contacts with the rack at, 0.2 s
    before and 0.3 s after the first tick of hand-open; 68 order and 21 lane placements, of which placements with the
    door more than 100 mm from the pocket on any axis are dropped (4, including lane s10-301 where the door was
    already on the floor)). Pooled, lost doors sit higher (orders 90.6 v 77.5 mm), but by pocket the gap is absent
    in lanes (D3 75.1 v 75.4, D5 about 86 v 86), while in orders lost doors are also off by 10-14 mm laterally and
    17-27 mm in depth at D1 and D3. Within a pocket, door height rises with lateral offset (0.58 mm per mm of
    |lateral|, R^2 0.35 with pocket terms) and not with depth (slope 0.04, R^2 0.10). 0.2 s before hand-open 31 of
    32 lost doors and 28 of 36 seated doors already touch a V plate, mostly one plate. Perfect localization would
    remove about 5.5 mm of the lost doors' 13-14 mm height excess (offsets.py `fixed`), leaving about 8 mm; the
    sensed hand is also about 3 mm higher above its goal at release for lost doors (descending at 30-37 mm/s in
    every group). A later or height-gated release would push doors already resting on a plate further into the V,
    so the release rule is not the lever these data point to. (An earlier version of this item reported height
    following depth with R^2 0.85; that came entirely from the s10-301 row and was wrong.)
23. **Lost doors are pushed up and back in the grip during lowering** (`mechanism/grip2.py`; door minus true grasp
    point, rack frame, D1/D3/D5, medians). From the start of lowering to hand-open the door moves relative to the
    hand: orders seated +1.7 mm deeper and +3.1 mm up, lost +6.7 and +11.7; lanes seated +2.0 and +5.6, lost +3.0 and
    +7.5 (6 lost lanes, s10-301 dropped). At the start of insertion and of lowering the grip is the same in all groups (within 3 mm). Together with
    item 22 (lost doors resting on one V plate before hand-open), the sequence these data suggest is: the door
    lands on one plate early in lowering (the hand is already a median 11 mm off laterally when lowering starts and moves a
    further 10-15 mm during lowering, items 24-25), the hand keeps descending, the door rides up and back in the fingers, and
    it is let go high (and, in orders, deep). Seated doors touch a plate early too (item 24), so contact alone does not
    decide the outcome. Open: what moves the hand sideways once the door is on a plate, and how far off-centre the
    receiver captures; localization (fixes lost to covering at D1/D3, item 21) contributes but is not the main term. (The `hand_minus_goal` field
    in grip2.py's output is wrong: the logged goal is already rack-local and grip2.py converted it again; not used.)
24. **The hand moves sideways during lowering, seated and lost alike; continued walking does not explain it**
    (`mechanism/truelat.py`, `baselat2.py`, `perplace.py`, `lowcmd/`; reviewed, `mechanism/review2/findings.txt`).
    Per placement, the true grasp point's lateral change from lowering start to hand-open is about the same for
    seated and lost doors at D1 in orders (median +14.2 mm, n=3, v +14.6, n=13; `baselat.txt`), so the drift does
    not by itself separate outcomes. (Column medians in `truelat.txt`, e.g. seated D1 +0.5 -> +2.2, hide this.) The
    commanded hand target does not move. The legs keep station-keeping through lowering and hand-open (a nonzero
    walking command at every tick), but among placements that reached hand-open the sideways command barely differs
    (orders D1/D3 lost 0.119 v seated 0.112 m/s, n=10/4; lanes 0.067 v 0.051, n=2/11; an earlier version quoted
    larger gaps that came from placements whose hand never opened). The pelvis's lateral change averaged over a
    full 0.8 s gait cycle does not predict the hand's (correlation 0.05, n=85). The door touches a V plate early in
    lowering in every group (lost orders a median 0.2 s after lowering starts; 3 of 6 seated orders were already
    touching when lowering began). Holding the base still while lowering is not supported by these data.
25. **What moves the hand during lowering: partly the arm, partly changes in the position estimate; inconclusive**
    (`mechanism/esterr.py`, `jumps.py`, `jumps2.py`, `plateforce.py`; reviewed). The robot's sensed hand itself moves
    in its map during lowering (about half of the drift), and the rest follows changes in the estimate's error:
    per placement, true hand lateral change against estimate-error change, correlation -0.55 (slope -0.81, n=85;
    about 30% of the variance). In the eight control orders the estimate change in that window splits into
    corrections at camera fixes (sd 11.9 mm, about 7 fixes) and foot-odometry error (sd 7.8 mm), which partly cancel.
    Offline, dropping the fix corrections during lowering (assuming the hand follows them with a coupling k) changes
    the lateral miss at hand-open (median/90th percentile, mm) from 10.3/23.5 to 11.7-12.0/24.8-25.2 over all 33
    placements, from 16.3/24.9 to 12.7-13.1/25.4-27.9 at D1/D3, and from 16.7/26.4 to 13.8-16.1/21.2-22.1 for lost
    D1/D3 doors (k 0.7-1.0); on these 33 placements the measured coupling is weaker (slope -0.18 to -0.56), so the
    effect is small and uncertain. Recomputed plate contact forces did not explain the drift, but a CPU recomputation
    does not reproduce the recorded door dynamics, so that is a weak check. The true hand is already a median 11 mm
    off laterally when lowering starts. Summary: the lateral miss comes from about 10 mm of localization and arm
    tracking error before and during lowering; no single controller change is clearly indicated. Remaining levers:
    localization accuracy at the rack (items 15, 20, 21; front signs are not buildable) or a receiver that captures
    doors 10-20 mm off-centre (the earlier flared-V pilot showed no benefit).
