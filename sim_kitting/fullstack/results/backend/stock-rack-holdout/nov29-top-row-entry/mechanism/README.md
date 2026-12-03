# Mechanism checks on hatch and back-door placement (scorer-side diagnostics)

Written 2026-11-30 00:50 EST. These scripts read saved plant trajectories and, where noted, replay the controller on
CPU to compare what it believed with the truth. Nothing here is fed to the controller. Runs traced are from the
`nov29-stacked-holdout` candidate arm and from development pilots, so those holdout seeds are now design seeds for any
follow-up protocol: 4260328925 (S04), 147205788 (S07), 2375302795 (S09), 3776221551 (S06), 1870680879 (S03),
102410689 (S01), 2377845990 (S10), 924958522 (S12), 459324714 (S13), 2647096605 (S15).

## In-hand perception is not the problem
`inhand.py`: the controller's camera measurement of the part in the hand matched truth to 0.1-0.3 mm and under 1 deg
(back door S04, hatch S09). Rendering is idealized, so this says nothing about a real camera.

## Back door: the part pivots inside the two-finger pinch
`slip.py`, two holdout runs at finger gain 1.0: 12-13 deg of rotation in the hand during the carry, then 35-45 deg by
the end of insertion, in free air before rack contact. The controller propagates its last camera measurement by
encoders and reports 5-10 deg. Finger PD torque at gain 1.0 was 0.1-0.3 N·m against 1.4 N·m limits (not saturated).
At gain 2.2 (`stock-doorgrip-ca`, 4 pilots) torques rose to 0.3-1.4 N·m with thumb_1 clamped at its limit for the whole
carry; pivot at the end of lowering was 9 deg in the seated S07 run and 35 deg in the unseated S10 run. Mixed: the
stiffer pinch is not yet shown to control the pivot.

## Hatch: released above the open hand, not into the receiver
`release.py`, two seated pilots and two failed holdout runs: the fingers open fully in all four (encoders reach the
open command). In the failed runs the part is not on any rack surface after opening; it rests on the open middle
finger and rides out on the hand during withdrawal. In the seated runs it drops onto the shelf and receiver as the
fingers open. `place2.py`: in the failed runs the part touches one receiver wall from the end of insertion and the
lowering move leaves the hand 35-60 mm above its command. `atterr.py` (S09): the controller's pelvis pitch estimate is
within 1 deg through insertion, then 3-3.5 deg off during lowering as the true pelvis pitches back 2.5 deg, about 27 mm
of hand height at this reach; base position error stays under 16 mm. The hatch also needs the part to pass between
receiver walls that are taller (about 105 mm) than the 80 mm entry lift. An encoder-based hand trim
(`stock-handtrim-cb`) went 0 of 4 on hatch pilots and is dropped.

## Not established
Whether a receiver-aware approach (higher entry, then lower until supported), a wider receiver, or a different grasp
fixes the hatch; whether more pinch stiffness or a different grasp point fixes the back-door pivot.

## Addendum, 2026-11-30 01:55 EST — hatch seating resolved in pilots, confirmation not

- **Receiver geometry** (read from `scene.xml`, D09): two walls tilted 21 deg span depth -1..143 mm and height 24..86 mm
  with a 20 mm slot for the part's 14 mm bow; the grasp block (depth +-30, height +-19 mm) finishes under one wall
  with 5 mm vertical clearance. Lowering at full depth cannot work; the standard sequence only seats when the hand
  happens to stop about 30 mm short.
- **The thumb is the blocker.** Robot-versus-rack contacts during lowering show `thumb_1`/`thumb_2` on the pocket shelf in
  seated and failed runs alike. The thumb wraps under the hatch, the hand stops 40-60 mm above its command, and the
  part is dropped about 5 cm into the receiver. Whether it seats is then chance.
- **Two sequence changes that do not remove that contact failed and are dropped:** entering above the receiver walls
  (`stock-hatchentry-cc`, 0 of 4) and stop-lower-slide (`stock-hatchseat-cd`, 0 of 2 that reached placement).
- **Fixture change that does:** the team's existing recessed receiver with a 72 x 71 mm thumb opening
  (`onboard_top_receiver.hatch_top_receiver`, until now D03 only in the station's hatch recipe), applied to every hatch
  pocket (`stock-hatchrecess-ce`). Scorer-side settle test: 5 of 5 stable in all five hatch pockets. Pilots: 3 of 5
  seated (D09 10 mm / 4 deg, D10 26 mm / 0.6 deg, top-row D03 9 mm / 3 deg), one in-pocket at 28 deg, one timeout.
- **Release confirmation:** in those seated runs the robot's open hand stood between camera and pocket
  (`stock-hatchrecess-ce-pilot-287523004`, `head-00281.png`). A two-stage withdrawal that swings the hand down and aside
  (`stock-clearview-cf`) clears the view (`pilot-2747395228`, `head-00285.png`) and the back door then placed unaided
  (36.7 s), but the seated hatch is still unconfirmed: it sits at the top edge of the image at the waist pitch limit
  and its marks are not visible from that angle. Hatch confirmation needs a different cue or sensor.
- All of the above are development pilots on throwaway seeds. The fresh-seed test is `nov30-receiver-holdout`.

## 2026-11-30 11:45 EST — where the best cohort still fails (nov30-wrist-holdout, candidate arm, 60 runs)

All measurements below are scorer-side, from recorded plant states; none is fed to the controller. Scripts in this
folder: `pivot.py`, `orient2.py`, `turnlimit.py`, `turnfeas.py`, `pickyaw.py`, `lowertrace.py`, `hits.py`.

**By family:** B-pillar 17/20 seated; back door 8/20 (7 released but not seated, 4 lost in insertion, 1 in carry);
hatch 4/20 (9 stopped while holding, 5 released not seated, 1 insertion, 1 source).

**Hatch — the part swivels about 33° in the pinch while the fingers close.** (`pickyaw.py`)
The hand is aligned with the part to within 0–5° when closing starts. By the start of lift the part has yawed
25–35° in the hand in 8 of 19 runs (one further run 16–20°); in the rest it stays within ±10°. Every one of the
7 `orientation_not_reached` stops is one of those 8 runs. In those runs the camera's reading of the part's
orientation is correct to 0.2–1.3° (`orient2.py`), the required turn is 119–158° instead of 104–121°, and the turn
ends 35–69° short about the rack's lateral axis with wrist yaw on its −92° limit (`turnlimit.py`). The same stops
appear in the head-only arm under other names (orientation unobserved, load observation missing). Across the last
five holdout arms 37 of 100 hatch attempts ended with the robot holding the part at a stop. No hatch-path code
differs between `unitreegait-ct` and `doorpinch-cv` (independently confirmed), so the lower hatch count in this
holdout (4–5 of 20 against 8–9) is not explained by a code change; Fisher p ≈ 0.5.
An unconstrained arm+waist IK search reaches the required orientation (`turnfeas.py`), but only with waist yaw of
7–140°, so the practical fix is the grasp closure, not the turn.

**Back door — the part is knocked out of the hand's grip pose during the insert stroke.** (`pivot.py`,
`lowertrace.py`, `hits.py`) In-hand rotation is small up to the start of insert (2–11° in the unseated runs).
Top row (D01, D04, D05): the part enters only 13–62 mm above its seat (seated runs on other rows: 62–91 mm; the two
seated D04 runs: 41–45 mm), first touches the pocket's front saddle (`saddle0`, then `saddle1`) 160–180 mm short of
depth, and tips 30–100° before or instead of reaching depth. Bottom row D13 failures: the part arrives at depth
already tipped 41–48°, after touching `saddle1` or the neighbouring divider.

**B-pillar:** three failures, no common mechanism identified.

**Rack-camera pilots (`stock-rackcam-cy`, old mount 63 mm in front of the pocket, no housing body):** 7 runs.
B-pillar and back door on the middle and bottom rows: part measured on 24/24, 26/26 and 25/25 rack frames and
confirmed. A hatch tipped 25° and a back door dropped at D01 were not confirmed (correct). Two runs stopped before
the destination. No seated hatch or top-row part has been confirmed by a rack camera yet. Independent review found
three defects in this cohort (audit does not feed a rack frame; hand-clearance test mixes rack and odometry frames;
top-row hatch loses its dedicated checks) — to be fixed in the successor before any holdout.

## 2026-11-30 13:15 EST — hatch: grasp swivel fixed in pilots; bottom-row hatch is out of reach

**Staged finger closure (`stock-hatchclose-cz`, dropped).** Index and middle fingers close first, thumb after.
10 hatch pilots: 2 seated, 3 still swivelled 26–47°. The trace shows the swivel starts before the thumb arrives: the
middle finger meets the part alone and pushes it (`closeyaw.py`).

**Where the hand lands decides the swivel.** Across 57 hatch grasps from three holdout arms, with the part less than
6 mm toward +y of the grasp centre (hand frame) 15 of 33 swivelled 19–36°; from 7 mm up, 0 of 17 on the middle and
bottom source rows.

**Side aim (`stock-hatchbias-da`, option `hatch_side_aim`, staged closure off).** The grasp-centring target moves
10 mm in the part's lateral direction (+8 mm → −2 mm). 12 hatch pilots from S06, S09, S12, S15: part-in-hand yaw at
lift −2° to 13° in all 12 (0 swivels). Outcomes: middle-row destinations (D09, D10) 4 of 6 seated, 3 unaided; in the
other 2 the part was within 2–15° of seated at release and was dragged out as the hand withdrew. Bottom-row
destinations (D12, D15) 0 of 6: the hand stays about 190 mm above the seat with waist pitch, wrist roll and wrist yaw
on their limits until the timeout. One of those six ended with the controller reporting the part seen in the pocket
while it was tilted 44° and 89 mm high — a false confirmation by the controller; the scorer counted it not seated.

**Bottom-row hatch placement is outside the arm's envelope with this grasp.** Hatch seated by destination over six
holdout arms: D03 13/24, D09 12/24, D10 9/24, D12 4/24, D15 0/24. An offline multi-start IK (right arm + waist within
the controller's waist limits, pelvis as recorded) cannot reach the bottom-row seat pose with the hatch flat: best
35–38° / 84–92 mm; standing 100–300 mm further back or ±200 mm sideways does not bring both below 10° and 30 mm.
The pelvis is about 0.19 m above that seat and the walker has no crouch.

**Top-row back door.** `entryheight.py`: during the insert stroke the part is 17–63 mm above its seat (front saddle
33 mm) with shoulder roll at −129° or elbow at 83°; the arm is at its upper reach limit there.

## 2026-11-30 13:35 EST — top-row saddle ramps (`stock-saddleramp-db`): dropped

Fixture trial: a 45 mm lead-in plate from the pocket floor to the top of each top-row saddle (option
`top_saddle_ramp`, built on `hatchbias-da`). 6 top-row back-door pilots (D01, D04, D05 twice): 1 seated, 1 drop.
The part does ride the ramps, but then stops 130–140 mm short of depth against the pocket's V guide plate
(`dunnage1`) or a divider: during the stroke the hand wanders 40–90 mm sideways (true hand lateral offset from the
seat between −24 and +91 mm) and the part's web misses the 50 mm guide mouth. The front lip was one symptom; the
cause is that the arm cannot hold a lateral position at that height. The ramp is not adopted.

## 2026-11-30 14:05 EST — destination row pitch 194 mm (`stock-evenrack-dc`): dropped

Destination rows at the source rack's 194 mm pitch (1.067 / 0.873 / 0.679 m), built on `hatchbias-da`. 12 pilots over
all rows and families: 0 seated, 8 drops. On every row the hand, which travels about 100 mm above the seat during
insertion, meets the shelf of the pocket above and the insert phase never completes (it has no recovery and runs to
the 120 s timeout). The pitch is too small for this insertion path; not a reach result.

## 2026-11-30 15:45 EST — corrections to the 13:15 entry, and pilots on the 250 mm destination rack

**Correction 1 — side aim reduces the hatch swivel; it does not remove it.** Over all 44 hatch pilots run with
`hatch_side_aim` (`da`, `dc`–`dh`), 7 swivelled more than 18° (16 %), against 15 of 50 (30 %) in the holdout arms
without it. The first 12 (`da`) happened to show none. Six of the seven are from the bottom source row (S12, S15:
6 of 16); the other rows show 1 of 28. The part's lateral offset in the hand at closing still ranges from −4 to
+13 mm, so the aim is not being achieved precisely, and on the bottom source row the hand also arrives 10–12 mm
short in depth. All `orientation_not_reached` stops in these pilots (5) are among the 7 swivels.

**Correction 2 — the "false confirmation" was not a wrong measurement.** In `da` pilot S12→D12 the hatch was resting
on the open fingers 89 mm above its seat during withdrawal, then fell into the seat while the check was running and
came to rest 30 mm and 12° from the scored pose. The controller's rule (≤45 mm, ≤20°, three stable sightings) was
met by a correct measurement. The scorer rejected the placement because the part descended more than 30 mm after
release (its drop rule). Over 76 recent pilots: controller-confirmed and scorer-seated 18; confirmed but not seated
1 (this one); seated but unconfirmed 8; neither 49.

**Correction 3 — "outside the arm's envelope" was too strong for the bottom-row hatch.** D12 seated 4 of 24 on the
308 mm rack, and the IK search used one reference hand orientation. The supported statement: bottom-row hatch
placement seated 4 of 48 on the 308 mm rack and 0 of 10 pilots on the 250 mm rack.

**250 mm destination row pitch (`stock-midrack-dd` and successors; rows at 1.123 / 0.873 / 0.623 m).** 12 pilots on
`dd` over all rows: 6 seated and confirmed (B-pillar 3/3, back door 3/5 with top row 2/3, hatch 0/4).
**Hatch release (`stillopen-de`, `levelout-df`).** While the fingers open, the hand's 25 mm retreat drags the hatch
40–55 mm toward the mouth; on the way out the rising path lifts the part on the open index and middle fingers, which
lie under the flange. `de` holds the hand still during opening; `df` also backs out level for 120 mm before rising.
Top- and middle-row hatch pilots: `de` 5 of 6 seated (1 confirmed), `df` 4 of 6 seated (3 confirmed). Seated hatches
rest 5–37 mm from the scored pose against the 45–50 mm limit. Bottom row 0 of 6.
**Top-row hatch check (`hatchview-dg` dropped, `hatchwrist-dh` kept).** The head camera's dedicated top-row hatch
inspection confirmed 0 of 8 seated parts; swinging the hand aside (`dg`) did not change that (0 of 2). `dh` uses
the rack-registered wrist-camera check that the other two families use on that row: 2 of 2 seated parts confirmed,
1 drop not confirmed.

## 2026-11-30 20:03 EST — pelvis sway during insertion; three more nulls

**Sway (`sway.py`, rack-fit holdout control and rack arms, 100 runs with an insert phase).** The insertion stroke
is produced by the base walking in about 290 mm while the arm holds the hand ahead of it, so the walker is stepping
throughout. Pelvis lateral excursion (detrended, peak to peak) is about 40 mm on every row. Hand lateral excursion:
bottom row 23–25 mm (correlation with the pelvis about 0), middle row 30–36 mm, top row 41–60 mm (correlation 0.5).
Runs that did not seat: hand 59 mm (control arm) against 32 mm for runs that seated. The pocket's V guide is ±25 mm.

**Sway lead (`stock-swaylead-dp`, on `wristchain-cx`, original rack; dropped).** The arm solver is given the
target as seen from where the base will be 80 ms ahead (odometry velocity). 19 top-row pilots: hand lateral excursion
median 38 mm (18 runs; range 19–63) against 44–60 mm without it; pelvis excursion rose to 60 mm. Seated 4 of 19
(back door 1 of 12 — the same 1 of 12 as the control arm of the holdout on this rack). No gain in seating.

**Camera-guided insertion (`stock-rackguide-dn`, 250 mm rack, rack cameras; not adopted).** Translation-only
correction of the placement target from the pocket camera's view of the held part (10–24 mm lateral corrections
applied). 20 back-door pilots: 10 seated (top row 8 of 13, lower rows 2 of 7), against 20 of 40 unguided on the same
rack and cells in the holdout. Seated parts rest closer to the scored pose (2–16 mm, one at 33 mm). No gain in the
seated count; a steady-offset correction does not address a 1.25 Hz sway. Review fixes are in `rackguide2-do`
(housing moved clear of the rack walls, 30 mm authority with outlier rejection, audit with a positive control:
empty pocket rejected, seated part accepted on three exposures).

**Lower back-door entry on the 250 mm rack (`stock-lowentry-dm`; not adopted).** Entry height 48 mm instead of
80 mm on the middle and bottom rows: 12 of 27 seated against 6 of 16 without it — within noise.

## 2026-11-30 20:07 EST — correction: sway is not shown to cause the failures

The previous entry compared hand wander between seated and unseated runs pooled over all cells (32 mm against
59 mm in the control arm). `sway3.py` repeats it within each family-and-row cell and only up to the first contact
between the held part and a fixture, so a jammed part cannot inflate the number. Within cells there is no consistent
gap: top-row back door 49 mm seated against 55 mm unseated (control) and 42 against 38 (250 mm rack); lower rows
about equal. The pooled gap came from cell mix: the cells that fail most (top-row back door, bottom-row hatch) are
also where the arm is near its limits and wander is largest (55–63 mm for the bottom-row hatch). Top-row B-pillar
and hatch wander 42–49 mm and still seat. Hand wander is a property of those cells, not an established cause.

## 2026-11-30 22:23 EST — continuing after a failed part; the walker runaway that ends long orders (development runs only)

**Carry-on (`stock-carryon-dq` → `calmwalk-dr` → `carryon2-ds`, all on `wristchain-cx`, original rack).** On a
failure other than the tilt limit the controller records the failure for that order (the scorer counts it as a robot
help request), opens the hand, leaves the rack and takes the next order. Nine full 15-part development orders
(`order_pilot.py`, throwaway seeds, none registered):

| cohort | orders | attempted parts | seated = unaided | ended by |
|---|---|---|---|---|
| `carryon-dq` | 3 | 6, 6, 5 | 2, 2, 2 | walker runaway ×3 (one was first logged as a skip loop; fixed) |
| `calmwalk-dr` | 4 | 15, 7, 8, (1 stopped at part 8, score missing) | 6, 4, 4 | completed ×1; runaway ×1; signs lost at the destination rack ×2 |
| `carryon2-ds` | 2 | 11, 10 | 3, 3 | runaway ×2 |

One order (`calmwalk-dr`) ran all fifteen parts in one world: 6 seated and unaided, 4 drops, 9 given up, 894
simulated seconds, sensor replay exact. This is the first order to reach its last part.

**Walker runaway.** In most of these orders the run ends with the robot leaving the cell backwards at 1–2.7 m/s and
falling. It starts during `walk_to_source` (5 of 6 onsets; one during `insert`), empty-handed, with no contact with
anything. Localization is correct to 1–18 cm until the last second (`odomtrace.py`); the stop is reported as
`head_localization_lost` only because the robot travels more than 1.5 m without a sign in view. The same ending
occurred in 1 of 6 orders of `doorpinch-cv` before any of these changes. Before the runaway the walker is commanded
0.3 m/s forwards, leans back 8–11° and moves backwards. Limiting the empty-walk command (`calm_empty_walk`:
0.20 m/s, 0.22 rad/s) and bringing the arm to its rest pose for the empty walk (`stow_empty_arm`) did not remove
it (1 of 4 and 2 of 2 orders). Cause not established.

**Independent review of the carry-on code** found two bugs, fixed in `carryon2-ds`: when a part was given up at the
source rack the arm target was read in the destination rack's frame (about 1.4 m off) while the hand was in the
pocket — the arm now holds its joint angles, and the robot steps back 0.3 m before turning; and after a regained
localization the robot left without opening the hand. Also fixed: a finished order with skipped parts reported the
stop "released_part_seen_in_requested_pocket"; it now reports `order_finished_with_N_parts_given_up`, the score
carries `parts_given_up`, and a stop while leaving is reported with its own reason. Not yet re-reviewed.

## 2026-12-01 00:23 EST — short harness for the walker fault; three attempted fixes made it worse

**Harness (`walk_pilot.py`, cohort `stock-walklab-dt` = `carryon2-ds` plus a development-only order subset).**
A two-part order (S05 then S06, about 95 simulated seconds) reproduces the order-to-order walk. "Left the cell" =
final or minimum pelvis position outside the working area, or fallen. Tally with `walktally.py`.

| cohort (each adds to the previous unless noted) | runs | left the cell | runs with pelvis speed > 0.5 m/s |
|---|---|---|---|
| `walklab-dt` baseline | 16 | 1 | 3 |
| `governor-du`: final walk request ≤ 0.22 m/s, ≤ 0.25 rad/s, slew 0.6 m/s², 1 rad/s², all phases | 13 | 4 | 1 |
| `watchdog-dv`: + pause 2 s and clear the walker's memory when travel opposes the request | 12 | 4 | 5 |
| `uprightwalk-dw` (on `du`): + torso upright until 0.6 m from the dock | 5 | 4 | 1 |

All three are dropped; the remaining queued runs were stopped. The governor removes the fast lurches but the robot
then walks steadily backwards at about 0.15 m/s against a forward request until the signs are lost. Clearing the
walker's memory does not stop that and adds lurches. Keeping the torso upright while walking did not help in 5 runs.

**What was measured about the fault.** The controller's pitch and roll estimate stays within 1–2.5° of the truth
through a 220 s order and is 4° low at the moment of a runaway (`atttrace.py`); position within 1–18 cm. During
`walk_to_source` the torso is pitched 10–25° back in 278 of 491 one-second windows; pelvis back-lean is 4.0° in
those against 2.2° with the torso upright (correlation −0.47), and mean forward speed is about zero in both. The
walker is Unitree's legs-only recurrent controller; here the arm and waist move. Cause of the backward travel is not
established.

## 2026-12-01 01:43 EST — corrected carry-on cohort (`stock-carryon3-dx`): four development orders; registered orders launched

A second independent review (which replayed two `carryon2-ds` orders) found that the open-loop step-back added
there drove the robot 0.36–0.57 m backwards with lateral and yaw drift, to within 0.11 m of the other rack and into
contact with its side panel in one run, and that `stow_empty_arm` was not a stow (the "rest pose" was the starting
pose, which is the carry pose). `carryon3-dx` steps back only when the failure happened with the hand inside a
pocket, closed-loop on odometry (0.25 m, or the edge of the planner's free space, or 2.5 s); opens the hand even
when the signs are lost; labels a stop after a placement separately from one after giving up a part; and turns the
sham stow off. Four development orders (throwaway seeds, replay exact):

| parts attempted | seated | unaided | drops | given up | ended |
|---|---|---|---|---|---|
| 15 | 7 | 7 | 3 | 7 | reached the last part, 882 simulated s (first five parts unaided in a row) |
| 8 | 5 | 5 | 3 | 3 | signs lost standing at the destination rack |
| 6 | 3 | 2 | 1 | 4 | robot left the cell |
| 5 | 4 | 4 | 1 | 1 | robot left the cell |

Registered: `dec01-orders-carry-on` (eight orders on fresh seeds, this cohort, single arm, how each order ends is
a primary outcome). A third review of the `dx` changes was requested in parallel.

## 2026-12-01 03:23 EST — speed-estimate jump at rack changes; two more harness attempts; registered orders result

**Measured bug (`vfilt.py`).** `physics.py` differences `pose_estimate`, which is expressed in the frame of the
navigator's active rack. When the active rack changes (start of every carry and every walk to the source) the
filtered speed jumps to about −4 m/s and decays over 0.8 s; the walk request is driven to [·, 0.32, 0.32] and then
reverses. **Fixing only that made the harness worse** (`stock-framefix-dy`: 4 of 6 left the cell, peak pelvis speed
median 1.08 m/s). Replay of a failing run: with the spike gone, the navigator's own request at the start of a carry
is [0.13–0.21, 0.32, 0.32] and the robot's measured speed reaches 0.34–0.48 m/s within 1.5 s; the spurious spike had
been braking that start.
**Gentle envelope also during the carry** (`calmcarry-ea` without, `calmcarry-eb` with the speed-estimate fix):
1 of 3 and 3 of 8 left the cell; 2 of 3 and 4 of 8 runs over 0.5 m/s. Not better than the baseline's 1 of 16 and
3 of 16; remaining queued runs stopped.
**Registered orders (`dec01-orders-carry-on`, order 4, `navtrace4.py`).** During a carry the robot turned from 0°
to 95° at full yaw rate while the request was pinned at [0.2, −0.32]; it travelled 2.5 m in −x, left the planner's
map (route unavailable → zero request), drifted at about 0.1 m/s under the zero request and lost the signs. Position
error stayed under 0.1 m until then.

## 2026-12-01 04:24 EST — inside orders the middle-row back door fails where single transfers succeed

In `dec01-orders-carry-on` the third part of every order is the back door S07→D07. It was attempted in 8 orders:
2 seated (both unconfirmed), 3 left tipped 24–63° in the pocket, 3 dropped or never reached insertion. The same
transfer run on its own seated 15 of 16 in the holdouts. Unaided by position in the order: 5/8, 4/8, 0/8, 6/7, 2/7,
0/6, 2/5, 0/4, 1/3, 1/3, 0/1.

Scorer-side comparison of the path into D07 (5 order runs that reached insertion, 4 single transfers):
- No contact between the hand or the held part and the parts already standing in the neighbouring pockets.
- In the 2 order runs and 3 single runs that seated, the part is tilted 4–8° at the start of insert and the pelvis
  has walked in to 305–332 mm from the seat when lowering starts.
- In the 3 order runs and 1 single run that failed, the part is already tilted 16–23° at the start of insert (in-hand
  yaw −11° to −15° against −16° to −19°), the pelvis is still about 400 mm from the seat when lowering starts, the
  part is 26–36 mm short of depth and tilted 43–48°, and the pelvis then slides 50–150 mm sideways during lowering
  and release.
So the failing signature is the same in both settings (part turned in the hand before insertion, base stalls short
and slides); it occurred in 3 of 5 order runs against 1 of 4 single runs. Why it is more frequent inside an order is
not established.

## 2026-12-01 10:24 EST — walker identification: torso posture is what breaks the walker

**Method (`walkid_pilot.py`, cohorts `stock-walkid-e*`; development only).** In the first walk of a single-part
run the navigator's request is replaced by a script of steps (4–6 s each, 2–3 s of zero request between), the robot
never docks, and the true pelvis motion is compared with the request. `legtrace.py` confirms the walker receives
exactly one request per tick, the one the controller prints.

**Upright torso (arm in the carry pose, held still or re-solved every tick; or arm out to the side).** Forward and
backward 0.1–0.3 m/s, sideways 0.2 m/s, turning 0.3 rad/s, forward+sideways and forward+turning are followed within
0.01–0.07 m/s, peak lean 4–7°, drift under a zero request 0.02 m/s (worst 0.10). Sideways+turning and all three
together are unreliable and depend on what the robot was doing before (from standing a forward+left+turn request
does not start at all; in other instances it is followed, or the sideways speed doubles).

**Torso not upright (same script, 2 runs each):**

| posture held | drift under zero request | forward 0.2 m/s asked | backward 0.3 m/s asked | peak lean | run ended |
|---|---|---|---|---|---|
| upright, carry pose | 0.02 m/s | 0.20 | −0.31 | 4–7° | completed 84 s script |
| arm out to the side, torso upright | 0.02 m/s | 0.19 | −0.30 | 4–6° | completed |
| torso turned 30° and pitched 15° back (as when watching a held part) | **0.27 m/s backwards** (worst 0.90) | **0.03** | **−0.55** | 7–9° | signs lost after 33 s |
| arm extended low, torso 25° forward and 15° rolled (as when reaching into a low pocket) | **0.14 m/s forwards** (worst 0.63) | **0.01** | −0.18 | 11–14° | signs lost after 40 s |

The walker is Unitree's legs-only recurrent controller; it has no knowledge of the waist. Leaning or turning the
torso shifts the centre of mass and the walker steps after it. This accounts for the backward runaways while the
torso is pitched back to watch the load or look up at a shelf, for the forward request that produces no forward
travel, and for the base sliding during hand work with the torso leaning.

**Navigator-side attempts made before this was known (all on the harness / development orders):** turn-before-
travel with homing (`turnfirst-ec/ed`: 2 of 9 and 4 of 26 left the cell against 2 of 30 baseline); holding the arm
joints still while walking (`stillarm-ee/ef`: 0 of 32 on the harness, but 3 of 4 full orders ended with the robot
leaving the cell or falling); request envelope turn-or-travel (`envelope-ek`: a pure turn drifts backwards
0.13–0.25 m/s mid-order; `envelope2-el` keeps the forward request while turning: 0 of 14 on the harness, 3 of 4
full orders left the cell or fell, now around the destination rack). None adopted.

**Next (`stock-torso-en`):** scale every waist target to zero while the robot is asked to move in a walking phase
and restore it when the request is small; phases with the hand at a rack are unchanged.

## 2026-12-01 19:17 EST — "release not confirmed" in orders is mostly a correct refusal: the part is in the pocket but tilted

Scorer-side tally over the registered orders finished so far (`dec01-orders-upright-torso`, all arms, and
`dec01-orders-bounded-insert` to date). 79 parts stopped with "placement unverified by camera":

- 14 were physically seated (a missed confirmation);
- 27 were dropped;
- 38 were neither seated nor dropped. All 38 had been released; 33 lay in the assigned pocket and 5 outside it.
  For the 33 in the pocket the scorer's position error was 6–102 mm (median 45) and the **orientation error
  19–122° (median 33°)**. 18 of them are back doors, 10 pillars, 5 hatches.

So in four of five cases the camera check is right to withhold confirmation, and the commonest shape of failure is
a part left in the correct pocket at the wrong angle. One development order with rack cameras in place of the
wrist camera (`stock-rackorders-ev`, head + rack cameras) agrees: its five unconfirmed placements were all
unseated, and five more parts failed at the source for want of the wrist camera's view. Rack cameras do not raise
placement by themselves; the part's orientation at release does.

## 2026-12-01 19:23 EST — where crooked placements turn (`inhand.py`, scorer-side, registered orders to date)

Rotation of the part relative to the hand from the end of lift to the start of release, how much of that had
happened by the start of insertion, and rotation of the part in the world after release (medians, degrees):

| Family | Outcome | n | In hand, lift → release | …of which by start of insertion | After release |
|---|---|---|---|---|---|
| Pillar | seated | 70 | 14 | 12 | 8 |
| Pillar | in pocket, crooked | 11 | 37 | 32 | 28 |
| Hatch | seated | 36 | 30 | 32 | 5 |
| Hatch | in pocket, crooked | 5 | 36 | 23 | 28 |
| Back door | seated | 27 | 26 | 18 | 6 |
| Back door | in pocket, crooked | 18 | 41 | 20 | 39 |
| Back door | dropped | 14 | 43 | 26 | 130 |

- **Pillar:** crooked placements had already turned in the hand before insertion began (32° against 12°): a grasp or
  carry problem.
- **Back door:** crooked and seated placements are alike at the start of insertion (20° against 18°); the crooked
  ones turn a further ~20° *during insertion* and ~39° after release: the part is being twisted against the
  pocket as it goes in, and is let go unsupported.
- Seated parts of every family move only 5–8° after release; crooked ones 28–39°. A part that is not resting on
  the receiver when the hand opens is the common final step.

## 2026-12-01 19:43 EST — the part's pose at the moment the hand opens (`releasepose.py`, scorer-side, registered orders to date)

Relative to where seated parts of the same destination pocket come to rest (medians, quartiles in brackets):

| Family | Outcome | n | Height above rest, mm | Horizontal offset, mm | Attitude off, deg |
|---|---|---|---|---|---|
| Pillar | seated | 70 | 21 (19–25) | 13 (9–18) | 6 (4–8) |
| Pillar | crooked | 11 | 34 (30–41) | 15 (8–25) | 14 (7–15) |
| Pillar | dropped | 7 | 14 (−43–43) | 65 (49–94) | 52 (46–83) |
| Hatch | seated | 36 | 10 (4–15) | 10 (6–14) | 7 (3–10) |
| Hatch | crooked | 4 | 20 (11–34) | 35 (26–45) | 27 (22–33) |
| Hatch | dropped | 6 | 4 (1–5) | 11 (7–13) | 2 (2–2) |
| Back door | seated | 27 | 8 (3–14) | 9 (7–11) | 8 (5–11) |
| Back door | crooked | 15 | 22 (19–40) | 27 (19–39) | 30 (12–54) |
| Back door | dropped | 14 | 6 (−76–20) | 67 (62–74) | 35 (20–64) |

- The outcome is decided before the hand opens. Seated parts are released within about 10–20 mm and 8° of their
  resting pose; crooked ones are 10–15 mm higher, up to three times further off sideways and 2–4 times further
  off in attitude; dropped pillars and back doors are released about 65 mm away from the pocket position.
- Dropped hatches are the exception: released in the right pose (4 mm, 11 mm, 2°) and lost afterwards — the
  release drag already described for this family.
- The `lower` phase is a fixed 1.0 s move followed by opening, with no test that the hand or part has arrived.

## 2026-12-01 20:49 EST — the hand at release, and whether the controller knows (`releasesplit.py`, `sensedrelease.py`)

Correction to the previous entry's wording: it measured the part, not the hand. Measured now.

**True hand** (grasp point) when it starts to open, relative to where it is for seated placements of the same
pocket (medians): seated 0 mm along the insertion direction, 6 sideways, 0 up; crooked pillars −13 / 14 / +12;
crooked back doors −7 / 16 / +13; dropped pillars −29 / 38 / +13; dropped back doors −48 / 20 / −28. The part's
shift within the hand since lift is 11–13 mm for seated parts, 16–25 mm for crooked ones.

**The controller's own belief.** 25 finished registered orders were replayed from their recorded sensors alone
(the frozen replay, with a logging hook; nothing written to the run folders). Sensed hand (forward kinematics
from the encoders in the controller's map) minus its own release target at the moment it opens:

| Family | Outcome | n | Sensed error, mm (quartiles) | Over 20 mm |
|---|---|---|---|---|
| Pillar | seated | 59 | 8 (6–11) | 1 |
| Pillar | crooked | 9 | 12 (9–15) | 1 |
| Pillar | dropped | 7 | 24 (21–32) | 6 |
| Hatch | seated | 31 | 8 (6–11) | 2 |
| Hatch | crooked | 4 | 39 (28–65) | 3 |
| Hatch | dropped | 7 | 8 (7–10) | 1 |
| Back door | seated | 23 | 9 (8–12) | 1 |
| Back door | crooked | 14 | 30 (20–39) | 10 |
| Back door | dropped | 14 | 29 (22–42) | 11 |

The controller already has the information: a 20 mm test on its own hand error at release would have flagged 4 of
113 seated parts, 14 of 27 crooked and 18 of 28 dropped. It does not catch crooked pillars (turned in the hand
before insertion) or dropped hatches (released in the right pose, lost afterwards). The existing 42 mm test before
`lower` plus a fixed 1.0 s lowering is too loose. `stock-arrive-ew` (development): open only when the sensed hand is
within 16 mm of the release point, wait up to 4 s more, otherwise give the part up as not placed.

## 2026-12-01 22:04 EST — why the four zero-success cells never finish insertion (`insertstall.py`, `insertcontacts.py`)

One single transfer per cell of `stock-arrive2-ex` (development, original rack): 5 of 15 seated. The four cells
that never succeed inside orders (D05 and D04 top-row back door, D12 and D15 bottom-row hatch) all ended on the 7 s
insertion limit. Replayed from sensors (the controller's own view) and checked against ground-truth contacts:

| Cell | Controller's view at 3.6–6.9 s | Pelvis advance during insertion | What touches the destination rack |
|---|---|---|---|
| D05, D04 — back door, top row | hand 130–180 mm short of the pocket along the insertion direction; forward walk request saturated at 0.30 m/s | 0.10–0.12 m | the held part, from 2.0 s |
| D12, D15 — hatch, bottom row | hand at the pocket horizontally but 55–100 mm above its commanded height (130–180 mm above the release point) | 0.33–0.39 m | the torso, from 3.2 s (and the held part at D15) |
| D07, D08 — middle row (seated) | hand within 5–14 mm of its command throughout | 0.29 m | nothing |

- **Top-row back door:** the part jams against the rack two seconds into insertion and the robot walks against it.
  Consistent with the 250 mm rack result (top-row back door 1 of 12 → 8 of 12 seated).
- **Bottom-row hatch:** the arm cannot reach down to the pocket; the robot leans until its torso rests on the rack.
  The legs-only walker cannot crouch.

Both are geometry limits of this robot posture against this proxy rack, not perception or timing faults.

## 2026-12-01 22:43 EST — the four problem cells on the 250 mm destination rack (`stock-fitorders-ey`, development, 3 seeds per cell)

`stock-fitorders-ey` = the orders controller with the release check (`stock-arrive2-ex`) on the 250 mm rack line
(rows at 1.123 / 0.873 / 0.623 m instead of 1.181 / 0.873 / 0.565 m; hatch side aim; still release). Head + wrist RGB-D.

| Cell | Seated | How the others ended |
|---|---|---|
| D05, D04 — back door, top row | 3 of 6 | insertion limit 2, released and fell 1 |
| D12, D15 — hatch, bottom row | 0 of 6 | release position not reached 5, part not seen in hand 1 |

- Top-row back door: 3 of 6 against 0 of 2 on the original rack in the same controller (and 0 of 19 inside orders).
- Bottom-row hatch: insertion now completes, but the hand stays about 100 mm above the release point (sensed) while
  the part rests on the rack; the release check refuses, correctly. Raising the row by 58 mm is not enough, and a
  uniform three-row rack cannot raise it further without leaving too little room above the part (194 mm pitch
  seated 0 of 12 for that reason).

## 2026-12-01 23:42 EST — one family per destination row (`stock-rowfam-ez`, development, one seed per cell)

`stock-rowfam-ez` = `stock-fitorders-ey` with the destination assignment changed so that back doors go to the top
row, hatches to the middle row and pillars to the bottom row (source rack and order sequence unchanged; receivers
follow the assignment; scorer unchanged). Head + wrist RGB-D, 250 mm rack.

| Destination row | Family | Seated | How the others ended |
|---|---|---|---|
| Top | back door | 2 of 5 | release position not reached 1, insertion limit 1, release not confirmed 1 |
| Middle | hatch | 4 of 5 | part not turned to its angle 1 |
| Bottom | pillar | 2 of 5 | release not confirmed 2, part not seen in hand (dropped) 1 |

8 of 15 on one seed per cell: no better than the mixed layout's single-transfer average, and not a comparison. What
it shows is that no cell is structurally out of reach in this layout; the mixed layout had four such cells inside
orders. Not yet run as orders (disk), not reviewed.

## 2026-12-02 00:44 EST — parts lost before insertion in orders (`heldatstop.py`, `sourcemiss.py`; scorer-side, 40 registered orders)

Parts that never reached insertion, by the controller's stop reason, with the ground-truth state at that moment:

| Reason | Family | n | Part truly in the hand | Read |
|---|---|---|---|---|
| Part not seen at the source | pillar 17, back door 15, hatch 1 | 33 | — (not picked) | 29 of 33 are top-row source cells S01, S02, S04, S05 (27 % of attempts there); the robot is docked as in successful cases (0.59 m, −10°) and the part has not moved |
| Part not turned to its angle | hatch | 25 | 25 | the hatch is held, the wrist cannot bring it to the placement attitude; giving up drops it |
| Part not turned to its angle | back door, pillar | 6 | 6 | same |
| Part not seen in the hand | hatch | 15 | 1 | correct: the pinch failed or the part was lost |
| Part not seen in the hand | pillar | 7 | 5 | mostly a missed observation |
| Part not seen in the hand | back door | 5 | 1 | mostly correct |
| Lift not confirmed by camera | hatch 4, back door 2 | 6 | 6 | missed observation |

Two items carry most of it: **top-row source parts not seen (33)** and **held hatches that cannot be turned to
their placement angle (25)**. Top-row source hatches are almost never missed (1 of 58 attempts at S03 and S06),
and they are the only family with a dedicated top-row source look (`onboard_hatch_source.py`).

## 2026-12-02 01:04 EST — "part not seen at the source" on the top row is a side effect of the upright-torso change

Head-camera frames at the moment of failure show the view ending below the top source row (rows two and three
and the lower signs fill the frame); in a matching success the top row is in view. Top-row pillar and back-door
pickups that ended "part not seen at the source", by cohort, in registered orders:

| Cohort | Torso while standing at the source | Attempts | Not seen |
|---|---|---|---|
| `stock-carryon3-dx` | never held upright | 27 | 0 |
| `stock-upright3-er` | restored when the walker is not asked to travel | 19 | 0 |
| `stock-upright4-es` | held upright while the navigator's request is above threshold | 52 | 18 |
| `stock-boundinsert-eu` (same rule) | same | 28 | 11 |

The rule in `stock-upright4-es` reads the navigator's request, which still trims position and heading at the dock,
so the torso stayed upright and the head looked too low. This is a regression introduced by the cohort that was
carried forward, costing about 1.5 parts per order. `stock-srclook-fa` (development): in `walk_to_source` the
torso follows the request actually sent to the walker (zero during an observation wait), ignores heading trim
below 0.25 rad/s, and is restored whenever an observation of the current part is pending.

## 2026-12-02 02:28 EST — the held-part look was switched off by the upright-torso rule; docked look restored (`stock-docklook-fb`)

Same fault as the source look, at the destination dock. In registered orders the largest waist angle at the moment
the held part is inspected (end of `carry`) was about 1° in the upright cohorts against 10–29° in
`stock-carryon3-dx` (`waistcheck.py`): the navigator's trimming request kept the torso upright at the dock, and the
held-part gaze does not act while the torso is held upright. Hatches "not turned to their angle" per attempted
hatch: 8 % (dx), 25 % (es), 12 % (er), 14 % (eu).

`stock-docklook-fb` = `stock-srclook-fa` + the torso is restored from the first docked tick of `walk_to_source` or
`carry` and stays restored for that visit; the part is inspected only once the torso has been fully restored for
1.2 s. One single transfer per cell (row-per-family layout, 250 mm rack, development): 9 of 15 seated — hatch 5 of
5, pillar 3 of 5, top-row back door 1 of 5; no part missed at the source; median seated cycle 43 s. Not yet run as
orders at the time of writing; the torso is posed at every dock again, which is the posture in which the walker
drifts, so orders are the test.

## 2026-12-02 02:28 EST — top-row back door on the 250 mm rack enters below the guide rails (`railfront.py`)

Ruled out first, by replaying from sensors: the controller's belief of where the part sits in the hand (0–2 mm, 3°
from the truth, `inhandbelief.py`) and the hand's orientation against its command (≤ 3° during insertion,
`handrot.py`). Entry height above the seated pose, lateral offset and roll at the start of insertion do not
separate seated from failed runs either.

Measured at the tick the part's leading end reaches the front of the pocket's guide rails (back doors, 250 mm
rack, all development and holdout single transfers on disk):

| Row | Outcome | n | Lowest point of the part relative to the rail tops | Part centre relative to the rail pair |
|---|---|---|---|---|
| Top | seated | 22 | −26 mm (−31 to −24) | −26 mm (−38 to −16) |
| Top | not seated | 21 | −23 mm (−33 to −17) | −46 mm (−57 to −22) |
| Middle | seated / not | 4 / 5 | +5 mm | −43 / −38 mm |
| Bottom | seated / not | 2 / 5 | +7 / +4 mm | −38 / −51 mm |

On the top row the part arrives about 25 mm below the rail tops in every run; on the other rows it passes above
them. The top row uses a reduced entry lift (48 mm instead of 78 mm) that was set on the rack whose top row stood
58 mm higher. Whether a top-row back door goes in therefore depends on where it meets the rails.
`stock-topdoor-fd` (row-per-family) and `stock-topdoormix-fe` (mixed layout) raise the top-row back-door lift to
78 mm; the hand then works 28 mm lower than it already did on the old rack and the part passes about 31 mm under
the pocket roof. Untested at the time of writing.

## 2026-12-02 03:23 EST — docked-look latch withdrawn after review; raised entry needs an open top (development)

**Review of `stock-docklook-fb` (blocking, confirmed).** The latch read the previous phase's docked flag on the tick
the phase changed, so from the second part of an order the torso stayed posed for whole walks; and holding the
torso posed for 1.2 s at the destination dock let the robot wander 60–110 mm off it. Ten of its fifteen single
transfers had run with the torso posed through the carry, so its "hatch 5 of 5" does not show the intended design.
`stock-docklook-fb`, `-dockmixed-fc`, `-topdoor-fd`, `-topdoormix-fe` are not to be used.

**`stock-dockreq-fg` / `stock-dockreqmix-fh`** — the latch and wait removed; the request-based rule of
`stock-upright3-er` in `walk_to_source` and `carry` (torso upright while the walker is really asked to travel,
restored at dock-level trimming); top-row back-door entry lift 78 mm.
- Top-row back door, single transfers: 1 of 10 seated. The part clears the guide rails, but the wrist strikes
  `target_crossmember_0_1`, the frame's front top crossmember (underside 1.363 m, 239 mm above the top shelf),
  about 2 s into insertion (`wristgeom.py`). The rack top had been lowered from 1.48 m to 1.37 m with the rows.
- Development orders (one seed pair): row-per-family 8 and 4 unaided of 15, both ran to the last part, neither left
  the cell; mixed 5 of 11 (left the cell) and 3 of 7 (could not get back to the aisle within 60 s). No stay in
  `walk_to_source` or `carry` longer than 22 s in any of the four.

**`stock-opentop-fi` / `stock-opentopmix-fj`** — the destination rack's top restored to 1.48 m, rows still 250 mm
apart. Top-row back door, single transfers: 7 of 10 seated (insertion limit 1, release not confirmed 1, part not
seen in hand 1).

## 2026-12-02 06:03 EST — top-row back doors in the row-per-family orders are let go before the hand has come down

`dec02-orders-row-families`, row-per-family arm: 34 top-row back doors attempted, 13 seated (9 confirmed), 12 left
in the pocket tilted 20–97°, 4 released and fell.

| Outcome | n | Height above rest when the hand opens | Sensed hand error logged at release | Part turned after the hand opened |
|---|---|---|---|---|
| seated | 13 | 10 mm (6–20) | 10.1 mm (7.6–14.3) | 8° |
| tilted in pocket | 12 | 21 mm (15–27) | 18.2 mm (12.9–18.8) | 29° |
| released and fell | 4 | 26 mm | 17.9 mm | 157° |

Seated pillars and hatches in the same orders were released at a sensed error of 6–7 mm. The release check opened
the hand at the first tick the error fell under 20 mm, which for the top row (a 78 mm descent) is while the hand is
still coming down: 15 of the 16 tilted or fallen back doors were released above 10 mm sensed error, typically
within 0.1 s of the check starting. `stock-settle-fk` (development): wait for 10 mm; the 20 mm rule applies only
when the 3 s wait has run out. (The comment in that tree says "16 of 16"; the count is 15 of 16.)

## 2026-12-02 07:17 EST — in orders the robot believes its hand is lower than it is; the error follows its body-tilt estimate

**The gap is single transfers against orders.** Top-row back doors on the open-top rack (`fi`, `fk`, `fl` pooled):
released and seated 22 of 26 in single transfers, 30 of 63 inside orders, from the first back door of an order on.

**`stock-settle-fk` (wait for 10 mm of sensed error) did not help** and is dropped: in-order back doors seated 7 of 20
(`fi`: 13 of 34). Every release was under 10 mm of *sensed* error, yet tilted parts were truly 19–25 mm above rest.

**Where the height error comes from** (`zbelief.py`: orders replayed from sensors, belief against truth at each
hand-open; 87 releases of `stock-opentop-fi`):

| Releases | n | Believed hand height minus true | Pelvis pitch estimate error | Pelvis height estimate error |
|---|---|---|---|---|
| single transfers, seated | 7 | +0.2 mm | −0.08° | 1.5 mm |
| orders, seated | 53 | −2.9 mm | 0.23° | ≈ 0–2 mm |
| orders, tilted in pocket | 16 | −7.2 mm | 0.39° (up to 1.05°) | ≈ 0–2 mm |
| orders, released and fell | 10 | −12.3 mm | 1.46° | ≈ 0–2 mm |

Across all 87 releases the hand-height belief error correlates −0.86 with the pitch-estimate error (roll: −0.23).
The robot's attitude comes from gyro integration with an accelerometer correction (`onboard_state.Odometry`); a
pitch error of 1° moves the believed hand about 10 mm at this reach. The earlier statement that "the part shifts
in the hand" was an inference and is withdrawn: in-hand motion is larger in orders than in single transfers (26°
against 12°) but does not separate seated from tilted parts within orders.

**What does not fix the estimate** (offline, `attgain.py`, `foottilt.py`): lowering the accelerometer gain makes the
tilt error larger at every setting tried (0.15 to 0.02), and pure gyro integration drifts by tens of degrees over
an order; the stance foot is itself about 0.9° from flat (median), so leg kinematics is no better a reference.

**What does bring the release down: the guarded descent** (`stock-guarded-fl`, `openheight.py`). True height of the
back door above its rest height when the hand opens:

| Cohort | In orders | In single transfers |
|---|---|---|
| `stock-opentop-fi` | 19.7 mm (10.0–24.9), n=38 | 6.2 mm, n=8 |
| `stock-settle-fk` | 17.1 mm (10.0–18.3), n=13 | 5.7 mm, n=8 |
| `stock-guarded-fl` | 6.5 mm (−0.1–14.9), n=12 | 8.0 mm, n=10 |

Seated counts for `fl` are still too few to judge (in orders 6 of 12 released; single transfers 8 of 10). Eight of
its 22 guarded descents stopped within 5 mm, some probably on ramp lag rather than contact.

## 2026-12-02 07:44 EST — guarded descent lowers the release but does not seat more back doors (development)

Seven development orders of `stock-guarded-fl`: top-row back doors seated 10 of 26 (9 unaided), against 13 of 34 in
the registered `stock-opentop-fi` orders — the same rate, although the part is now released at single-transfer
height. Pillars 17 of 29 and hatches 14 of 28 in the same orders. Orders: 9, 10, 6, 3, 3, 4, 2 unaided; three of
the seven ended early (tilt 1, signs lost 2). `stock-stallguard-fm` (stall-based contact test, pillars included):
one order, 7 unaided; back doors 1 of 5 in the order and 3 of 5 in single transfers; all 15 guarded descents ended
on a stall, after 0–25 mm.

Release height is therefore not what limits the in-order back door. Checked and ruled out as well: a systematic
offset between the commanded placement attitude and the resting attitude (mean about 5°, the same as for pillars;
an apparent 14° came from comparing against a single reference run). Still open: why a back door that seats 22 of
26 times in single transfers seats about 4 in 10 inside orders. Known differences inside orders: twice the in-hand
rotation between lift and release (26° against 12°), a different grasp position in about half the picks, and the
body-tilt estimate error above.

## 2026-12-02 08:03 EST — the pick, single transfers against orders (`pickcmp.py`; `fi`, `fk`, `fl`, `fm` pooled)

| | Back door, singles (35) | Back door, orders (93) | Pillar, singles (7) | Pillar, orders (98) |
|---|---|---|---|---|
| Grasp point on the part (part frame) | 40 / −15 / 14 mm | 40 / −14 / 16 mm | 38 / −4 / 12 mm | 38 / −7 / 13 mm |
| Part to the side of the pelvis at lift | −161 mm (−179 to −134) | −113 mm (−147 to −76) | −162 mm (−167 to −141) | −128 mm (−160 to −85) |
| Part turned in the hand during extraction | 6° | 14° | 2° | 8° |
| …during insertion | 7° | 17° | 4° | 5° |

- The hand grips the part at the same place in orders as in single transfers; the earlier "different grasp
  position" was the part's offset in the hand frame, not a different grip.
- In orders the robot stands a median 35–50 mm further to one side at the source, with three times the spread.
- For bottom-row pillars the stance matters: seated 29 of 34 when within 15 mm of the single-transfer stance, 32 of
  55 otherwise. For top-row back doors it does not separate outcomes (25–47 % in every band).
- `stock-tightdock-fn` (development): docked means within 25 mm instead of 44 mm.

## 2026-12-02 09:23 EST — orders that end with the robot tilting over: it is standing on a dropped part (`falls.py`)

All 31 finished orders of the row-per-family lineage (registered `fi` and development `fk`, `fl`, `fm`, `fn`, `fo`):
8 ended on the tilt limit. In the 4 s before the body passed 25° of tilt:

| Order | Phase when it tipped | Legs or feet touching |
|---|---|---|
| `fl` part 8 | withdraw | part 11 on the floor (foot, knee) |
| `fi` part 11 | return to aisle, after giving a part up | part 9 on the floor |
| `fo` part 5 | return to aisle, after giving a part up | part 6 — the part it had just let go |
| `fo` part 11 | turning the held part | parts 5 and 10 on the floor |
| `fk` part 14 | at the source rack | part 7 on the floor (knee, foot) |
| `fo` part 6 | waiting to recover the signs, during insertion | nothing; pelvis speed 0.5 m/s, up to 2 m/s |
| `fk` part 5 | waiting to recover the signs | nothing; pelvis speed 1.1 m/s, up to 2.7 m/s |
| `fk` part 2 | waiting to recover the signs | nothing; pelvis speed 1.3 m/s, up to 2.9 m/s |

Five of the eight are the robot standing on a part that an earlier give-up left on the floor. The other three are
a different fault: the walker running away while the controller holds still to recover the signs.

Also this cycle (development, not promoted): `stock-tightdock-fn` (25 mm dock tolerance) 7 and 8 unaided in two
full orders, about 100 s longer each; `stock-placeanyway-fo` (place a held part in its pocket after an angle
give-up) acted once in four orders and three of the four ended on the tilt limit after other kinds of give-up.
`stock-nodrop-fp` extends it to "part not seen in the hand" at the destination dock.

## 2026-12-02 10:04 EST — where dropped parts actually leave the hand (`lostwhen2.py`; 423 attempted parts, 113 drops)

All finished orders of the row-per-family lineage (registered `fi`, development `fk` … `fp`). The phase in which the
part's centre first moved more than 12 cm from the grasp point:

| Where the part left the hand | Drops | Mostly |
|---|---|---|
| Hand opened on giving up | 35 | pillar "not seen in hand" at the destination dock 9; angle not reached 11; insertion limit 7 |
| While being pulled out of the source pocket | 22 | hatch 20 |
| Released at the pocket and fell | 20 | back door 10, hatch 7 |
| While being turned to its placement angle | 9 | pillar 5 |
| During the carry | 8 | |
| Other (re-grasp, insertion, source inspection, holds) | 19 | |

Corrections to earlier entries: "given up while held" was inferred from the stop reason; only 35 of the 113 drops
are a hand opened on a part that was really in it, and `stock-nodrop-fp`'s six placements after a give-up saved
none (four parts were already gone; two pillars were in the hand and still ended on the floor in front of the
rack). Its better development numbers (30 unaided of 55 attempted, drops 11) are therefore not attributable to it.

`stock-lookwait-fq` (development): a held part not seen at the destination dock is looked for for at least 2.5 s
(up to 4 s) instead of 0.8 s (up to 2 s), time for the torso to come back from upright and the gaze to centre.

## 2026-12-02 10:49 EST — what the development variants did and did not show (`three.py`), and the waist wind-up

**Wording corrected.** Earlier entries said several variants gave "no gain" or that something "is not the limiter".
Each variant targets an event that is a few percent of attempts, and four to seven development orders on unpaired
seeds cannot confirm or reject an effect of that size on unaided counts; orders of the registered cohort alone
range from 1 to 11 unaided. What can be said is whether each variant's own mechanism readout moved:

| Variant | Mechanism readout | Moved? |
|---|---|---|
| `fk` wait for 10 mm | true release height | no (17 mm against 20 mm) — a real negative |
| `fl` guarded descent | true release height of back doors in orders | yes, 19.7 → 6.5 mm; effect on seating not shown, not ruled out |
| `fn` 25 mm dock tolerance | pillar stance at the source; turning in the hand during extraction | yes for pillars: −146 mm against −118 mm (single transfers −162), 5.9° against 10.1°; back door and hatch unchanged; n = 11 per family |
| `fo`, `fp` place after give-up | parts kept off the floor | not tested: the change met two parts that were really in the hand |
| `fq` longer look | held parts "not seen" | not moved: 3 of 4 misses were held parts, with the waist at 30–39° |

**Waist wind-up.** In the registered cohort 6 of 10 "not seen in hand" stops at the destination were parts truly in
the hand, 4 of those with the waist at 28–37°; in `fq` 3 of 3 at 30–39°. While the torso is held upright the motor
target is scaled to zero downstream, but the reach solver keeps solving with the waist, so its waist command runs
to the yaw limit (about −34°) during a loaded walk and the torso swings there when it is released at the dock,
turning the head camera away from the hand. `stock-nowindup-fr` (development): while the torso is held upright the
arm solves alone and the waist command returns to neutral. Readout: the waist angle at destination arrivals.

**Hatches lost while leaving the source pocket:** 27 of 150 that were in the hand at the end of lift, in orders;
only two hatch single transfers exist in this lineage, so the comparison with single transfers is not yet made.

## 2026-12-02 12:15 EST — hatches lost on leaving the source pocket: an order-only fault tied to where the robot stands

**Single transfers against orders** (row-per-family lineage, hatch in the hand at the end of lift): lost during
extraction 0 of 22 in single transfers (20 new ones on `stock-opentop-fi`: 15 seated), 29 of 166 in orders.

**By stance** (`hatchex.py`; where the hatch is to the side of the pelvis at lift; single transfers stand at −131 mm):

| Side offset in orders | Lost during extraction |
|---|---|
| −110 mm or beyond (as in single transfers) | 1 of 27 |
| −110 to −80 mm | 2 of 32 |
| −80 to −40 mm | 7 of 51 |
| nearer than −40 mm | 19 of 56 |

By position in the order: the first hatch (part 2) 15 of 38, then 6 of 38, 3 of 35, 5 of 29, 0 of 26.

**The robot knows.** Replayed from sensors (`srcbelief.py`, `srcbelief2.py`): its planar position estimate at the
moment it closes the hand is within a few millimetres of the truth in orders and single transfers alike. Its own
distance from its docking goal at that moment is 19 mm (16–24) in single transfers and 34–38 mm in orders, above
the 44 mm docking tolerance in about a third of order picks (36 of 105), and the docked flag is false in half.
The grasp simply proceeds on a timer. `stock-centred-fu` (development): the hand closes only once the robot is
within 25 mm of its docking goal, waiting up to 3 s.

## 2026-12-02 12:15 EST — release height re-measured after the hand has opened (`afteropen.py`); `stock-bundle-fs` blocked in review

Review of `stock-bundle-fs` found that the open phase raised the hand back to the release height while the
fingers opened, undoing the guarded descent; that guard state could survive into a later release and bypass the
release check; that the stall rule always stopped at about the same depth; and that the 25 mm tolerance also
applied at the aisle waypoint. `stock-bundle2-ft` corrects all four. `stock-bundle-fs` is not to be used.

The earlier readout was taken when the hand starts to open. Measured when it has opened (`stock-opentop-fi`
orders): pillars are at their rest height (0.0 mm, 2 of 32 above 12 mm) although released 24 mm above it, and
seat 26 of 32; back doors are still 7.0 mm above rest, 14 of 38 above 12 mm, and seat 17 of 38. A pillar let go
high simply drops into place; a back door often stays hung up. Release height is therefore not the pillar's
problem, and the back door's is what it lands on.

Also: `stock-nowindup-fr` reduced the torso swing after arrival (30° or more in 16 % of arrivals against 28 %) but
not the torso angle at inspection (25° or more in 18 % against 15 %) nor held parts "not seen" (4 of 47 against 6
of 120); it is left out of the bundle.

## 2026-12-02 13:44 EST — gating the grasp on the stance does not fix the stance (`stock-centred-fu`, `-stance-fv`, `-stance2-fw`)

- `stock-centred-fu` (close the hand once within 25 mm of the dock goal, wait up to 3 s): dock error at close 24 mm
  against 34–38 mm; hatches lost at extraction 0 of 12. Review of its successor `stock-stance-fv` (blocking) showed
  why that readout is weak: at the rack the dock error swings by 30–100 mm as the walker steps in place, the test
  fired on a single tick, 5 of 13 full waits ended further off than they began, one full wait took an order to the
  unseen-travel limit, and a cleared navigator route was read as zero error. `stock-stance-fv` is not to be used.
- `stock-stance2-fw` (error averaged over 0.3 s under 30 mm; wait ends when the robot is moving unseen): 46 grasps,
  26 ended steady (mean error 29 mm), 12 unseen (41 mm), 8 on time (56 mm). Hatch stance −62 mm (registered cohort
  −77 mm, single transfers −131 mm) and hatches lost at extraction 3 of 15: neither readout moved. Four development
  orders: 11, 7, 5 of 15–13 unaided and one ended at part 2.
- Where the stance difference comes from (`yawlift.py`, 202 hatch picks in orders, 22 in single transfers): along
  the rack the hatch is 141 mm from the pelvis in single transfers and 88 mm in orders, a 53 mm shift, larger
  than the robot's own dock error on either side (19 mm and 34 mm); heading differs by about 1°. Hatches lost at
  extraction by shift along the rack: within 15 mm 2 of 26; 15–40 mm 2 of 34; beyond 40 mm 29 of 138. The robot
  reaches its dock from opposite sides in the two cases and settles short on the side it came from.
- The navigator's integral trim is not saturated at the racks in orders (`srcbelief3.py`).

What this leaves: the robot holds a rack position only to within about ±40 mm, because its only way of standing
is to keep stepping, and the hatch pick does not tolerate that. A check on the grasp can pick a moment but not
make the stance. The structural options are a standing controller for hand work, or a pick that tolerates the
offset.

## 2026-12-02 14:45 EST — the stance difference is a sideways error the walker no longer corrects after the first part

`stock-lineup-fx` (reach the point straight out from the dock within 30 mm before the final approach): the part's
position along the rack at lift did not move toward the single-transfer value (hatch −74 mm, back door −98 mm;
registered cohort −93 and −125; single transfers −141 and −152). The corner-cutting explanation is wrong.

By source cell (`alongpos.py`): the first part of every order (S08) is picked from the single-transfer stance
(−165 mm, quartiles −175 to −155, n=42); every later pick stands 10–77 mm further along the rack than the same
cell in single transfers.

By phase (`shiftwhen.py`, registered cohort): at the end of `walk_to_source` the robot stands in the same place
for the first part and for later parts (−111 and −118 mm). During the 1.5 s of `reach_pre` the first part's robot
moves 56 mm sideways onto its docking point (−167 mm) and stays there; for later parts it does not move (−115 mm)
and is still about 50 mm off at the lift. The docking tolerance (44 mm) lets the robot be declared docked with
that error either way; what differs is that the walker answers the navigator's small sideways request (about
0.08 m/s) at the start of an order and not afterwards.

`stock-sidestep-fy` (development): at a source dock a sideways error over 20 mm is requested at 0.13 m/s at least.

## 2026-12-02 15:23 EST — a minimum sideways request moves the stance part of the way (`stock-sidestep-fy`, development)

Four development orders, 44 picks after the first part. Part's position along the rack from the pelvis at lift:

| | Registered cohort | `stock-sidestep-fy` | First part / single transfers |
|---|---|---|---|
| Later parts, all families | −125 mm | −139 mm | −156 to −165 mm |
| Hatch | −93 mm | −117 mm (−126 to −109) | −141 mm |
| Pillar | −125 mm | −141 mm | −165 mm |
| Back door | −125 mm | −141 mm | −152 mm |

Hatches lost on leaving the source pocket: 1 of 14 (registered cohort 5 of 44; whole lineage 29 of 166). The
readout moved in the intended direction by 15–25 mm, about half the gap. `stock-sidestep2-fz` (development): the
same with a 12 mm threshold and 0.16 m/s.

## 2026-12-02 15:43 EST — the stronger side-step setting is not better (`stock-sidestep2-fz`, development)

Two development orders, 26 picks after the first part: −143 mm at the end of `reach_pre` but −132 mm at the lift
(quartiles −151 to −90, wider than before); hatch −98 mm. The 20 mm / 0.13 m/s setting of `stock-sidestep-fy`
(−139 mm at the lift, hatch −117 mm) is the one taken to review.

## 2026-12-02 20:03 EST — where released top-row back doors come to rest (`doorland.py`; 16 registered orders of `stock-opentop-fi`)

59 back doors were released at the top row and did not fall; 28 seated.

| | Seated (28) | Not seated (31) |
|---|---|---|
| Sideways from the shelf centre | +1 mm (−1 to +6) | −6 mm (−43 to +28) |
| Depth | −123 mm (−130 to −121) | −140 mm (−150 to −115) |
| Roll | 0° (−4 to 0) | −7° (−30 to +29) |
| Rests on | both guide rails and a saddle, 26 of 28 | one rail with the shelf or a divider, or neither rail, in most |

A seated back door sits astride both rails of the pocket's V insert within a few millimetres sideways. The ones
that do not seat have come down 30–40 mm to one side and lie against one rail, the shelf or a divider, rolled
over. The receiver accepts a sideways error of only about ±10 mm; inside orders the release is that accurate about
half the time. Candidates: a receiver that centres the part over a wider range (taller, more open guides), or a
more accurate sideways release.

## 2026-12-02 20:42 EST — a wider, more open V insert makes single transfers worse (`stock-widev-ga`, development)

Back-door pockets with the guide plates 35 mm either side, 90 mm long, leaning 34° (mouth 120 mm instead of
73 mm), entry 14 mm higher. Ten top-row back-door single transfers: 4 seated (the current cohort: 7 and 8 of 10).
Four of the six failures were released in the pocket and came to rest 35–48° off; the more open plates no longer
hold the part upright. Dropped. The receiver has to do two things — catch a part that arrives 30–40 mm to one
side, and hold it upright once it is in — and opening the same two plates trades one for the other. A lead-in
above the original plates is the remaining fixture idea; not built.

## 2026-12-03 05:46 EST — why later parts of an order differ from the first: arm configuration (confirmed), and it is not the stance cause

- Single transfers of the current lineage seat 46 of 64; orders 111 of 225. By order position: first part 13 of 16 unaided; the hatch at position 2 6 of 16 with 8 drops (5 of 5 as a single transfer).
- From the second part on the arm reaches the same hand poses in other joint configurations (`armref2.py`, `firstlater.py`, `armbranch.py`): largest joint difference from the per-pocket single-transfer reference at hand-close 53° median, within 15° in 1 of 162; first parts 8°.
- Cause (`whenleave.py`, `physics.py` walk_to_source): the empty hand's position follows the pelvis but its commanded orientation stays fixed in the rack's frame, so the arm twists as the robot turns. A joint-space reset alone (`stock-armreset2-gc`) is undone during the walk. With the orientation fixed to the body (`stock-armreset3-gd`) the difference falls to 23° and the pelvis pitch spread on arrival halves.
- Registered comparison (`dec03-orders-arm-posture/RESULT.md`): mechanism confirmed, placements equal, stance unchanged (49 → 41 mm against 13 mm on first parts). Not adopted.
- Weak, unregistered: a back door seats 4 of 18 times when a neighbouring pocket holds an unseated part, 16 of 35 when no neighbour has been placed (`neighbours.py`).
- Open: what holds the stance off after the first part. Next check: the walking trim (`velocity_integral`, `filtered_v` in `physics.py`) carried from part to part.

## 2026-12-03 10:07 EST — the stance error after the first part is leftover walking trim (confirmed); placements still equal

- Sensor replays of four registered orders with a hook (`trim.py`): the controller's sideways walking trim (the clipped integral of earlier requests, `velocity_integral`) is +0.10 m/s when the first part reaches the source dock and a median −0.05 m/s for later parts, against a request of 0.03–0.07 m/s.
- Dropping that trim once per part on arrival, when it opposes the request (`stock-posture3-gh`; earlier forms ge, gf, gg were corrected after two reviews), brings the stance error from 51 to 32 mm; with the arm changes the arm is 21° from the single-transfer configuration (93° in the control of that study).
- Registered (`dec03-orders-posture-trim/RESULT.md`): both mechanisms confirmed, placements equal where both arms attempted (49 v 52 of 101; seated share identical). The pick now resembles a single transfer; the orders-versus-singles gap is therefore not on the pick side.
- Torso yaw of 25° or more at the end of the carry is the held-part look, not a fault: parts carried that way were placed unaided as often as the rest (`waistcarry.py`).
- Next checks (build nothing first): outcome split by family on matched positions; the robot's sideways offset from the destination pocket at hand-open for back doors, single transfers against orders, seated against not; then the trim on arrival at the destination dock.
