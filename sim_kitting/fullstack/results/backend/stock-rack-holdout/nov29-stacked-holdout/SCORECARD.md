# Scorecard — Nov 29–30 reach, gaze, receiving-insert and top-row work

Written 2026-11-30 00:30 EST. Every number is from real MuJoCo Warp physics runs listed in `results.json` /
`results-table.md` of the named study. Nothing here is a Nissan acceptance result. Nissan supplied KPI categories
but no numeric targets in the handoff, so no pass/fail is stated.

## What was tested

| Item | Value |
|---|---|
| Robot | Unitree G1 (29 DoF + Dex3 hands), right hand only; joint PD at 250 Hz on GPU, controller at 50 Hz |
| Physics | MuJoCo Warp 4.0.1 / Warp 1.19.0, RTX 5090, 1 world, 4 ms step, no resets, no mocap/weld, no applied external forces |
| Sensors consumed by the controller | 1 head RGB camera (640×360, 42° vertical FOV, ≤30 Hz, torso-fixed, pitched ~47° down); joint encoders (position, velocity); pelvis gyro and accelerometer. No depth, no wrist camera, no force/tactile. |
| Sensor idealizations | No encoder/IMU noise; camera latency modelled as zero; rendered images |
| Fiducials | 49 AprilTag 36h11 signs (22 per rack, 4 floor, 1 wall). Unchanged in all arms: no tag-count minimization was attempted in this work. |
| Part instrumentation | Proxy parts 85–99 g with 4 painted dots, 3 raised datum posts with coloured spheres, 2 badge marks, printed serial labels |
| Locomotion actually executed | Unitree RL walker (LSTM, `walk_weights.npz`) every tick; SONIC planner/encoder/decoder (ONNX, CPU) blended in only mid-carry (262 tracker calls in a typical full cycle) |
| Navigation actually executed | A* over a hand-built rack map + P-controller twist, AprilTag PnP fixes fused with IMU/foot odometry. Not Nav2, not RTAB-Map. |
| Manipulation | Scripted phase machine ("code as policy"); new in the candidate: waist + arm local IK, torso gaze servo, lower top-row entry |
| Training episodes | 0 human video, 0 teleoperation, 0 simulation episodes for this work; pretrained walker and SONIC checkpoints used as supplied |
| Inference compute | Controller on the workstation CPU (i9-14900K): policy update median 2.0 ms, p95 12.3 ms in one candidate run. Jetson: not measured. |
| Machine load | Shared with ~16–30 unrelated teammate GPU jobs throughout (GPU 95–96 %); wall-clock figures are contaminated. Simulated time is primary. |

## Single transfers, all 15 cells, 2 fresh seeds per cell (`nov29-stacked-holdout`, final)

Control = original system `stock-noparttag-bb` (pilot rack: receiving inserts in D07–D09 only).
Candidate = `stock-placegaze-bz` (waist + arm reach, held-load/placement gaze, lower top-row entry) **and** receiving
inserts in all 15 pockets. Not a single-factor comparison.

| KPI (per attempted part, n = 30 per arm) | Control | Candidate |
|---|---|---|
| Quality — drops (floor contact or ≥30 mm unsupported fall) | 11/30 (95 % CI 0.20–0.56) | 14/30 (0.28–0.66) |
| Performance — physically seated | 1/30 (0.001–0.17) | 5/30 (0.06–0.35) |
| Performance — verified unaided placements | 1/30 | 5/30 |
| Seated but robot asked for help | 0 | 0 |
| Interventions (robot help requests) | 29/30 | 25/30 |
| Help requested while the part was still securely held | 9 | 6 |
| Part lost at / never left the source rack | 6 | 1 |
| Cycle time of unaided placements, simulated s | 40.0 (n = 1) | median 36.3, range 33.5–41.2 (n = 5) |
| Throughput incl. failed attempts, unaided parts per simulated hour | 3.4 | 12.6 |
| Real-time factor under shared load | 0.65 | 0.59 |
| Sensor replay bit-exact (commands reproduced from recorded sensors) | 30/30 | 30/30 |

By family (seated/attempted): B-pillar 1/10 → 4/10; back door 0/10 → 1/10; hatch 0/10 → 0/10.
By destination row: top 0/10 → 0/10; middle 1/10 → 3/10; bottom 0/10 → 2/10.

With n = 30 per arm, 5 vs 1 seated is not a statistically reliable difference (two-sided Fisher exact p ≈ 0.19), and
drops did not improve. The candidate is not a reliability result.

## Reach solver alone (`nov29-whole-body-reach`, final, one factor)

| n = 30 per arm | `stock-noparttag-bb` | `stock-wbreach-bt` |
|---|---|---|
| Seated | 3/30 | 5/30 |
| Unaided | 3/30 | 4/30 |
| Drops | 15/30 | 10/30 |
| Left at source rack | 8 | 0 |
| Still held at help request | 5 | 10 |

## Continuous 15-part orders (`nov29-stacked-shipments`, final, 3 orders per arm)

No order in either arm got past its second part. Each arm: 4 parts attempted of 45 requested, 2 seated, 1 unaided,
1 drop, 41 unattempted. Completed 15-part orders: 0/3 and 0/3.

## Station

- Baseline through the real UI before any change (recipe "Full rack · three part families", S08): placed unaided,
  39.48 simulated s, 47.4 s wall, 8 s setup, live stream 15.5 fps to two simultaneous viewers (one 6.3 s stall at
  start), seven-view film rendered in 68 s.
- After registering the experimental recipe and restarting the service (user-approved, station idle): S08 placed
  unaided, 34.26 simulated s, 45.9 s wall, audit "Verified", seven-view film rendered in 58 s.
- Operator page shows live spectator frames during a run and recorded films afterwards; the controller's own camera is
  labelled separately from rendered replays.

## Root causes established, with evidence

1. Arm-only IK was asked for unreachable hand poses on top and bottom shelves (20–300 mm short with joints at limits)
   and answered with multi-radian single-tick jumps. Waist + arm local IK removed source-rack losses.
2. A joint-rate limiter on its own is harmful (0/8 seated, 5 drops; stopped for cause).
3. Held parts were cropped at the image corner during load checks; a torso gaze servo fixed this in pilots, and must be
   held through the joint-space wrist turn.
4. The pilot rack can hold the scored seated pose in only 7 of 15 destination pockets (scorer-side settle test);
   with inserts in every pocket it is 15 of 15.
5. Top-row insertion was commanded 80 mm above the place height, beyond reach; lower entry produced the first top-row
   seated placements in pilots (not reproduced in the 10 top-row holdout runs).

## Open problems (measured, unresolved)

- **Hatch (0/10):** grip is rigid and orientation good to release. In every traced failure the lowering move does not
  lower: the hand stays 35-60 mm above its command with the part touching the V-receiver from the end of insertion, and
  a finger is still on the part during withdrawal, which drags it out. The one traced seated run was just as high at
  release, so height alone does not separate success from failure. A 15-20 mm lateral miss was measured, but the seated
  run was further off laterally than a failed one, so it is an unsupported hypothesis; an encoder-based hand trim built
  on it went 0 of 4 in pilots and is dropped. Whether the fingers fail to open or hook on the pull-back is not yet known.
- **Back door (1/10):** the part pivots 35-45 deg inside the two-finger pinch after the wrist turn while the controller
  propagates its earlier camera measurement by encoders. A stiffer pinch gave 1 unaided placement in 4 pilots, which is
  within run-to-run noise (the same control cohort scored 3/30 and 1/30 on two fresh seed sets).
- **Top row (0/10):** in the holdout all ten top-row parts were physically lost at insertion or release; none was
  seated-but-unconfirmed. Separately, in development pilots three top-row parts did seat and were then not confirmed,
  and the head frames show the torso-fixed camera pointed away from the pocket; that confirmation limit is pilot
  evidence only.
- **Continuous orders:** any help request ends the order; per-transfer reliability is far below what 15 consecutive
  transfers need.
- **Not attempted:** sensor/tag minimization, perturbation studies, 2 kg payload, Jetson timing, seven-view films for
  research runs, operator/developer UI changes.

## Update 2026-11-30 03:00 EST — receiver holdout and failure budget

`nov30-receiver-holdout` (final, 30 fresh-seed transfers per arm, all cells): control `stock-placegaze-bz` vs candidate
`stock-clearview-cf` (back-door finger gain 2.2, recessed thumb-opening receiver in every hatch pocket, two-stage
clear-view withdrawal).

| n = 30 per arm | `stock-placegaze-bz` | `stock-clearview-cf` |
|---|---|---|
| Seated | 5/30 (0.06–0.35) | 6/30 (0.08–0.39) |
| Unaided | 4/30 | 4/30 |
| Drops | 13/30 (0.26–0.63) | 13/30 (0.26–0.63) |
| Seated but help requested | 1 | 2 |
| Seated by family (B-pillar / back door / hatch) | 2 / 2 / 1 | 3 / 1 / 2 |
| Unaided cycle, simulated s (median, range, n) | 35.8 (33.6–48.3, n=4) | 39.0 (35.2–58.3, n=4) |

No measurable difference. The development pilots of these changes (8 of 15 seated) did not carry over to fresh seeds.
Pooled over all holdouts so far: original system 4/60 seated; reach + gaze + inserts stack and its successor 16/90.

Failure budget over those 90 stack attempts (`nov30-receiver-holdout/failure-budget.json`, scorer-side):

| Where the attempt ended | B-pillar | Back door | Hatch | All |
|---|---|---|---|---|
| Seated, unaided | 9 | 4 | 0 | 13 |
| Seated, robot asked for help | 0 | 0 | 3 | 3 |
| Released but not seated | 9 | 6 | 10 | 25 |
| Still held, camera or localization stop | 3 | 4 | 9 | 16 |
| Lost at source (grasp, lift, extract) | 0 | 8 | 3 | 11 |
| Lost in carry or wrist turn | 7 | 2 | 2 | 11 |
| Lost during insertion | 2 | 6 | 3 | 11 |

Failures are spread over every phase. The shared factor under test next is that the robot steps in place through all
hand work; `stock-stand-ch` uses the SONIC tracker's standing mode in those phases (pilots only so far).
The user approved further fixture changes and wider GPU use on 2026-11-30.

## Update 2026-11-30 03:50 EST — the stack moved failures downstream; carry losses are exposure on long sideways walks

Failure budget by where each attempt ended (scorer-side), original system (60 attempts: the control arms of
`nov29-stacked-holdout` and `nov29-whole-body-reach`) against the stack (90 attempts):

| Where it ended | Original, n=60 | Stack, n=90 |
|---|---|---|
| Lost at source | 24 | 11 |
| Lost in carry or wrist turn | 1 | 11 (B-pillar 7, back door 2, hatch 2) |
| Lost during insertion | 11 | 11 |
| Released but not seated | 6 | 25 |
| Still held at a stop | 14 | 16 |
| Seated | 4 | 16 |

The stack roughly halved source losses and quadrupled seated placements, but total drops stayed near 45 % because parts
that now leave the source are lost later. In all 11 carry losses the waist command was quiet at the moment of loss;
those runs carried for a median 18.6 s and 3.9 m against 6.7 s and 1.3 m in seated runs. The navigator turns the robot
to face the destination rack and walks it sideways along the aisle with lateral and yaw commands at their limits; the
far-column cells S02 and S11 travel 4.5–5.4 m that way. The original system rarely got a part far enough to be exposed
to this.

Standing with the feet planted (SONIC tracker standing mode): during source grasp it cut true pelvis speed from
170–205 mm/s to 36–53 mm/s and height bounce from 9–10 mm to under 1 mm; held through destination hand work it fell
over (`stock-standblock-ci`: 1 of 6 seated, 2 tilt-limit stops, 4 drops) and is dropped.

Running: `nov30-stand-source-holdout` (60 per arm, lost-at-source primary) and `nov30-pillar-carry-holdout`
(B-pillar finger gain 1.0 → 1.6, 40 per arm, carry losses primary). Registration times are corrected in
`REGISTRATION-TIMES.md`.

## Update 2026-11-30 06:15 EST — two more holdouts, release-check measurement, depth channel

**`nov30-stand-source-holdout` (final, 60 per arm, all cells).** Standing with planted feet during the source grasp:
control `stock-clearview-cf` 21/60 seated (0.23–0.48), 7 unaided, 13 drops; candidate `stock-standsource-cj` 17/60
seated, 4 unaided, 18 drops. Lost at source (the preregistered outcome): 8 vs 5. No benefit; dropped.
By family the control seated B-pillar 8/20, back door 2/20, hatch 11/20: the recessed hatch receiver holds up on fresh
seeds (0/10 before it), but none of the 11 seated hatches was confirmed by the camera.

**`nov30-pillar-carry-holdout` (final, 40 per arm, B-pillar cells only).** B-pillar finger gain 1.0 → 1.6:

| n = 40 per arm | gain 1.0 (`stock-clearview-cf`) | gain 1.6 (`stock-pillargrip-ck`) |
|---|---|---|
| Seated | 8 (0.09–0.36) | 23 (0.41–0.73) |
| Unaided | 5 | 13 |
| Drops | 10 | 8 |
| Lost in carry or wrist turn (preregistered primary) | 4 | 3 |
| Still held at a camera stop | 18 | 7 |
| Seated by source cell S02/S05/S08/S11/S14 | 0/3/4/0/1 of 8 | 4/5/7/1/6 of 8 |

The preregistered primary outcome barely moved. The gain came from the camera-stop row: with the weak pinch the part
rotates in the hand beyond the window the vision routine searches, and the robot stops while holding it. One trial
logged a nonzero return code; it was a lock collision between two workers and the run is scored.

**Release-check measurement** (independent review, CPU replays against ground truth): camera pose error at the pocket
is a median 14–22 mm from robot FK with the dead-reckoned base, 10–17 mm from sign outlines in the same exposure
(outliers to 162 mm), and 1.6–2.4 mm (max 9) when the camera is registered to the rack from depth at the sign pixels.
The existing "three consecutive measurements within 6 mm" rule cannot pass on the first two. `stock-combined2-cq`
registers from depth throughout the release check, freezes the reach solver's waist contribution while the open hand
swings out of view, and applies the hand-clearance test in the same frame. This uses the depth channel of the one
head camera (profile `head-rgbd`); the colour-only profile is no longer the working configuration.
Offline rule validation over 28 `cq` runs (`rulereplay.py`): 11 seated, 6 confirmed by the existing rule including 3
hatches; 4 of the 5 unconfirmed are top-row parts with no in-tolerance measurement at all (the camera cannot see the
top row); a longer-window rule would have recovered 1 with 0 false accepts and is not adopted.

**Dropped after testing:** standing through destination hand work (fell), source-side standing (no benefit),
sign-outline camera pose (no better than FK), encoder hand trim, over-receiver hatch entry, stop-lower-slide.

**Running:** `nov30-combined-holdout` (60 per arm, `stock-clearview-cf` vs `stock-combined2-cq`, both `head-rgbd`) and
`nov30-continued-orders` (four continuous 15-part orders per arm; the candidate records a help request and continues
when only the release confirmation is missing).

## Update 2026-11-30 07:20 EST — combined holdout and continued orders (final)

**`nov30-combined-holdout`** — 60 fresh-seed transfers per arm, all 15 cells, both arms on the single head RGB-D camera
(`head-rgbd`). Control `stock-clearview-cf`; candidate `stock-combined2-cq` (B-pillar finger gain 1.6, depth-registered
release measurement, waist frozen during the clear-view swing, gaze from the final approach leg).

| n = 60 per arm | Control | Candidate |
|---|---|---|
| Seated | 12 (95 % CI 0.11–0.32) | 20 (0.22–0.47) |
| Unaided | 7 (0.05–0.23) | 13 (0.12–0.34) |
| Drops | 18 (0.19–0.43) | 11 (0.10–0.30) |
| Robot help requests | 53 | 46 |
| Seated but help requested | 5 | 7 |
| Seated / unaided by family: B-pillar | 8 / 7 of 20 | 10 / 7 of 20 |
| Seated / unaided by family: hatch | 4 / 0 of 20 | 8 / 5 of 20 |
| Seated / unaided by family: back door | 0 / 0 of 20 | 2 / 1 of 20 |
| Seated / unaided by destination row: top | 2 / 0 of 20 | 7 / 0 of 20 |
| Seated / unaided by destination row: middle | 6 / 3 of 20 | 9 / 9 of 20 |
| Seated / unaided by destination row: bottom | 4 / 4 of 20 | 4 / 4 of 20 |
| Unaided cycle, simulated s (median, range, n) | — | 39.0 (33.3–64.5, n=13) |
| Unaided parts per simulated hour incl. failures | — | 18.6 |
| Sensor replay bit-exact | 60/60 | 60/60 |

Every direction is favourable, and no single difference is statistically firm at this size (two-sided Fisher exact
roughly 0.15 for seated, 0.2 for unaided and for drops). Two things stand out in the candidate arm: every part seated
on the middle and bottom rows was confirmed by the camera (13 of 13), including the first unaided hatch placements in
any holdout (5), while none of the 7 parts seated on the top row was confirmed; and the back door remains at 2 of 20.
Candidate failure budget: still held at a stop 13, released but not seated 12, lost at source 8, lost in insertion 4,
lost in carry or turn 3.

Across the night's fresh-seed holdouts: original system 4/60 seated and 4/60 unaided; this cohort 20/60 and 13/60.

**`nov30-continued-orders`** — four continuous 15-part orders per arm (one world, no resets), `head-rgbd`.
`stock-combined2-cq`: parts attempted 2, 2, 5, 2; seated 8 of 11 attempted; best order placed four consecutive parts
unaided (B-pillar, hatch, back door, B-pillar) before a localization stop on the fifth. `stock-continue-cr` (continue
with a help request when only the release confirmation is missing): attempted 1, 3, 2, 2; seated 4 of 8; the continue
path was never exercised because each order ended on a different kind of stop. Completed 15-part orders: 0 of 8.

**Pilots only, not adopted:** re-presenting a held part to the camera before asking for help
(`stock-represent-cs`): 2 of 10 seated on hatch-heavy cells and the recovery fired once without rescuing the part.

**Largest remaining losses:** top-row release confirmation (7 seated parts unconfirmed; the torso-fixed camera cannot
see the pocket), back-door handling (2 of 20), and stops while the part is still held (13).

## Update 2026-11-30 07:40 EST — station recipe for the combined cohort; bottom-row localization losses

- **Station.** `stock-combined2-cq` is installed as the experimental recipe `combined2-cq` ("combined cohort, head RGB-D
  release check"); the service was restarted while idle (user-approved) and all pages return 200. A real order through
  the station on the depth profile (S09 hatch, fresh seed) ran with audit status Verified and rendered its seven views,
  and failed: the robot hit the tilt limit at 18.8 simulated seconds. Real-time factor was 1.58 with the GPU otherwise
  idle. Live stream 15.6 fps to two viewers.
- **Localization-lost stops cluster on bottom-row cells.** Of the 11 `head_localization_lost` stops in
  `nov30-combined-holdout` (4 control, 7 candidate), 8 are S11, S12 or S15 during the carry and 3 are bottom-row
  sources at insertion; the gaze servo was inactive in all but two. In a CPU replay of one (S12→D12) the controller's
  position estimate moves steadily in the opposite direction to a saturated lateral command while only 0–1 signs are
  in view, then no sign is seen for 2.5 s. Whether the walk or the single-sign pose estimate is at fault is not
  established. Seated by destination row in the candidate arm: top 7/20, middle 9/20, bottom 4/20.
- **Back door** (2 of 20 in the candidate arm) fails at every stage: 6 at the source, 4 during insertion, 4 released
  but not seated, 4 stops while held.

## Update 2026-11-30 08:30 EST — gait holdout (final) and replication of the current best cohort

**`nov30-gait-holdout`** — 60 fresh-seed transfers per arm, all cells, `head-rgbd`. Control `stock-combined2-cq`
(Unitree walker with the SONIC tracker blended into the mid-carry); candidate `stock-unitreegait-ct` (Unitree walker
only; the SONIC tracker is not in the executed control path).

| n = 60 per arm | SONIC-blended carry | Unitree walker only |
|---|---|---|
| Seated | 19 (95 % CI 0.20–0.45) | 24 (0.28–0.54) |
| Unaided | 13 | 15 (0.15–0.38) |
| Drops | 14 | 14 |
| `head_localization_lost` stops (preregistered) | 4 | 3 |
| Lost in carry or wrist turn (preregistered) | 4 | 0 |
| Tilt-limit stops | 1 | 0 |
| Carry duration, simulated s (median / 90th pct / max) | 10.6 / 18.3 / 79.2 | 9.4 / 13.4 / 17.5 |
| Unaided cycle, simulated s (median, range, n) | — | 34.9 (33.4–45.7, n=15) |
| Unaided parts per simulated hour incl. failures | — | 22.9 |
| Seated / unaided by family (of 20): B-pillar, hatch, back door | 8/7, 9/6, 2/0 | 13/12, 8/1, 3/2 |

Localization-lost stops did not change. Carry losses went from 4 to 0 and the long, wandering carries disappeared
(maximum 79 s → 17.5 s); seated and unaided are slightly higher and drops are equal. None of these differences is
statistically firm. Removing the SONIC blend does not cost cycle time in this cell.

**Replication.** `stock-combined2-cq` has now been run on two independent fresh seed sets: 20/60 seated, 13 unaided,
11 drops (`nov30-combined-holdout`) and 19/60, 13, 14 (`nov30-gait-holdout`). Pooled: 39/120 seated (32.5 %),
26/120 unaided (21.7 %), 25/120 drops (20.8 %). The original system: 4/60 seated, 4/60 unaided, 26/60 drops.

## Update 2026-11-30 10:05 EST — back-door grip holdout (final); first confirmed top-row placements in pilots

**`nov30-door-pinch-holdout`** — back-door source cells only, 8 fresh seeds per cell per arm, `head-rgbd`, both arms
carrying with the Unitree walker only. Control `stock-unitreegait-ct` (flange grasp shared with the hatch); candidate
`stock-doorpinch-cv` (B-pillar finger posture, pick offset and wrist orientation; finger gain 1.6).

| n = 40 per arm | Flange grasp | B-pillar-style grip |
|---|---|---|
| Seated | 6 (95 % CI 0.06–0.30) | 17 (0.27–0.59) |
| Unaided | 5 | 13 (0.19–0.49) |
| Drops | 11 | 14 (0.21–0.52) |
| Seated but help requested | 1 | 4 |
| Seated / unaided by cell S01→D01 | 1 / 0 of 8 | 4 / 0 of 8 |
| S04→D05 | 0 / 0 | 0 / 0 |
| S07→D07 | 1 / 1 | 7 / 7 |
| S10→D13 | 4 / 4 | 6 / 6 |
| S13→D04 | 0 / 0 | 0 / 0 |
| Unaided cycle, simulated s (median, range, n) | — | 41.2 (33.9–43.4, n=13) |

The grip change lifts back-door seating from 15 % to 43 % (two-sided Fisher exact about 0.01). It does not reduce
drops, and two cells remain at zero in both arms: both place into top-row pockets D04 and D05. Candidate failure
budget: released but not seated 12, lost in insertion 5, lost at source 3, held at a stop 3.

**Wrist camera for the top-row release check (development pilots, throwaway seeds).** A wrist RGB-D camera
registering itself to the rack from its own depth succeeded on 2 of about 50 attempts (`stock-wristcheck-cw`).
Carrying the head camera's rack registration of the same instant to the wrist camera through the encoder kinematics
between the two cameras (`stock-wristchain-cx`) gave 23–44 registrations per run and the first camera-confirmed
top-row placements of the project: a B-pillar at D02 (40.9 s) and a back door at D04 (36.8 s); 2 of 3 seated top-row
parts confirmed. The fresh-seed test is `nov30-wrist-holdout` (running; arms use different sensor profiles and the
added device is stated in its protocol).

## Update 2026-11-30 11:30 EST — wrist-camera holdout and continuous orders (final); station recipe

**`nov30-wrist-holdout`** — 60 fresh-seed transfers per arm, all cells. Control `stock-doorpinch-cv` on `head-rgbd`
(one head RGB-D camera); candidate `stock-wristchain-cx` on `head-wrist-rgbd` (adds one wrist RGB-D camera, 12 g case +
3 g bracket, used for the top-row release check with rack registration chained from the head camera through encoder
kinematics). Both arms: B-pillar-style grip for B-pillar and back door, Unitree walker only (no SONIC), receiving
inserts in all pockets, recessed hatch receivers.

| n = 60 per arm | Head camera only | Head + wrist camera |
|---|---|---|
| Seated | 28 (95 % CI 0.34–0.60) | 29 (0.35–0.62) |
| Unaided | 21 (0.23–0.48) | 28 (0.34–0.60) |
| Drops | 10 (0.08–0.29) | 10 (0.08–0.29) |
| Robot help requests | 39 | 32 |
| Seated but help requested | 7 | 1 |
| Seated / unaided by family (of 20): B-pillar | 14 / 12 | 17 / 17 |
| hatch | 5 / 2 | 4 / 3 |
| back door | 9 / 7 | 8 / 8 |
| Seated / unaided by destination row (of 20): top | 7 / 1 | 6 / 5 |
| middle | 15 / 14 | 15 / 15 |
| bottom | 6 / 6 | 8 / 8 |
| Unaided cycle, simulated s (median, range, n) | 35.9 (33.7–44.8, n=21) | 39.4 (33.1–49.8, n=28) |
| Unaided parts per simulated hour incl. failures | 30.5 | 37.4 |
| Sensor replay bit-exact | 60/60 | 60/60 |

The added camera leaves seating and drops unchanged and converts seated parts into confirmed ones: top-row unaided
1 → 5 of 20, overall unaided 35 % → 47 %. Its unaided cycles are about 3.5 s longer at the median. Hatch seating was
lower in both arms (5 and 4 of 20) than in the three earlier holdouts of comparable cohorts (8, 9 and 8 of 20); the
cause is not established. Failure budget in both arms: released but not seated 13, held at a stop 10–11, lost in
insertion 3–6, lost at source 1–4, lost in carry 1.

**`nov30-orders-best`** — six continuous 15-part orders per arm (one world, no resets; any help request ends the
order). Head only: parts placed unaided before the stop 4, 2, 3, 1, 1, 0 (11 of 17 attempted seated, 1 drop).
Head + wrist: 1, 3, 2, 1, 1, 0 (8 of 14, 4 drops). Completed orders: 0 of 12; none passed its fifth part.

**Station.** `stock-wristchain-cx` is installed as the recipe `wristchain-cx` ("best cohort, head + wrist RGB-D"); the
service was restarted while idle. A real order through the station (S07 back door, fresh seed) placed unaided in
40.86 simulated s, 1.3 mm from the scored seat, audit status Verified, with seven rendered views and the head and wrist
controller-camera recordings. Its control path contains no SONIC tracker calls.

**Across the night, fresh seeds, all cells:** original system 4/60 seated, 4/60 unaided, 26/60 drops; best cohort
29/60, 28/60, 10/60.

**Direction agreed with the user (2026-11-30):** cameras fixed to the racks are preferred over a wrist camera; both are
acceptable; optimise reliability first, then execution time. Next: destination-rack cameras for the release check on
all rows, then for guiding insertion; source-rack cameras for the pick; continuing an order after a failed part.

## Update 2026-11-30 18:30 EST — three-arm rack-fit holdout (final): no overall gain

**`nov30-rack-fit-holdout`** — 60 fresh-seed transfers per arm, same seeds in every arm, profile head + wrist RGB-D,
180 of 180 trials run, no crashes, sensor replay bit-exact 180 of 180. Registered contrasts: rack − control is the
rack effect, candidate − rack the controller effect, candidate − control the system effect.

| n = 60 per arm | Control: `wristchain-cx`, 308 mm rack | Rack: same controller, 250 mm rack | Candidate: `rackfit-dj`, 250 mm rack |
|---|---|---|---|
| Seated | 32 (95 % CI 0.41–0.65) | 33 (0.42–0.68) | 32 (0.40–0.66) |
| Unaided | 27 (0.33–0.58) | 32 (0.40–0.66) | 29 (0.35–0.62) |
| Drops | 13 | 10 | 11 |
| Help requests | 33 | 28 | 31 |
| B-pillar seated / unaided (of 20) | 16 / 16 | 17 / 17 | 16 / 16 |
| Back door (of 20) | 7 / 7 | 12 / 11 | 8 / 6 |
| Hatch (of 20) | 9 / 4 | 4 / 4 | 8 / 7 |
| Top-row back door seated (of 12, primary) | 1 | 8 | 6 |
| Middle + bottom-row back door seated (of 8) | 6 | 4 | 2 |
| Hatch seated by row: top / middle / bottom (of 4 / 8 / 8) | 3 / 6 / 0 | 0 / 4 / 0 | 2 / 6 / 0 |
| Hatch twisted in the hand after extract (> 18°, of 20; registered mechanism metric) | 6 | 7 | 2 |
| Hatch `orientation_not_reached` stops | 6 | 7 | 2 |
| Controller confirmed, scorer not seated | 1 | 1 | 0 |
| Seated, not confirmed | 5 | 1 | 3 |
| Unaided cycle, simulated s (median) | 37.0 | 38.9 | 38.4 |

**Reading.** Seated counts are equal across arms; neither the 250 mm rack nor the candidate is adopted, and
`wristchain-cx` stays on the station.
- *Rack effect:* top-row back door 1 of 12 → 8 of 12 (and 6 of 12 in the candidate arm). On the middle and bottom
  rows the back door fell from 6 of 8 to 4 and 2 of 8; in every traced failure there the wrist touches the shelf
  above during insertion (239 mm clear height instead of 297 mm). The 250 mm rack is a trade, not a gain.
- *Controller effect:* the hatch twist in the hand fell from 13 of 40 to 2 of 20 with `hatch_side_aim`, and the
  `orientation_not_reached` stops match one for one. Hatch seated counts (9, 4, 8) are within noise of each other;
  the same controller on the same rack seated 4 of 20 hatches in the previous holdout and 9 of 20 here.
- *Bottom-row hatch:* 0 of 24 across the three arms.
- *Confirmed but not seated (2 of 180):* a B-pillar that fell 67 mm from the open hand into its seat (scorer's drop
  rule), and a back door resting 18° off (controller tolerance 20° total angle; scorer tilt limit 15°).

**Run-to-run noise.** For B-pillar and back door the rack and candidate arms run identical code on identical seeds
(every candidate change is gated on the hatch). Their outcomes disagree in 13 of 40 pairs (9 seated only in the rack
arm, 4 only in the candidate arm). Single-run outcomes are therefore not reproducible at the level a 3–12 run pilot
or a 20-per-family cell can resolve. From here: about 20 runs on the targeted cells before forking a cohort, and
about 60 per arm on the targeted cells to confirm, with the mechanism metric primary.

**Pilot claims that did not replicate** (stated to the user earlier, now withdrawn): "hatch on the top and middle
rows from about 40 % to 9 of 12" — control seated 9 of 12 on those rows here, candidate 8 of 12; "250 mm rack:
6 of 12 seated in pilots, top-row back door 2 of 3" as evidence of an overall gain.

**Rack-mounted cameras (pilots only; `stock-rackcam3-dl`, profile `head-rack-rgbd`).** One RGB-D camera
(1280×720, 58° vertical) in the rear upper corner of each destination pocket, 245 mm behind the seat point, with a
42×42×23 mm collision housing; no wrist camera. Mount chosen from the measured swept volume of arm, hand and held
part (`swept.py`) and offline locator accuracy (`mountscan.py`: 0.4–0.5 mm, 0.0–0.1°). 7 pilots: 5 seated, all 5
confirmed by the rack camera (part measured on 127 of 128 frames), including a top-row hatch, back door and
B-pillar; one dropped part not confirmed (0 of 44 frames); one run stopped before the destination; no contact with
any housing; replay exact. A first mount at the front of the pocket ceiling (`rackcam2-dk`) was struck by the wrist
on every insertion and is dropped. Offline (`insertscan.py`) the same camera measures the held part to about 1 mm
and 1° over the last 40–65 mm of insertion and through lowering. Not modelled: mounting error, noise, latency.

## Update 2026-12-01 03:23 EST — continuous 15-part orders with carry-on (registered): 0 of 8 reached the last part

**`dec01-orders-carry-on`** — eight continuous orders on fresh seeds, one physical world each, no reset of robot, parts
or inventory. Cohort `stock-carryon3-dx`: the current best controller (`wristchain-cx`, original rack, head + wrist
RGB-D) plus *carry-on* — a failed part is recorded as a robot help request for that part, the hand opens, the robot
leaves the rack and takes the next order (the tilt limit still ends the order) — and a gentler walk request on the
empty walk. Single arm, as registered. 8 of 8 orders run, no crashes, sensor replay exact 8 of 8. Scorer unchanged.

| Order | Parts attempted | Placed unaided | Seated but help requested | Drops | Help requests | Never attempted | Ended | Simulated s |
|---|---|---|---|---|---|---|---|---|
| 1 | 8 | 1 | 0 | 3 | 7 | 7 | signs lost inside the cell | 451 |
| 2 | 6 | 4 | 1 | 1 | 2 | 9 | robot left the cell | 355 |
| 3 | 5 | 3 | 0 | 1 | 2 | 10 | robot left the cell | 286 |
| 4 | 3 | 0 | 0 | 1 | 3 | 12 | robot left the cell | 167 |
| 5 | 7 | 2 | 0 | 3 | 5 | 8 | signs lost inside the cell | 393 |
| 6 | 10 | 3 | 1 | 3 | 7 | 5 | robot fell | 532 |
| 7 | 10 | 3 | 1 | 3 | 7 | 5 | robot left the cell | 517 |
| 8 | 11 | 5 | 0 | 3 | 5 | 4 | robot fell | 573 |
| **All** | **60 of 120** | **21** | **3** | **18** | **38** | **60** | **0 of 8 reached the last part** | **3274** |

"Left the cell": final pelvis outside x −1.6..1.2 m, y −1.6..3.2 m. "Fell": pelvis below 0.6 m.
By family, of parts attempted: B-pillar 14 of 23 unaided (4 drops); hatch 6 of 20 (6 drops); back door 1 of 17
(8 drops; 3 more seated with a help request). 23.1 unaided parts per simulated hour over the time actually run.

**Reading.** Carry-on lets an order continue past a failed part: orders reached 3–11 parts, against at most 5 when
any help request ended the order (`nov30-orders-best`). No order reached its last part. Six of eight ended with the
robot leaving the cell or falling, two with the signs lost inside the cell. The per-part unaided rate over attempted
parts is 35 % (21 of 60), below the 45–47 % of single transfers; the back door in particular placed 1 of 17 unaided.
Reporting notes from the post-registration review (`dec01-orders-carry-on/REVIEW.md`) are applied: unaided is the
headline, seated-but-help-requested is shown separately, and how each order ended is taken from the final state.

**The walking fault (open).** Development work on a short two-part harness (details and scripts in
`nov29-top-row-entry/mechanism/README.md`): position and attitude estimates stay within centimetres and 1–2.5° of
truth; at each change of rack the navigator's speed estimate jumps to about 4 m/s for 0.8 s because positions are
differenced across two rack frames; at the start of a carry the navigator asks for full sideways speed and a
full-rate turn together and the walker overshoots the request (0.34–0.48 m/s against 0.15–0.2 m/s); in other runs it
walks backwards against a forward request. The walker is Unitree's legs-only recurrent controller driven with a
moving arm and waist. Six attempted cures (gentler empty-walk request, tucked arm, command governor, progress
watchdog, upright torso while walking, speed-estimate fix with or without a gentler carry) were each no better or
worse than the baseline on the harness and are not adopted. Cause not established.

## Update 2026-12-01 16:43 EST — keeping the torso upright while walking (registered three-arm orders)

**Cause found (walker identification, development runs; `nov29-top-row-entry/mechanism/README.md`).** The walker is
Unitree's legs-only controller. With scripted walk requests it follows forward, backward, sideways and turning
requests within 0.01–0.07 m/s when the torso is upright. With the waist turned 30° and pitched 15° back (as when
watching a held part or looking up at a shelf) it drifts backwards at 0.27 m/s under a zero request and gives
0.03 m/s for a 0.2 m/s forward request; with the torso leaning 25° forward it drifts forwards. Position and
attitude estimates were not at fault.

**`dec01-orders-upright-torso`** — continuous 15-part orders, the same eight fresh seeds in each arm, head + wrist
RGB-D, original rack, scorer unchanged. Control `stock-carryon3-dx` (the carry-on cohort of the previous study).
Upright A `stock-upright4-es` and Upright B `stock-upright3-er` add one module that scales every waist target to
zero while the robot is asked to walk between racks and restores it otherwise; they differ in when the torso is
restored (A keeps it upright through camera waits and holds, B restores it whenever the robot is not asked to
travel). 24 of 24 orders have a result; sensor replay exact 24 of 24.
*Amendment:* eight launches crashed before any simulation step with a GPU out-of-memory error (another user's jobs
held 29–31 of 32.6 GB); per the registered rule they were relaunched once with the same seeds
(`AMENDMENTS.md`; the crashed folders are kept).

| 8 orders per arm | Control | Upright A | Upright B |
|---|---|---|---|
| Orders that reached the last part | 1 | 3 | 1 |
| Ended with the robot fallen or outside the cell | 6 | 2 | 3 |
| Ended with the signs lost inside the cell | 1 | 3 | 4 |
| Parts attempted (of 120) | 47 | 96 | 72 |
| Parts placed unaided | 17 | 35 | 28 |
| Seated but help requested | 3 | 1 | 7 |
| Drops | 15 | 32 | 20 |
| Help requests | 29 | 61 | 43 |
| Simulated time, s | 2420 | 4880 | 3964 |
| Unaided parts per simulated hour | 25.3 | 25.8 | 25.4 |
| Parts attempted per order, by seed | 4, 2, 2, 6, 8, 15, 5, 5 | 15, 15, 8, 14, 8, 10, 15, 11 | 14, 8, 15, 8, 6, 8, 2, 11 |
| Unaided per order, by seed | 2, 0, 1, 2, 4, 4, 1, 3 | 6, 7, 4, 2, 4, 3, 5, 4 | 3, 2, 6, 4, 3, 4, 1, 5 |

**Reading.**
- Upright A attempts about twice as many parts per order as the control (96 against 47; more on 6 of 8 seeds, equal
  on 1, fewer on 1; median difference +7 parts) and places about twice as many unaided (35 against 17). Three of
  its eight orders reached the last part against one. With eight orders per arm the count of orders reaching the
  last part does not separate the arms on its own (3 against 1); the per-seed parts attempted do.
- Falls and leaving the cell fall from 6 of 8 to 2 of 8 (A) and 3 of 8 (B); they are not eliminated.
- What ends upright orders is now mostly losing the signs while standing inside the cell, typically at the eighth
  part (the first bottom-row hatch), where the torso leans furthest during hand work and the walker, which steps in
  place, drifts. Hand work with a leaning torso is not addressed by this change.
- The unaided rate per attempted part (36 %, 36 %, 39 %) and per simulated hour (25–26) is the same in all arms: the
  change makes orders longer, not placements better.
- Upright A is at least as good as Upright B on every outcome and is the variant carried forward for orders.
- No order placed all fifteen parts. Best order: 7 unaided of 15 (Upright A).

**Not adopted along the way (development harness and orders):** gentler empty-walk request alone, command governor,
walker-memory watchdog, upright torso only on the approach, speed-estimate fix at rack changes, turn-before-travel,
holding the arm joints still, turn-or-travel request envelope, fixed leg stance (the robot tips 17–20° within
2.5 s of holding the legs at the standing pose).

## Update 2026-12-01 17:29 EST — what ends upright orders, the cost of carry-on in drops, and one correction

Scorer-side analysis of `dec01-orders-upright-torso` (no new runs).

**Signs lost inside the cell = an insert phase with no time limit.** All seven upright orders that ended this way did
so during `insert` at a bottom-row hatch pocket (D12 as part 8, or D15 as part 14), after 10.3–18.9 s in a phase
that normally takes 3.65 s. In that time the pelvis moved 0.33–0.44 m net, while the summed per-tick odometry path
that the blind-travel bound uses reached 1.5–3.0 m, because the robot steps in place. The order then ends on the
localization bound. The bound itself is unchanged; the next cohort gives the part up after 7 s in `insert`.

**Carry-on costs drops.** In Upright A, 32 of 96 attempted parts were dropped. 18 of those 32 were parts the robot
was holding when it gave up (orientation not reached 9, load observation missing 7, others 2): giving up opens the
hand where it is. The other 14 were released at the pocket and fell. Before carry-on the comparable figure was 5
drops in 31 attempted parts (`nov30-orders-best`). Released parts lie in the aisle; in 4 of the 12 upright orders
that ended early a foot or knee touched a part on the floor in the last seconds, including one of the five that
ended with the robot outside the cell or fallen.

**Correction.** The entry above lists "fixed leg stance (the robot tips 17–20° within 2.5 s of holding the legs at
the standing pose)" among things that do not work. That test only showed that *switching from stepping to fixed
joint targets mid-step* tips the robot; it tipped before any torso lean was applied, so it says nothing about
standing with a leaning torso, and nothing about a proper standing controller.

**Registered:** `dec01-orders-bounded-insert` — control `stock-upright4-es` against `stock-boundinsert-eu` (7 s limit
on `insert`; torso also upright while waiting to recover the signs), eight orders per arm on fresh seeds.

## Update 2026-12-01 21:23 EST — a time limit on insertion (registered orders)

**`dec01-orders-bounded-insert`** — continuous 15-part orders, the same eight fresh seeds per arm, head + wrist RGB-D,
original rack, scorer unchanged. Control `stock-upright4-es`. Candidate `stock-boundinsert-eu`: the insert phase
gives the part up after 7 s (it had no limit), and the torso is also brought upright while waiting to recover the
signs. 16 of 16 orders have a result; sensor replay exact 16 of 16; no crashed starts. Independent review of the
candidate: `REVIEW.md` in the study.

| 8 orders per arm | Control | Candidate |
|---|---|---|
| Parts placed unaided (of 120) | 31 | 39 |
| Unaided per order, by seed | 0, 4, 5, 4, 5, 5, 2, 6 | 1, 6, 5, 8, 6, 4, 6, 3 |
| Seated but help requested | 5 | 9 |
| Parts attempted | 92 | 106 |
| Orders that reached the last part | 1 | 6 |
| Ended with the signs lost inside the cell | 3 | 0 |
| Ended with the robot fallen or outside the cell | 3 | 2 |
| Drops | 32 | 28 |
| — released at the pocket and fell | 9 | 6 |
| — given up while the part was held | 23 | 22 |
| Help requests | 61 | 67 |
| Simulated time, s | 4786 | 5081 |
| Unaided parts per simulated hour | 23.3 | 27.6 |

**Reading.**
- Unaided parts, paired by seed: the candidate placed more on 5 seeds, the same on 1 and fewer on 2 (+8 in total).
  That is a modest difference that eight orders do not settle.
- The change does what it was built for: no candidate order ended with the signs lost inside the cell (3 in the
  control). "Reached the last part" rises largely because one way of ending an order was removed; it is not by
  itself evidence of better placement.
- The time limit fired 13 times: D04 back door 5 (the last part of the order), D12 hatch 3, D15 hatch 2, D02
  pillar 1, D05 back door 1, D07 back door 1. None of those parts seated: 6 were dropped, 4 lay in the pocket
  unseated, 3 elsewhere. The reviewer's concern about the back-out is consistent with this (six drops in thirteen
  give-ups) but the run does not isolate it.
- The same control cohort reached the last part in 3 of 8 orders in the previous study and 1 of 8 here, with 35
  and 31 unaided: order-level counts move this much between sets of eight seeds.
- Two candidate orders still ended with the robot outside the cell. No order placed all fifteen; best 8 unaided.
- Most drops in both arms (22–23 of about 30) are parts the robot was holding when it gave up, not parts released
  at a pocket.

**Carried forward:** `stock-boundinsert-eu` as the orders cohort, with the reviewer's change (leave the waist where
it is while the hand is in a pocket) to be made in its successor.

## Update 2026-12-02 05:43 EST — one family per destination row on the open-top 250 mm rack (registered orders)

**`dec02-orders-row-families`** — continuous 15-part orders, the same eight fresh seeds per arm, head + wrist RGB-D,
scorer unchanged. 24 of 24 orders have a result; sensor replay exact 24 of 24; no crashed starts.
- **Control** `stock-boundinsert-eu`: current orders cohort, original rack (rows 308 mm apart), mixed layout.
- **Mixed** `stock-opentopmix-fj`: rows 250 mm apart with the rack top at 1.48 m; release check; corrected torso rule;
  top-row back-door entry lift 78 mm; hatch side aim; still release. Mixed layout.
- **Row per family** `stock-opentop-fi`: identical to Mixed except the destination assignment — back doors to the
  top row, hatches to the middle, pillars to the bottom.
Independent review of both candidates before registration: nothing blocking (see the mechanism notes).

| 8 orders per arm | Control | Mixed | Row per family |
|---|---|---|---|
| Parts placed unaided (of 120) | 37 | 33 | **49** |
| Unaided per order, by seed | 3, 8, 7, 5, 5, 4, 2, 3 | 3, 4, 7, 1, 2, 6, 5, 5 | 6, 8, 7, 11, 7, 5, 1, 4 |
| Seated but help requested | 8 | 3 | 4 |
| Parts attempted | 104 | 95 | 105 |
| Orders that ran to the last part | 4 | 3 | 6 |
| Ended with the robot fallen or outside the cell | 3 | 2 | 2 |
| Drops | 31 | 36 | 31 |
| — given up while the part was held | 26 | 26 | 21 |
| — released at the pocket and fell | 5 | 10 | 10 |
| Top-row source part not seen (pillar, back door) | 8 of 28 | 0 of 27 | 2 of 28 |
| Simulated time, s | 5079 | 5150 | 5441 |
| Unaided parts per simulated hour | 26.2 | 23.1 | 32.4 |
| Cycle time of unaided placements, median s | 44.8 | 46.2 | 46.2 |

Unaided / seated / attempted by destination row and family:

| Row | Family | Control | Mixed | Row per family |
|---|---|---|---|---|
| Top | back door | 6 / 7 / 17 | 5 / 5 / 16 | 9 / 13 / 34 |
| Top | pillar | 2 / 3 / 7 | 5 / 5 / 6 | — |
| Top | hatch | 0 / 4 / 7 | 2 / 3 / 5 | — |
| Middle | back door | 2 / 4 / 8 | 0 / 0 / 8 | — |
| Middle | pillar | 8 / 8 / 16 | 11 / 11 / 16 | — |
| Middle | hatch | 5 / 5 / 16 | 5 / 6 / 16 | 20 / 20 / 35 |
| Bottom | back door | 4 / 4 / 7 | 0 / 0 / 6 | — |
| Bottom | pillar | 10 / 10 / 13 | 5 / 5 / 12 | 20 / 20 / 36 |
| Bottom | hatch | 0 / 0 / 13 | 0 / 1 / 10 | — |

**Reading.**
- **Primary (layout only), row per family against mixed:** 49 against 33 unaided; by seed more on 4, equal on 1,
  fewer on 3 (differences +3, +4, 0, +10, +5, −1, −4, −1). The total favours the row layout but one seed carries
  ten of the sixteen; eight orders do not settle it.
- **Row per family against control:** more on 5 seeds, equal on 2, fewer on 1 (+12 in total). This comparison
  bundles the layout with every other change.
- **Secondary, mixed against control:** 33 against 37. The rack and controller changes taken together did **not**
  help in the mixed layout. Back doors on the middle and bottom rows went from 6 of 15 unaided to 0 of 14 on the
  new rack line, and bottom-row pillars from 10 of 13 to 5 of 12; the release check refused 9 placements there.
  The row layout avoids those cells rather than fixing them.
- The source-look correction holds in orders: top-row source parts not seen 0 of 27 and 2 of 28, against 8 of 28
  in the control.
- In the row layout the weakest row is the top-row back door (9 unaided, 13 seated of 34); hatches in the middle
  row and pillars on the bottom row place 56–57 % unaided. Best order: 11 of 15 unaided with one drop.
- Falls and exits are unchanged (2–3 of 8 in every arm). Most drops are still parts the robot was holding when it
  gave up. No order placed all fifteen parts.
- The row layout is a change to the task (no hatch ever goes to the bottom row), a proxy choice pending Nissan's
  layout.

**Carried forward:** `stock-opentop-fi` as the orders cohort. Open: top-row back door; middle/bottom back doors on
the 250 mm rack line (needed only for mixed layouts); the held-part look at the destination dock (inactive in all
arms); give-ups that drop the held part; falls and exits.

## Update 2026-12-02 17:23 EST — a minimum sideways request at the source dock (registered orders): stance moved a little, hatch losses did not fall

**`dec02-orders-sidestep`** — continuous 15-part orders, the same eight fresh seeds per arm, head + wrist RGB-D,
row-per-family layout on the 250 mm open-top rack, scorer unchanged. Control `stock-opentop-fi`. Candidate
`stock-sidestep-fy`: at a source dock a sideways error over 20 mm is requested at 0.13 m/s at least. 16 of 16
orders have a result; sensor replay exact 16 of 16; no crashed starts. Independent review before registration:
nothing blocking.

Primary outcomes were the mechanism readouts (ground truth from the recorded trajectories, outside the controller).

| | Control | Candidate |
|---|---|---|
| **Part along the rack from the pelvis at lift, parts after the first** (first part: about −160 mm) | −129 mm (−153 to −89), n=107 | −136 mm (−162 to −102), n=93 |
| — hatch | −116 mm | −130 mm |
| — pillar | −108 mm | −132 mm |
| — back door | −140 mm | −147 mm |
| **Hatches in the hand at lift, lost during extraction** | 3 of 37 | 6 of 32 |
| Parts placed unaided (of 120) | 52 | 54 |
| Unaided per order, by seed | 4, 8, 5, 7, 6, 9, 6, 7 | 9, 8, 6, 8, 6, 2, 5, 10 |
| Parts attempted | 120 | 105 |
| Seated but help requested | 6 | 4 |
| Drops | 29 | 31 |
| Orders that ran to the last part | 8 | 6 |
| Ended with the robot fallen, or the signs lost | 0 | 2 |
| Unaided / seated / attempted — pillar | 23 / 23 / 40 | 26 / 26 / 35 |
| — hatch | 19 / 20 / 40 | 16 / 18 / 35 |
| — back door | 10 / 15 / 40 | 12 / 14 / 35 |
| Top-row source part not seen | 1 of 32 | 0 of 28 |

**Reading.**
- The stance moved in the intended direction, by 7–24 mm depending on family — less than in the development
  orders (about 14–24 mm) and well short of the first-part stance.
- **Hatch losses at extraction did not fall** (6 of 32 against 3 of 37). The outcome the change was meant to
  improve is not improved in this run. The control's own rate here (3 of 37) is also well below the 29 of 166
  seen across the lineage, so that earlier figure overstated what was there to gain.
- Unaided parts: more on 4 seeds, equal on 2, fewer on 2 (+2 in total); two candidate orders ended early (3 and 12
  parts attempted), none of the control's did. Nothing here separates the arms.
- The reviewer's two watch items: top-row source parts were not missed more often (0 of 28); the two early
  endings (one tilt after a give-up, one loss of the signs) have not been attributed.
- The control placed 52 of 120 unaided with all eight orders running to the last part, against 49 and six in the
  previous study on other seeds.

**Not adopted.** `stock-opentop-fi` remains the orders cohort. The dose-response between source stance and hatch
loss in the pooled development data was real in those runs but did not carry into a controlled test of a change
that shifts the stance by this much.

---

## Arm posture between parts (`dec03-orders-arm-posture`) — registered result (2026-12-03 05:46 EST)

Control `stock-opentop-fi`, candidate `stock-armreset3-gd`; the same eight fresh 15-part orders each; all 16 sensor replays exact; registration hashes verified.

**Verdict: the mechanism is confirmed; the candidate is not adopted.** The registered placement outcome (unaided parts per order, paired by seed) came out 4 wins, 1 tie, 3 losses with equal totals.

| | Control | Candidate |
|---|---|---|
| Unaided / attempted | 57 / 110 | 57 / 97 |
| Unaided per order (orders 1–8) | 6, 9, 9, 7, 7, 3 (of 5), 7, 9 | 8, 11, 9, 6 (of 10), 2 (of 4), 9, 8, 4 (of 8) |
| Orders that reached part 15 | 7 of 8 | 5 of 8 |
| Drops | 26 | 22 |
| On the 87 positions attempted in both arms: unaided | 47 | 52 |
| On those 87 positions: drops | 19 | 19 |
| Arm at hand-close, largest joint difference from the single-transfer reference, parts after the first (median) | 49° | 23° |
| — within 15° / within 40° | 1 / 17 of 77 | 22 / 58 of 69 |
| Sideways stance error against single transfers, parts after the first | 49 mm | 41 mm (first parts 13–14 mm in both) |
| Spread of true pelvis pitch at the end of the walk to the source, parts after the first | 2.62° | 1.25° |
| Arm-to-body contact while empty-handed between racks (sampled ticks) | 20 of 20,262 | 0 of 15,426 |
| Waist yaw of 25° or more at the end of carry | 16 of 93 | 25 of 93 |

What this shows:

- The arm reaches the grasp much closer to the single-transfer configuration, and the robot arrives at the source less tilted.
- The stance barely moved. Arm configuration is therefore not what holds the robot about 45 mm off the single-transfer stance after the first part; the earlier inference from older cohorts is withdrawn.
- Per attempted part the candidate's 59% against 52% compares different sets of positions (its short orders never reached the late back doors). On positions both arms attempted it is 52 against 47 of 87, with equal drops: no difference shown.
- Three candidate orders ended early (order 4: fell at the destination with a foot on a part dropped earlier; order 8: tipped while leaving after standing on a dropped part; order 5: walker ran away while holding a part). One control order ended early (wandered off while returning to the aisle). Counting the development orders the candidate has 4 early endings in 12 orders against 3 in 24 for the control. These endings are not attributable to the change either way; waist yaw at the end of carry went the wrong way and torso posture is a known cause of walking faults.

`stock-opentop-fi` stays the orders cohort.

---

## Arm posture and walking trim between parts (`dec03-orders-posture-trim`) — registered result (2026-12-03 10:07 EST)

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


## 2026-12-03 shelf signs (`dec03-orders-shelf-signs`): stock-posture3-gh v stock-shelfsigns2-gk, 8 orders each
Mechanism confirmed in direction (estimate within 8 mm near hand-open: back doors 20/34 v 21/27, pillars 17/33 v
23/30, hatches 23/34 v 26/30; signs in view about doubled; no seed the other way). Outcome not improved: unaided
73/120 v 63/109 (70 v 63 on 109 positions attempted in both), orders 1/2/5, two candidate orders ended early in
walk-offs. Not adopted; station unchanged. See `../dec03-orders-shelf-signs/RESULT.md`.

## 2026-12-03 diagnosis only (no new controller adopted): push recovery and top-row back doors
- `dec03-push-recovery`: pelvis pushes during carry. 80-120 N recovered; 160-200 N for 0.25 s fell about half the
  time; a sustained 30 N for 3 s displaced the walker (1 runaway in 8). A breadcrumb-retrace candidate
  (`stock-return2-gm`) was rejected. Runaways were too rare to compare candidates (2 of 26 provoked runs).
- `dec03-backdoor-release` (items 1-25, offline replays and renders, two independent reviews): lost top-row back
  doors are released about 12 mm high after landing on one V plate and riding up in the grip; the lateral miss at
  hand-open is about 10 mm of localization and arm-tracking error before and during lowering. At D1/D3 the parts
  already in the lower rows hide the in-rack signs (fixes during lowering 93 -> 55% at D1, 81 -> 36% at D3).
  Ruled out or not supported: a later/height-gated release, holding the base while lowering, freezing the estimate
  while lowering (small, uncertain), front-face sign posts (they collide with the robot and hatches), a flared V
  receiver (pilot: no benefit shown). Open levers: localization at the rack that placed parts cannot hide, and a
  receiver that captures doors 10-20 mm off-centre.

## 2026-12-04 — S11 pillar drag and 2 kg payload (no controller change adopted)
- `dec03-s11-pillar-drag`: part 7 (S11 pillar) is lost in 8 of 16 adopted orders because it is dragged along the
  supply rack early in the carry and turns ~90 deg in the hand. Four candidates: srcexit-go rejected in review;
  framereset-gp failed its pilot; uniformleg-gq passed a registered confirmation but failed the guard on other
  sources; pathleg-gr (registered, 168 interleaved runs) removed the rotation (over 45 deg 0 v 8 of 24) but did not
  meet the placement bar (19 v 17 of 24, bar +6; guard 38 v 42 of 60 as first read; 37 v 35 unaided after the 2026-12-05 recount, see `dec03-s11-pillar-drag/pilot/unaided-recount.txt`). Single transfers are not reproducible run
  to run and the control's rate moved between batches (25-71%), so only interleaved comparisons count.
- `dec04-payload-2kg`: with every part at 2.0 kg (proxies are 85-99 g) the adopted controller placed 0 of 18
  single transfers (nominal, interleaved: 11 of 18); the part left the hand in carry or extraction every time.
  The simulated proxy grasp does not hold 2 kg.
- Placement check (`placement_unverified_by_camera`, 66 of 240 order positions): in 59 the part was really out of
  place (median 62 mm, 54 deg; 20 on the floor); 7 were within the envelope of unaided placements.
- `dec04-hatch-withdraw`: hatches and back doors lost after release mostly leave their spot while the fingers open,
  not in withdraw. Hatches: the opening middle and index fingertips sweep about 35 mm toward the pocket mouth and
  pull the part with them (middle-finger base on the part for at least 40% of 'open': 2 of 9 placed v 46 of 57).
  Registered pilot of `stock-openfollow-gs` (hand moves 25 mm into the pocket while the fingers open), 36 v 36 single
  transfers: pull-outs during 'open' 12 -> 1, but placed 24 v 28 and median shift +3.6 mm (bar 5): **not passed**;
  post hoc 7 of its 9 lost hatches had moved out by the end of withdraw (cause not measured). Line parked. Back doors: seating goes with release height (pooled), as in `dec03-backdoor-release`.

## 2026-12-05 — baseline orders on the idle GPU (`dec05-orders-baseline`; no controller change)
- Adopted `stock-posture3-gh`: four new held-out seeds 11, 10, 7, 7 unaided; pooled 8.45 per 15-part order over 20
  orders (56%). Four Dec 3 seeds rerun changed by 1-2 parts (mean 1.5), uncorrelated with the first runs (-0.1, 4 pairs):
  whether seeds pair is unresolved.
- Head camera only (wrist camera removed, nothing in its place), same eight seeds: 6.4 v 9.0 unaided per order,
  6 of 8 orders worse; in-hand orientation check failures 14 v 3. Removing the wrist camera without a replacement
  costs placements; this does not test a rack-mounted camera instead of it.
- Rack cameras instead of the wrist camera (`dec05-orders-rackcam`, 8 seeds, same day): 6.1 v 8.0 unaided per order,
  5 of 8 worse (one rack-camera order ended at part 4, a simulated-time limit; without it -0.7). These cameras see
  only the destination pocket; the extra losses are at checks with no camera in this profile (held-part orientation
  14 v 3, supply-rack observation 4 v 0, lift 2 v 0), the same counts as the head camera alone (6.4 per order). So
  destination-pocket cameras add nothing over the head camera alone; supply-rack or held-part cameras are untested.
  Keep the wrist camera with this controller.
- Seed dependence (12 repeat pairs): correlation 0.07 (95% interval about -0.5 to 0.6), reruns change by 2.0 parts on
  average. No pairing detected: plan order tests unpaired.
