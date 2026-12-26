# December simulation checkpoint

**No go for hardware.** The current program tests an approach and pickup from the source rack. It does not transfer a part to a kit rack. There are no human-reviewed Nissan KPI attempts. The data below are development experiments, including replays, partial pulls, aborted trials and repetitions. They must never be pooled to calculate a production success rate.

## Status note, December 26

This note replaces the one of December 22. The numbers and their limits are in `retention/FINDINGS.md`; where the two differ, the journal counts.

- **Not solved.** By the KPI definition 0 parts are placed and 0 full transfers are done. Everything below is development work in simulation and not held-out, except the older extraction results, which are named as such. Every run that began docked at the rack started with attitude, height and joints exactly as the program assumes; only the place was up to 3 mm off.
- **Furthest step so far (one live run in simulation, December 25):** after one walk (seed 73) with a part from slot S13, in one simulated run with an idealised hand camera, exact sensors, racks standing as drawn and the simulated clock standing still during calculations, full depth in slot D01 was reached and held for 1.0 s, with the part held.
  - "Held" comes from the true record of the simulation; the program does not measure it.
  - The path in front of the slot was calculated before the run from the record of an earlier run of the same seed. The same walk and path had passed once before; the two are not independent trials.
  - With a depth camera that loses views flatter than 80 degrees, the run would have ended before the first move. The picture at the stop 0.20 m in front of the slot corrects the pose of the part in the hand; for the slot it can only stop the run, it corrects nothing. Over the last 0.20 m nothing measures the slot any more.
  - The program takes its start attitude, height and joint posture from the set-up table, and the simulator starts the robot exactly there; only the place was up to 3 mm off, which the program was not told.
  - Of 104 settings and files, 20 were chosen or calibrated with simulator truth of earlier development runs.
  - The part was still slipping in the hand (about 1.2 mm/s; 29 mm and 8.8 degrees since the start of the carry, development limits 5 mm and 3 degrees).
  - No contact guard was on: a contact would not have stopped the arm. The part was not released and not placed.
  - The full list that belongs to every report of this run is in the journal, December 25, 23:10.
- **Picks of the short trim:** with an idealised camera and the robot standing docked from the start, 30 of 30 picks from the ten slots S14 and S16 to S24 held the part for 7 seconds (three per slot). Attitude, height and joints at the start were exactly as the program assumes; only the place was up to 3 mm off. The left arm was folded away from the hip. With the declared camera errors the same estimate gave no good result on 200 drawn pictures. These runs have not yet been checked for drawn surfaces inside the part.
- **Grip after a walk:** in standing bench tests, one run each, six of six grips on the part from S13 held it for 33 s after the arm turn, with at most 50 mm of movement in the hand. All six passed 50 mm between 36 and 44 s, and none held for 75 s. On the clock of this test the last live run was at full depth after 11.6 s, and by the planned times the part would touch the shelf after about 19 s, so about 14 s are left. The moment of contact is not measured.
- **Opening the hand:** no live run has done it. On the bench, from a placed start and with true simulator values, one release met all 25 registered criteria (December 24). Its limit for the impact force was read on one time grid; on three of the five possible grids it would have failed. The rule for later releases was changed for this reason. The last one, with a tilted lowering, was not passed: the height of the part changed by 3.2 mm, limit 3. No plan for the next test fits yet.
- **Sensor delay and noise:** the controller that stands during the pick does not hold with 1 ms of sensor delay. The picks, walks and insertions in this note were made without delay and with exact joint and inertial sensors. The leg controller of the insertion was tested in single bench runs of up to 10 seconds with 1 ms of delay and assumed errors. The body turned by 2.1 degrees with an attitude wrong by 0.5 degrees, and by 1.2 degrees with joint zeros wrong by 0.005 rad in the worst directions; 0.5 are allowed. In eight further single tests of 16 s with a moving arm, one of three new variants stayed inside the limits in all three conditions tested. Drift was not among them, and the variant is not in the live program. Measuring the tilt from the standing legs instead was tried on recordings and missed its limits (December 26). With a motion sensor that drifts by 0.3 degrees per second, uncorrected as in the live program, the robot tipped over. By calculation the live program would refuse to start the insertion with a drift of this size. By calculation, nothing in the present plan brings the part to the slot well enough with such errors.
- **Older extraction results (held-out: short trim 58 of 60, long trim 40 of 46):** in every one of these runs in which the arm moved, the left hand passes through the robot's own hip. A real robot cannot take this posture, so they have to be measured again with a feasible left arm. No held-out test has done this yet. The five runs read from the batch of 300 docked picks of the short trim (December 15) show the same. In 36 of the 40 successful long trim runs of this test the drawn right shoulder also passes through the part during the last pull, and in the other four the drawn right thumb goes into the part before the third grasp; the simulation's record lists the thumb in all 40 and the shoulder in 32 of them as touching the part, but the success rule did not look at that list (the drawn shapes are the count of one reader, preliminary). 40 of 46 is therefore a count under a rule that did not see these touches.
- **Long trim and pillar cover:** With the left arm clear of the body, six of six planned development runs of the long trim met their rules on December 26 (S07 and S08, three seeds each; not held-out, no success rate; left shoulder held from sensor values). In all six the drawn right thumb went into the part for up to about a second before the third grasp (deepest point 1.4 to 1.7 mm inside), and in one of them the drawn right shoulder went about 0.4 mm into the part lying on the rack; in all six the shoulder came closer than 6 mm. The simulation's record lists the thumb as touching the part in all six runs, and the hand pushed the part by 3 to 4 mm before that grasp (one reader); it does not list the shoulder. The success rules looked neither at this list nor at drawn surfaces. From the bottom row (S01, 20 runs) no long trim was held, and S02 to S06 were never tried. The pillar cover has never been picked and held freely (26 runs in S25 and S28 up to December 22). On December 23 one run with the full pick program pulled it 85 mm out while the rack still carried it; later pulls of up to about 200 mm were bench tests from a placed start.
- **Return to the source rack:** only bench tests with an empty hand, from a placed start (December 24). One of three walks back met its criteria, but it stopped about 100 mm from the place needed for the next pick. The other two were not passed, and in the third the feet touched. No walk back has followed a live run, and none was followed by a pick.
- **Several parts in a row and held-out tests of the whole chain:** not started.
- The sections below were written earlier and name older station builds.

## What the station actually does

The initial build was `2383cc96`. The [simulation station](http://100.122.29.80:8770/whole-body) now serves `6d4890a3`: the gate-1 retention settings of `9c7fd73c` for the short trim at S13–S24 (see below), plus an opt-in unloaded-loop profile with the source-rack AprilTag board and start-check v2 (pre-registered held-out test 60/80 full loops vs 49/80 with the board alone; FINDINGS). The standard unloaded loop is unchanged (seed 0 trace identical to `9c7fd73c`); the v2 profile reproduced held-out seed 3228 exactly on the staged build. The previous build `9c7fd73c`, `af40a30b` (round-13 navigation) and the earlier builds `3617e54c`, `82d07ad9`, `c532ecd0` and `7cd39a2d` are kept for rollback. The [previous station](http://100.122.29.80:8770/whole-body-old) redirects to port 8771. The operator selects one of 30 source openings on a fully populated rack. The destination label is the planned next opening, not a placement result. Docked mode initializes G1 at an observation stance. Only S13 has an optional walk from the aisle. The developer tab selects native MuJoCo or Warp, supplies a perturbation seed and shows the active stages and evidence. Each run has its own timestamp, control stream and recordings. The old station runs separately and its proxy results are excluded.

**Unloaded rack-to-rack loop (no part).** This is a separate run type. The robot walks from the aisle start to S13 and docks there. It then steps back, turns, walks to destination D01 and docks with its arms held in the walking posture. Finally it returns to the start. Only head depth, encoders and the IMU are used.
- **Development seeds:** 10/10 loops completed.
- **Perturbed validation:** 15/20 completed on seeds 5000–5019 (Wilson 95% 53–89%, median 79.6 s, p95 85.8 s). A second untuned set, seeds 5020–5059, completed 36/40 (Wilson 95% 77–96%, median 77.1 s, p95 83.6 s). That is 51/60 combined, with the same code throughout. Round 13 (`aca77c72`, served in `af40a30b`), which adds an S13 re-approach retry and a longer settle timeout. On new paired seeds 5060–5099 it completed 32/40 (Wilson 95% 65–90%), against 30/40 for the previous code; the gain rests on two seeds. It completed 51/60 on the earlier seeds, the same as the previous code. Median loop time was 77.9 s, p95 82.6 s. There were no falls. There was no rack contact on 5060–5099; on the earlier seeds, 5047 had a 38 ms right-finger touch of the source rack. Remaining failures: S13 corridor misses (3/40 new, 2/60 earlier), start-check rejections, losing the rack front or timing out on the visual back-walk, one destination corridor miss, and one return-pose miss (x off by 79 mm). The head camera cannot see the sideways drift along the aisle.
- **Safety:** no falls in any run. Rack contact: one 38 ms right-finger touch of the source rack on seed 5047, on both the previous code and round 13.
- **Failures:**
  - two seeds lost the rack front during the visual back-walk;
  - on one seed the final position check did not converge;
  - one seed missed the x tolerance by 2 mm;
  - on seeds 5020–5059, two settle timeouts after walking and one 38 ms touch of the source rack on the return leg;
  - on two seeds (5009, 5028) the existing S13 approach ended outside its stance tolerance.
- **Limitations:** the robot carries no part in this mode, and the loaded transfer is not implemented. Crouched observation stances (D07–D18) are not built yet. The arm path to the D01 observation pose collides with the shelf.

For S13 the robot walks with SONIC and uses depth to estimate the front plane and lateral edge of the rack. It aligns its torso while keeping the feet planted. A simulated head camera and depth sensor, encoders and inertial readings supply the observation stream. An isolated process estimates the part pose, ranks right-hand grips against the estimated scene and computes joint torques. There are no stickers or special part textures. This is a local approach to one opening. No general route planner, continuous object tracking, loaded walk or return is implied.

The controller turns a fully withdrawn short trim down to reduce the moment at the wrist. This changed the failure mode. In eight earlier single-part extended holds, all horizontal grips slipped free. The downward turn retained contact at the nominal openings, but the part still moved in the hand. The true contact and displacement checks below use the evaluator only. The controller never receives their results. Carry stays disabled even if a short grip check passes.

## Gate 1: short-trim retention, hold criterion (December 15)

The served build runs the short trim at S13–S24, docked, under the `stick` solver profile (impratio 50, the owner's gate profile). It adds two features:

- **Index clearance:** the index finger is kept 5 mm clear of the part at the grasp.
- **Re-look:** a waist re-look after a half-surface observability refusal, at most twice.

The third pre-registered confirmatory (seeds 5600–5899, 25 per slot) passed the 7 s hold criterion 300/300 (Wilson 95% lower bound 0.987, requirement ≥ 0.95). Gate 1 also has a pre-walk condition (closure drift ≤ 5 mm / 3°, or a validated in-hand re-estimate); that condition is **still open**, because closure drift is 15 mm at p95 and no in-hand estimate is adopted yet.

- **Hold:** every trial held the trim for the full 7 s after a 510–515 mm withdrawal. Wrist-relative drift was 2.8 mm median, 3.8 mm p95 and **4.9 mm worst** against the 5 mm limit. Rotation was 1.9° worst against 3°.
- **Clean:** there was no left-arm contact, fixture hit or solver warning.
- **Re-look:** it triggered in none of the 300 trials, so its benefit is **untested**.
- **Earlier confirmatories:** 97/100 and 99/100 failed under their own rules. They are reported separately and not pooled.
- **Identity:** six recorded trials re-run on the integration build `08ffb16b`, and one station trial on the served build `9c7fd73c` (which differs only in run-recording and replay code), reproduced the recorded control and bus hashes exactly. Sensor replay was exact.
- **Settings scope:** other slots, the walking approach and Warp keep their previous defaults.

**Still disabled or unsolved.** Carrying a part while walking stays disabled. Closure drift (12 mm median) means a validated in-hand re-estimate is needed first, and that is not yet adopted. The long trim (S01–S12) and pillar (S25–S30) are not extracted:

- **Long trim:** the planted arm pulls only 0.12–0.13 m against 0.87 m needed.
- **Pillar:** end grasps need about twice the available finger force, and no near-CoM pinch fits the open hand.

Details are in [retention/FINDINGS.md](retention/FINDINGS.md).

## Right-hand and sensor checks

[Watch the S13 test](http://100.122.29.80:8770/whole-body?run=cell-20261214T003638-95c338&view=grip#developer) or [inspect the measurements and hashes](right_hand_regression.json). The station now passes the controller an empty rack model and a filtered job and grasp library. The job comes from the requested slot plan. Raw reset placements stay outside the controller. The evaluator requires opposing right fingers on the selected part and rejects left arm or hand contact with any rack or part. The controller receives no contact scores.

In the new test the right hand withdrew the trim 507.1 mm. There were zero left-arm contacts and zero solver warnings. During the 6.999 s hold the trim moved 23.868 mm and rotated 8.297° relative to the wrist, exceeding the internal 5 mm and 3° limits. The robot stopped before carrying it.

The sensor replay reproduced all 24,234 command vectors and the final stop decision. A second replay gave the same result with evaluator files withheld and unused pose, seed and contact metadata altered. This tests a single nominal condition and the implemented data interface. It does not prove that every possible information leak has been excluded. Seven new recordings each contain 606 frames at 25 fps. This additional regression is separate from the historical archive below.

## Measurements

| Test | What happened |
| --- | --- |
| Snapshot study | Head depth and CAD registration passed 30/30 nominal and 87/90 perturbed stocked views within 10 mm and 5°. All 60 empty slots were rejected. The three misses were on S27 and S30. Sensor settings are simulated. |
| Grasp generation | Short-draw fixture passes on both contact profiles were 13/26 short, 14/26 long and 6/6 pillar using an inverse search for the pillar. Full withdrawals passed for 3/26, 0/100 and 0/6. Three synthetic variants produced one common full-draw pass on the first family and none on the other two. These figures count candidates, not transfers. |
| rowC | One fresh, stocked, docked trial at each of 30 slots. All 12 short trims met the brief extraction check. None of the 12 long trims or six pillars cleared the rack. Their short pulls were 92.4–94.1 mm and 83.8–84.6 mm respectively. The programs intentionally limit the draw where full extraction failed offline. No robot-to-rack hits were recorded in this matrix. |
| holdD | Twelve nominal short trims stayed clear after turning downward. The pre-turn pull was 508.0–511.1 mm. All 12 failed the internal 5 mm and 3° drift screen. Peak wrist-relative drift during the seven-second hold was 19.9–25.7 mm and 6.9–8.4°. These figures exclude slip before the hold. |
| shiftD | Two perturbed seeds at six representative slots. Two of four short-trim grips lost opposing contact and the other two drifted. The long trims stayed supported. Three pillar trials had no reachable grasp. The fourth produced a partial pull. |
| Walking | Three earlier perturbed approaches to S13 yielded two brief extractions and one missed grasp with shelf contact. In a later test a shorter brake lead produced another shelf contact. The station reverted to 65 mm. A lateral unloaded gait test failed. |
| pairedC | Three isolated CPU and GPU pairs. Maximum sampled difference in object position was 8.09 mm at S13, 0.20 mm at S07 and 0.82 mm at S28. The S13 runs differed by 24 control steps. There were no recorded solver warnings. The engines are not equivalent at insertion tolerances. Verify GPU contact capacity and differences before extending the study. |

The docked shift tests used ±3 mm base translation, ±2 mm part translation and ±0.5° part yaw. Walking perturbations used up to 75 mm fore-aft and 30 mm lateral offset, ±0.055 rad yaw, 0.6 mm depth noise and 5% dropout during approach. These are narrow development ranges, with no proof of plant coverage. The synthetic shapes are related to the original scans. They do not establish generalization to arbitrary parts. A single camera with simulated aligned depth is the working configuration. The edge-only RGB fallback does not attempt a metric pose. The six-case FoundationPose comparison missed the pose gate on all six with that configuration. Neither result establishes the minimum physical sensor set.

## Inspect the result on the 5090

Start with the operator URL and append `?run=walk13e&view=follow#developer`. Switch to **Right hand** during withdrawal. The corresponding station run is `cell-20261214T002312-c5cef1`. The operator and command-line launches generated identical bus and trajectory hashes. Replaying 24,234 ticks supplied by the sensor logs generated exactly the same 1,042,062 torque values. The six negative checks include stale and future timestamps, an unexpected sensor column and nonfinite inputs. This is a reproducibility check. It cannot prove end-to-end success.

The station run withdrew the trim **507.1 mm** before the wrist turn. The change in the center coordinate after turning also includes rotation and must not be reported as extraction travel. During the seven-second hold the part moved **23.9 mm and 8.3°** in the hand. The run took **24.234 seconds simulated and 67.65 seconds wall time** excluding subsequent replay encoding. The matching command-line run took 70.72 seconds. These measurements were made while other test jobs were active. Playback is 25 frames per second. Neither run includes the rest of a transfer cycle.

The archive check covered 179 development trials and 1,253 full trial MP4s, seven views each. The videos use the same recorded simulation poses. Ten trials also have Blender scene files and first, middle and last frame transform checks with a rendered final still. The MP4s are from MuJoCo. They are not full Blender animations. The geometry, weights, original official files, recordings and controller logs stay on the workstation.

* [Numerical outcomes for all trials](development.json) and [recording checksums and coverage](archive.json)
* [Head-camera measurements](vision/sensor.json), [approach tests](vision/approach.json), [sensor replay tests](vision/sensor_replay.json) and [deployed policy replay](vision/live_sensor_replay.json)
* [Grasp experiments and reproduction](grasps/README.md) and [next agent instructions](../../NEXT_AGENT.md)

## Acceptance decision

No lost or misplaced rate and no median full cycle are available. The tentative limits are five lost and five misplaced per 100 attempts separately and 171.4 seconds median from Start through return. Human placement and retention review remains open. A failed grasp, drop or timeout in a scored trial counts as lost. There is no matched VLA comparison at the prescribed demonstration levels and no verified 20% ratio. Desktop computation does not satisfy the onboard requirement. The next decision depends on grasp stability, perception under occlusion, full withdrawal for the long trim and pillar, and genuine loaded control. Physical deployment remains out of scope.
