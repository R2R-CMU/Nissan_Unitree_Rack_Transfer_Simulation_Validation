# recover-ie: walk runaway guard and abandon-from-pocket latch

Fork: /home/r2r/.local/share/reel-to-real/onboard-frozen-stock-recover-ie (copied from onboard-frozen-stock-newpart-id, not edited).
Patch: /home/r2r/.local/share/r2r-grasp-lib/recover/recover-ie.patch (diff -ruN against newpart-id, excludes robot/venv symlinks and __pycache__).
Both options default to false (onboard-settings.json, onboard_trials.py policy_options defaults).

## What changed

- NEW sim_kitting/fullstack/onboard_runaway.py: RunawayGuard, installed by enable_runaway_guard() only when
  walk_runaway_guard is set. Wraps policy.update (estimate and decide after the inner tick) and policy._leg.
  - Signals: policy.odometry.pos (stance-foot FK + IMU + tag fixes, fix ticks excluded), policy.nav.fixes, gyro z.
    No simulator state or truth is read.
  - Trigger: 0.5 s window speed > 2.5 x 0.20 m/s, or |mean gyro z| > 1.0 rad/s, sustained 0.5 s, in walk_to_source or
    return_to_aisle.
  - Action while latched, and always in hold_for_localization: the walker's leg command is replaced by
    clip(-2 x body-frame velocity, +-0.2), with a 0.10 m/s deadband so that standing sway is not braked.
    Latch clears when the net estimated velocity is below 0.05 m/s, after at most 4 s, or when the phase leaves walk/hold.
    Net velocity is used for release because the path-length speed keeps counting sway while standing (review finding).
    Runaway events are appended to the policy event log (policy.events).
  - Not changed: IMU tilt limit, localisation thresholds, 8 s leaving timer, arms, torso, hand.
- onboard_control.py:
  - OnboardJob.__init__ kwargs walk_runaway_guard, abandon_from_pocket_latch (passed to the policy; guard installed before
    the torso wrapper).
  - OnboardPolicy._goto: when the flag is on, latches self.hold_entry_phase on entry to hold_for_localization.
  - OnboardPolicy._fail: when the flag is on and the phase is the hold, abandon_inside uses hold_entry_phase.
- onboard_replay.py: reads both options from the recipe and installs the guard before the torso wrapper.
- onboard_trials.py: both keys added to defaults (bool-validated), onboard_runaway.py added to fingerprints.
- onboard-settings.json: both keys false.

## Test (a): detector on recorded robot-bus (CPU, flag-independent)

Driver: /home/r2r/.claude/jobs/8bea872a/tmp/recover/test_detector.py. It runs the shipped RunawayGuard over robot-bus.npz
samples. Policy odometry is the fork's Odometry class dead-reckoned from the bus (no camera tag fixes, because these runs
have no sensors/ folder and the replay path needs one). Truth (trajectory.npz) is used for scoring only.

| run | truth speed first > 0.5 m/s | detector fires | latency |
|---|---|---|---|
| ha 7002 (~297 s) | 297.28 | 297.78 | +0.5 s |
| ha 7004 (~148 s) | 148.11 | 148.71 | +0.6 s |
| lib4-hm 7002 (~478 s) | 478.52 | 479.18 | +0.66 s |
| ha 7001 (~426 s), completed, not halted | 426.41 | 426.87 | +0.46 s (truth peak 0.76 m/s) |

- Speed rule only: 4 triggers, the 3 halted runaways and ha 7001. Yaw rule only at 1.0 rad/s: 0 triggers.
- False positives against truth: 0. Across 195 walk segments in the 15 runs with a robot-bus file, no trigger in any walk
  whose truth speed stayed below 0.5 m/s.
- Only 15 of the 16 genlib shipment dirs have robot-bus.npz, and there are 16, not the 18 stated in the brief. The count of
  18 was not reconciled.
- Odometry under-reads at high speed (about 0.7 x truth), so the 0.5 m/s threshold corresponds to about 0.6 m/s truth.

## Test (b): CPU MuJoCo stance and braking tests (calibration model + floor, synthesized IMU, fork's RackJob._leg walker)

Driver: /home/r2r/.claude/jobs/8bea872a/tmp/recover/guard_test.py (uses the shipped RunawayGuard). Start: clean standing
pose at 0.79 m, base velocity set in the world x direction. Floor geom matches scene.xml contact values. Harness validated:
standing with zero command holds upright for 6 s.

| controller | v0 = -1.0 m/s | v0 = +1.0 m/s | notes |
|---|---|---|---|
| legs fixed at HOME with PD | falls at 0.6 s | not run | also falls from standstill at 1.5 to 2.3 s, so a fixed stance is not a valid hold |
| zero-command walker (current hold) | stops (<0.05) at 2.16 s, no fall | stops at 1.36 s | |
| guard braking in hold (gain 2) | stops at 1.66 s, no fall | stops at 0.92 s | |
| guard braking in walk (gain 2) | stops at 1.68 s after latch at 0.76 s, no fall | stops at 1.42 s | at -0.5 m/s: 2.22 s vs 1.48 s zero-command, so mixed |

Gain sweep (walk / hold, v0 = -1.0): gain 1 gives 1.66 / 1.66; gain 2 gives 1.68 / 1.66; gain 4 gives 3.04 / 1.66;
gain 8 gives 3.74 / 1.66. Gain 2 was chosen. The walk response is non-monotonic in gain and was not explained.
Standstill control (v0 = 0): no latch, 0 brake ticks.

Review (independent reviewer, Opus) findings and how they were handled:
- HIGH, latch never releases: fixed (net-velocity release, 4 s cap). Not verified on real recordings: the reviewer's
  numbers came from another fork's recording, where standing speed was 0.08 to 0.14 m/s on path length.
- MEDIUM, hold brake non-zero while standing: fixed with a 0.10 m/s deadband. The reviewer measured a standing brake median
  of about 0.08 m/s command, which the deadband removes at its source; not re-measured on this fork.
- LOW, events not reported: fixed (policy.events). LOW, backwards torso comment: fixed. LOW, install order: the
  OnboardJob and replay installs are both before the torso wrapper; left as is.
- Reviewer's abandon_from_pocket_latch and settings checks: no findings.

What this does and does not show: in this sim, braking through the walker in hold stops a 1 m/s base sooner than the zero
command without falling. It does not reproduce the logged failure, in which the base keeps moving at 1 to 2.7 m/s in hold
with a zero command. The sim's zero-command walker already brakes from a clean state, so the logged runaway must depend
on walker or gait state that a fresh start does not have. Walk-phase braking is not a demonstrated improvement. After the release change (net velocity, 4 s cap) the walk-phase
latch releases by itself (events walk_runaway_detected then walk_runaway_released, 46 to 87 brake ticks) and no run falls;
stop times are 1.38 to 1.78 s from +1.0 to -0.5 m/s, and standing still never latches.
Sensors are synthesized from sim state; the calibration model has no IMU, so this is not the real estimator under real
slip.

## Test (abandon latch): unit test on the real OnboardPolicy._fail

Driver: /home/r2r/.claude/jobs/8bea872a/tmp/recover/latch_test.py (stub with the state at 116.46 s of lib4-hm 7004).
- flag off, hold entered from insert: abandon_inside=False, goto abandon_part (reproduces the bug).
- flag on, hold entered from insert: abandon_inside=True.
- flag on, hold entered from walk_to_source: abandon_inside=False (unchanged).

Effect on the drop: abandon_inside=True makes abandon_part back out 0.25 m (or 3.6 s) with the hand opening, instead of
opening in place. Whether that keeps the part out of the pocket is NOT tested here. The 7004 run has no sensors folder,
so a full replay is impossible.

Tuple discrepancy, noted and not changed: _fail uses ('enter','reach','close','lift','insert','lower','open','retry_open',
'retry_backout'). onboard_torso.py POCKET also has 'withdraw' and 'abandon_part'. The flag path follows _fail's tuple,
so a hold entered from withdraw still gives abandon_inside=False.

## Gate (test c): replay, flag absent

Script: /home/r2r/.claude/jobs/8bea872a/tmp/recover/gate_ie.sh (gate_id.sh retargeted to recover-ie). The printed module path is
under onboard-frozen-stock-recover-ie. Baseline (before edits) and final results are in
/home/r2r/.claude/jobs/8bea872a/tmp/recover/gate_baseline.txt and gate_final.txt. The final run is the authoritative one.

## Not done: GPU test (proposed, not run)

- Fault injection: blank the head camera for 3-4 s during walk and insert. No such hook exists. Proposed: a
  head_blank_window option (start, end, phases) in OnboardPolicy.update where camera_frames is built (onboard_control.py
  around the frames filter). It would drop the 'head' frame within the window, so the normal localisation-lost path runs.
- Paired 15-order shipments, flag on vs off, same seeds, on the stock-genlib configuration: count halts, operator_required,
  and parts given up; check walk_runaway_detected / walk_runaway_released in policy.events (not yet in the summary JSON).
  Success means fewer halts with no new falls. Stop if imu_tilt_limit rises in the flag-on arm.
- Only after this CPU work is reviewed.

# recover-if: brake only while latched, excess-over-cap brake, hold detection, pocket suppression

Fork: /home/r2r/.local/share/reel-to-real/onboard-frozen-stock-recover-if (cp -a of recover-ie, not edited afterwards).
Patch: /home/r2r/.local/share/r2r-grasp-lib/recover/recover-if.patch (diff -ruN vs recover-ie, excludes venv, robot, __pycache__).
Changed files: sim_kitting/fullstack/onboard_runaway.py and onboard_control.py (one summary key, walk_runaway_guard=, in
vision_evidence, getattr so that it is None when the flag is off). Nothing else differs.

## What changed vs recover-ie

- Brake only while latched. The unconditional HOLD term is gone. Outside a latch, the policy command passes through
  (in hold that is the zero command, as before).
- Brake is the excess only: v = net velocity over the last 0.15 s (valid samples only); excess = (|v| - 0.20) along v;
  command = clip(-2 x excess, body frame, +-0.2). |v| <= 0.20 passes the policy command through (brake released).
  Invalid short window sends zero, never a release.
- Pocket suppression: a latched runaway in hold whose entry phase is in POCKET (enter, reach, close, lift, insert, lower,
  open, withdraw, abandon_part, retry_open, retry_backout) sends zero; one event per latch
  (walk_runaway_brake_suppressed_pocket). Entry phase is tracked inside the guard (pre_hold_phase, snapshot before the
  inner update), so it does not depend on abandon_from_pocket_latch.
- Detection extended from walk to walk and hold (same thresholds and sustain). Reason: 7014-off, 170 to 177 s. The base
  moves 0.7 to 1.4 m/s (odometry) in hold_for_localization after orient_payload, and recover-ie never latched because
  detection was walk only. A zero command does not stop it. This is a deliberate deviation from "detection unchanged".
- Release: valid window, path speed < 0.20 m/s, net velocity < 0.05 m/s, |yaw rate| <= 1.0 rad/s; or after 4 s
  (MAX_LATCH); or phase left walk/hold. The net-only release chattered at reversals; the path-speed condition removed
  reversal chatter. Phase-driven releases still produce re-latches (see below).
- Leg passes the policy command through when the phase has left walk and hold on the same tick (reviewer low finding).
- Repeated sample timestamps keep the previous sample (reviewer low finding).
- Counters: totals brake_ticks, suppressed_ticks, latched_ticks, invalid_ticks; per latch dicts (t0, t1, held_s, phase,
  order, counts, max_excess_mps). Events walk_runaway_detected / walk_runaway_released (with counts) /
  walk_runaway_brake_suppressed_pocket are in policy events. evidence() goes into the summary JSON under
  walk_runaway_guard (None when the flag is off).

## Detector results (offline, recover-ie vs recover-if, same 18 finished runs; driver recover2/test_detector2.py)

| run | recover-ie detections | recover-if detections | truth first > 0.5 m/s |
|---|---|---|---|
| ha 7001 | 426.87 | 426.87 | 426.41 |
| ha 7002 | 297.78 | 297.78, 302.14 (hold) | 297.28 |
| ha 7004 | 148.71 | 148.71, 152.74, 153.60, 157.64 (hold) | 148.11 |
| lib4-hm 7002 | 479.18, 483.24 | 479.18, 483.24, 485.42, 489.46 | 478.52 |
| 7007-on | 649.51, 695.78 | 649.51, 695.78 | 649.05 |
| 7014-off | none | 171.49, 172.53, 176.57 (hold) | none (see below) |
| 7007-off, ha 7003/5/6, lib1-hi 1-3, lib4-hm 1,3-6 | none | none | none (no false positives) |

- 7014-off: odometry 0.7 to 1.0 m/s in hold 171 to 177 s, truth 0.9 to 1.3 m/s; gyro up to 0.6 rad/s. Real, not
  flagged by recover-ie. The 7014-on shipment was still running when this was done and was not read.
- ha 7002 and lib4-hm 7002: the later latches are inside real runaways (truth 1.5 to 2.75 m/s in hold at 302 to 305 s).
- Latch ends in these recordings were mostly phase changes made by the recorded policy (abandon_part, imu_tilt_limit,
  head_localization_lost), not the velocity rule. In 7014-off, the release at 171.99 s came from abandon_part, while the
  base still moved at 0.9 m/s. Under this design the guard releases on leaving walk/hold, so the policy's own abandon
  command then runs unbraked. This is a residual risk, not changed here.
- Per-latch counts in these runs are 0 because test_detector drives update() only (no leg()).

## Braking test (CPU MuJoCo, ha 7002 calibration, guard_test2.py; same driver conventions as before)

Stop = first time |v| < 0.05 m/s. "latch" = first latch time. Falls: none in any run.

| v0 (m/s) | plain walk | recover-ie walk | recover-if walk | plain hold | recover-ie hold | recover-if hold | recover-if hold, pocket |
|---|---|---|---|---|---|---|---|
| +1.0 | 1.36 | 1.38 (latch 0.76, 46 ticks) | 1.36 (latch 0.76, 10 ticks) | 1.36 | 0.92 (300 ticks) | 1.36 (latch 0.76, 10 ticks) | 1.36 (0 brake, 45 suppressed) |
| -1.0 | 2.16 | 1.68 (latch 0.76, 87 ticks) | 1.66 (latch 0.76, 54 ticks) | 2.16 | 1.66 (300 ticks) | 1.66 (latch 0.76, 54 ticks) | 2.16 (0 brake, 85 suppressed) |
| -0.5 | 1.48 | 1.78 (latch 0.76, 66 ticks) | 1.42 (latch 0.76, 27 ticks) | 1.48 | 1.76 (300 ticks) | 1.42 (latch 0.76, 27 ticks) | 1.48 (0 brake, 51 suppressed) |

Read: the recover-if excess brake gives about the same stop as the zero-command walker in this sim. It does not
reproduce the old hold benefit (0.92 s) because that benefit came from unconditional braking in hold, which is the
hazard being removed. A logged hold runaway that the zero command does not stop (7014-off, 1 m/s for 5 s) is not
reproduced by this sim. No brake-effect claim is made beyond "no fall, no worse than plain".

## Lag check (open loop, 7007-on, lag.py)

At 696.0 to 696.6 s, the old law (0.5 s mean, unconditional) sent body x = +0.20 while the truth body x had reversed to
+0.06 to +0.23 m/s. The new law (0.15 s, excess only) sends 0.00 to +0.08 from 696.3 s. One residual push (+0.20 at
696.1 s) comes from the 0.15 s odometry reading -0.31 m/s against a truth of -0.11 m/s. The short window is not perfect.

## Gate (test c): replay, flag absent

Script: recover2/gate_if.sh (gate_ie.sh retargeted). Results: recover2/gate_if_final.txt (see the final section below).

### Final gate (after reviewer fixes)
Both seeds PASS on recover-if with the flag absent: stock-posture3-gh-1373938591 max_command_delta 0.0 (38549 ticks),
stock-posture3-gh-4091639023 max_command_delta 0.0 (37408 ticks). Output: recover2/gate_if_final.txt.

### Reviewer (Opus) findings and handling
- Medium, yaw-only latch released on its own tick and re-latched every tick (74 cycles in the stub): fixed (release needs
  |yaw rate| <= 1.0). Re-checked: 1 latch in the same stub.
- Low, one tick of old latch brake when the phase leaves walk/hold inside the tick: fixed (leg passes through).
- Low, repeated timestamp drops displacement: fixed (keep previous sample).
- No findings in brake sign and rotation, window validity, pre_hold ordering, flag-off behaviour, or JSON types.

### Shipment forks (cp -a of recover-if, settings only differ, diff -r verified)
- onboard-frozen-stock-genlib-rec2-off: walk_runaway_guard false, abandon_from_pocket_latch false (identical to recover-if).
- onboard-frozen-stock-genlib-rec2-on: walk_runaway_guard true, abandon_from_pocket_latch true.
The genlib-rec-off/on forks and the running 7014-on shipment were not touched.
