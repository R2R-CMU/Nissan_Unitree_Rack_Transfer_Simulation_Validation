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
