# Part-loss monitor (carry): study notes

Scope: offline, simulation records only. Runs are named store/run (store ids are the directory names under the dev stores).
Module: trimstack/part_monitor.py. Scorer: validation/insert_tail_study/loss_monitor_score.py. Tests: trimstack/test_part_monitor.py.

## 1. Signals recorded per run

| File | Content | Rate | Whose it is |
|---|---|---|---|
| bus.npz `sensors` (81821 x 94) cols 0-42 | joint positions, in model (qpos) order: d.qpos[7:50] | 1 kHz | policy input (the validated Sample the policy receives); values are the simulator's readings, no encoder noise is added in the record |
| bus.npz `sensors` cols 43-85 | joint velocities, d.qvel[6:49] | 1 kHz | policy input, same caveat |
| bus.npz `sensors` cols 86-91 | pelvis gyro and accelerometer (sim sensors, no noise added) | 1 kHz | policy input |
| bus.npz `sensors` cols 92-93 | tactile pad normal force (modelled sensor with noise, bias, latency) | 1 kHz | policy input, NOT on the allowed list: recorded, not used |
| bus.npz `ctrl` (81821 x 43) | commanded torque per actuator (all 43 actuators are torque motors), after the roll-hold step | 1 kHz | policy output; in simulation the applied torque equals it; no measured torque is recorded |
| trajectory.npz | full qpos incl. part free joint, phase label per frame | 25 fps | simulator truth (part pose); phase label is what the engine recorded from the policy |
| tick_log.json, ctrl_log.json | navigation/policy log (speed, stage) from about 47 s on | per tick | policy side; carry posture is not in these logs |
| tick_truth.npz, evaluation.npz, end_sensor.npz, frames.npz, sensors.npz (camera) | pelvis truth; part and wrist truth; camera frames | various | truth or camera, not used by the monitor |
| audit.json | carry.lost_part, first_fault_tick, faults | per run | label, scoring only |
| config.json, launch.json | flags and revision | per run | metadata |

Commanded joint positions are not recorded. The finger position error is not recorded either; the monitor reads encoder
positions and the torque command, and the hold reference is taken from the first second of the carry.

Right-hand mapping (checked against the scene joint order and actuator order): encoder bus columns
thumb0 36, thumb1 37, thumb2 38, middle0 39, middle1 40, index0 41, index1 42; torque bus columns
thumb0 36, thumb1 37, thumb2 38, index0 39, index1 40, middle0 41, middle1 42. The two orders differ for the index and middle
fingers; using one order for both gives a wrong pairing.

Environment flags: TRIM_CARRY_GRIP_EFFORT is unset in every run compared, so the grip law is the default hold law.
TRIM_ONE_CONTROLLER and TRIM_ONE_NEW differ between runs, and losses occur with both values, so the on/off labels do not
separate losses in the runs checked.

## 2. What the finger signals show around the losses (development seeds 7 and 9001 only)

Runs: j2n595cp/dock2-s7-new-r1, X3bT2JRA/dock2-s9001-new-r1 (both lost), r92JBbJU/ctl-s7-fold-off (lost).

Loss time (scoring): drop15 = first 25 fps sample with the part 15 cm below its height at t = 20 s:
58.44, 57.12, 49.72 s. The task quoted 58.3, 57.0, 49.857 s. The differences are 0.14 s at most, and the audit
first_fault_tick (58.55 s for the first run) is later again. Onset (scoring): first 25 fps sample where the
part-to-pelvis distance is more than 5 mm from its level 1.5 to 3 s before drop15: 58.12, 56.72, 49.48 s.

Signature, all three losses: within about 0.1 s the commanded torque of all seven hand joints falls below 0.05 N m
(|tau| sum drops to 2-10 % of the reference), and the closing encoders move 10 to 45 mrad further in the closing direction
than the grip position (thumb1 -38 to -81 mrad, middle0 +17 to +42 mrad, index0 +24 to +34 mrad).
Kept development runs (ten, including the held ctl-* runs of seeds 7 and 9001): the torque fraction has a 1st percentile of 0.48 or more
and the excursion peaks at 39 mrad.

Caveat, stated plainly: the torque collapse is the policy's own command. The excursion term is what says the fingers
moved, but both signals appear at the same time, so the monitor cannot tell whether the grip was released by the policy or
lost physically. The module alarms on both together and reports both numbers.

Creep before the loss: the part-to-pelvis distance drifts 2 to 15 mm during 0.7 s before the X3bT2JRA loss (56.24 to
56.96 s) before the 5 mm onset. Early-warning analysis is in section 5.

## 3. Frozen rule (fixed before any test seed was read)

Reference, at the carry start (first 'Carry posture' sample of the recorded phase label) plus 1.0 s, medians over the
window: q_ref (encoders, 7), tau_ref (commands, 7). A joint is gripping if |tau_ref| >= 0.05 N m. The monitor is not armed
unless the sum |tau_ref| >= 0.05 N m and at least one joint is gripping.

Per tick: x = max over gripping joints of sign(tau_ref)*(q - q_ref) (rad); f = sum|tau| / sum|tau_ref| over all seven joints.
Condition: x > 0.020 and f < 0.30. Alarm when the condition has held for 100 consecutive valid milliseconds. The alarm latches.

Invalid samples (any NaN or non-finite value in the seven encoders or seven torques, a wrong shape, or a non-finite time)
give status 'invalid': no alarm, the hold timer restarts, and the invalid count rises. An invalid tick is not evidence.

Off by default: TRIM_PART_MONITOR must be 1 for update() to act; otherwise it returns 'off'.

Scoring definitions (fixed now):
- detected: an alarm in the window [onset - 0.05 s, drop15 + 0.3 s]. An alarm earlier than onset - 0.05 s is 'early' and is
  reported as its own outcome; an alarm later than drop15 + 0.3 s is 'late'.
- missed: no alarm in a lost run.
- kept run: any alarm from the carry start to the end of the run is a false alarm. The number reported is the count of runs,
  not a rate.
- Latencies are reported against both drop15 and onset.

## 4. Results

### Development seeds (7 and 9001), used to pick the rule

| Run | outcome | alarm t (s) | vs drop15 (s) | vs onset (s) |
|---|---|---|---|---|
| j2n595cp/dock2-s7-new-r1 | detected | 58.24 | -0.20 | +0.12 |
| X3bT2JRA/dock2-s9001-new-r1 | detected | 56.90 | -0.22 | +0.18 |
| r92JBbJU/ctl-s7-fold-off | detected | 49.61 | -0.11 | +0.13 |

Kept, ten runs: yFMHtZA1/dbg-s7-new-r1, UglkOUXJ/dbg-s7-base-r1, N7hNeGom/dbg-s9001-new-r1, iMNLR6AE/dbg-s7-new-r2,
Zf1p9VMM/dbg-s9001-new-r2, lxSfHgxt/ctl-s7-on, lxSfHgxt/ctl-s7-off, lxSfHgxt/ctl-s9001-on, lxSfHgxt/ctl-s9001-off,
r92JBbJU/ctl-s9001-fold-on: 0 false alarms, all carry ticks 'ok'.

Not used: r92JBbJU/ctl-s9001-fold-off has audit lost_part = true but is not on the named list; it was left out of scoring
and of the kept set. It needs a decision from the owner.

Test seeds (9202, 9205, 9312): results are appended in section 6, after the rule was committed.

## 5. Early warning (question 4): no claim

Dev-only check, after the rule was frozen. For each lost dev run, the closing excursion x and the torque fraction f were
smoothed (100 ms) and their slope taken over the 1.7 s before the 5 mm onset:
- X3bT2JRA/dock2-s9001-new-r1: 1.7 to 3.1 mrad/s; j2n595cp/dock2-s7-new-r1: 0.3 to 0.5 mrad/s; ctl-s7-fold-off: 2.0 to 3.8 mrad/s.
- Kept dev runs over 1.7 s windows from 26 to 60 s: 95th percentile 1.9 to 2.3 mrad/s, maxima 1.9 to 3.3 mrad/s.
The pre-onset slopes of the lost runs fall inside the range of the kept runs, so creep is not separable at this window.
The torque collapse and the excursion appear within about 0.1 s of the 5 mm onset, not before it. No early-warning
claim is made.

## 6. Test seeds (scored once, with the frozen rule; no retune)

Scorer: validation/insert_tail_study/loss_monitor_score.py at commit d68822460 (scorer fixes from review, rule unchanged).

| Run | outcome | alarm t (s) | vs drop15 (s) | vs 5 mm onset (s) | notes |
|---|---|---|---|---|---|
| lxSfHgxt/ctl-s9202-off | detected | 45.954 | -0.126 | +0.434 | see below |
| r92JBbJU/ctl-s9205-off | unscorable (alarm, no drop15 in the record) | 19.219 | n/a | n/a | run ends at 19.33 s, before the t = 20 s reference the truth reader uses |

Kept test runs: lxSfHgxt/ctl-s9202-on, lxSfHgxt/ctl-s9312-off, lxSfHgxt/ctl-s9312-on: 0 false alarms (3 runs).

Counts: losses 2 (1 detected, 1 unscorable with an alarm 0.107 s before the 19.326 s stop time); kept 3, false alarms 0.
Development (3 losses, 10 kept): 3 detected, 0 false alarms, as in section 4 (the fixed scorer gives the same outcomes).

Caveats on the test results:
- ctl-s9202-off: the 5 mm onset at 45.52 s is a transient wobble (part distance -2.5 to -6 mm, recovering to about 0 by
  45.72 s). The sustained departure starts at about 45.80 s (-6 mm and falling to -34 mm). Against that point the alarm is
  +0.15 s. The frozen onset definition gives +0.43 s. Both are reported; the frozen definition is kept as the scored value.
- ctl-s9205-off: the monitor arms at 19.04 s, one second after the carry start, so only about 0.3 s of the run is covered.
  The scorer cannot compute drop15 because the run stops before t = 20 s. The alarm is 0.107 s before the stop time the
  owner quoted (19.326 s). No test-seed definition was changed after the result.
- Coverage gap: the 1 s reference window after the carry start is not monitored. A loss in that second is not covered.
- Not tested: the ctl-s9001-fold-off run (audit lost_part true, not on the named list) was not scored.

## 7. Wiring note for the docking controller (navigation.py is not edited here)

Call once per 1 ms tick from the carry start, with the right-hand encoder columns (ENCODER_COLS) and the torque commands
just sent (TORQUE_COLS). Build the monitor with part_monitor.from_window on the first 1.0 s after the carry start.
On status 'alarm': zero the walk command, hold, record the reason (monitor.alarm), and do not walk further.
On 'invalid': do not alarm; keep the hold; do not treat it as evidence. 'off' means the flag is unset and nothing acts.
The monitor reads only policy-side inputs. The torque signal is the policy's own command, so the alarm needs both
terms, and the excursion term is the physical part of the evidence.
