# dev/nav3: destination "Rack lost" fix, pre-registered paired test (simulation only)

Written before any run of arm F on the test panel. Development seeds 7000-7019 were used for the baseline failure table and
for diagnosis. Reserved and spent seeds (5000-5899, 3460-3619, 611-615, 641-645) are not used.

## Change under test (flag NAV3_DEST_REACQUIRE=1, default off)

DestApproach only (leg 2, which the loaded carry phase also reuses):
1. Acquisition sweep: over all ACQUIRE_RANGES candidates, take the passing fit with the most front points, instead of the first
   candidate that yields any fit.
2. Re-acquisition: after acquisition, if no accepted fit for REACQ_LOST_S = 0.1 s, run the same best-support sweep.

Trace check: with the flag off, the wt tree must reproduce the baseline trace_sha256 on seeds 7000 and 7001.

## Panel and arms

- Seeds 7100-7139 (40), interleaved: for each seed, arm B (frozen 9dd7ebfa tree) then arm F (wt tree, flag on).
- Same flags in both arms: `--solver stick --turn-offset 0.04 --sensor-error --tag-board --start-check-v2`.
- One process at a time; RAM gate of 20 GB available before each run. Logs on in both arms (record-only).

## Endpoints

1. Truth-checked full loop: all three legs succeed, zero falls, zero rack or invalid contacts.
2. Destination "Rack lost" count per arm (mechanism).
3. Falls and contacts per arm; loop time median and p95.

## Adoption rule (all must hold)

- F full loops > B full loops on the panel, and the exact McNemar test favours F (one-sided p < 0.05 is not required, but the
  discordant pairs must be F-only > B-only).
- F has no more falls and no more contacts than B.
- Median loop time is not more than 2 s worse in F.
- If the rule fails, the flag stays off and the result is reported as measured.

Whatever the outcome, every failure is reported by class and by arm. The rule is not changed after the panel is seen.

## Status (18 December 2026, later): panel stopped early

The paired panel was stopped early by the coordinator after one pair (7100: B full loop 81.5 s; the F run was killed
at its start). Reason: at roughly 5-10 min per run, 40 pairs take about 7-8 hours, and the panel competes for CPU with
the held-out batch. The fix targets destination "Rack lost", about 1-2% of loops, which 40 pairs cannot resolve. The
flag stays off by default and is not adopted. Partial outputs are kept at the worktree-external path
`/home/r2r/nissan-dev-2rsm0cZs/panel2` (B/s7100 complete; F/s7100 incomplete).

## Status (18 December 2026, evening): flagged candidates, single-seed checks only, no panel

No 40-pair panel has been run for these flags. Results are single-seed observations from the traced reruns (dirs under
`/home/r2r/nissan-dev-2rsm0cZs/{fo2,bh,bs,sc,turn7009,fo3,trace3300}`):
- Flag off (NAV3_* unset) on the final code: trace_sha256 equals baseline on seed 7000.
- NAV3_BRAKE_HOLD=1: 7000 still fails (S13 corridor; the hold starts only at ~5.2 s and the robot keeps drifting back); 3389 full loop (baseline destination corridor stop); 3322 still fails (S13 corridor). A first version (backward allowed, 2 cm deadband) was reviewed as unsafe and replaced by the forward-only version (commit 0a868874).
- NAV3_BACK_SEED=1: 7008 moves from "rack front lost" to "move timeout" at 0.305 m in the second back-walk; 3399 full loop (baseline vis_back lost).
- NAV3_START_CORR=1: overshoots. 7016: a 0.087 m error gave a 0.187 m forward walk; 3303: a ~0.10 m request walked 0.166 m. Walk distance is nonlinear in the request (0.05 m requests walk about 0.02 m; 0.10 m requests walk 0.17 m). The flag does not fix the start check and should not be adopted. Closed-loop small steps are the open question.

## Addendum (19 December 2026): standstill step table, turn fix, and pre-registered 40-seed panel

### Step-response table (unloaded, stick profile, trimstack.step_table, seeds 1 and 2)
Command is held for 3 s from a random onset (0.56 to 0.75 s). Realized is the mean body velocity (yaw rate or speed)
over that window, from plant truth (scoring only). Both seeds agree to within 0.01.

| command | realized |
|---|---|
| yaw 0.10 rad/s | 0.067 |
| yaw 0.20 rad/s | 0.113 |
| yaw 0.30 rad/s | 0.172 |
| yaw 0.40 rad/s | 0.31 |
| lateral 0.05 m/s | 0.00 |
| lateral 0.10 m/s | 0.02 |
| lateral 0.15 m/s | 0.02 |
| forward 0.10 m/s | -0.01 |
| forward 0.20 m/s | 0.16 |

Reading: the gait has a start threshold. Small yaw commands (0.1) realize about 2/3 and below that nothing moves.
Lateral commands from standstill realize almost nothing at 0.05 to 0.15 m/s (the carry agent sees the same pattern
loaded). Forward 0.1 does not move; 0.2 does. The table is reproduced with `python -m trimstack.step_table --base DIR`.

### NAV3_TURN_FIX (default off)
Minimum turn command 0.2 rad/s (from the yaw rows), and a stall-accepted turn when the residual is under 0.1 rad, the
yaw has not moved by 0.01 rad for 0.5 s, and at least 1 s has passed since the turn began.
- Seed 7009 with the flag on (code 7dadcdf4): full loop 80.3 s (baseline: turn move timeout).
- Flag-off trace_sha256 on the final code: 7000 equals logbase2 (a29b5601...), 7008 equals logbase2 (7191d8a8...).

### Pre-registered panel (committed before any panel run)
- Code: this commit (7dadcdf4). Flags on: NAV3_BRAKE_HOLD=1 NAV3_BACK_SEED=1 NAV3_START_CORR=1 NAV3_TURN_FIX=1. Profile:
  --solver stick --turn-offset 0.04 --sensor-error --tag-board --start-check-v2. Trace off.
- Seeds: 7200 to 7239 (40 seeds). These have not been run in any earlier arm. No tuning on them: any change after this
  commit starts a new panel on new seeds.
- Primary outcome: full loop (mission done, no fall, no rack contact). Reported as k/40 with Wilson 95% CI.
- Reference: the earlier flag-off baseline on seeds 7000 to 7019 (15/20 full, code 9dd7ebfa). This is NOT a paired
  baseline on these seeds, and the comparison is labelled as such.
- Secondary: median and p95 of full-loop time over full runs; falls; rack contacts; and every failure with its stop
  reason and leg.
- Adoption rule (pre-registered): a flag set becomes default-on only if the Wilson lower bound of the panel success rate
  exceeds 0.75 and falls and rack contacts are zero. Otherwise the flags stay off and the result is reported as measured.
- Execution: two lanes if free RAM is at least 14 GB at start, else one lane. Outputs under
  /home/r2r/nissan-dev-2rsm0cZs/panel40 (one directory per seed; no run dir is overwritten).

### Panel result (40 seeds 7200-7239, flags on, code 7dadcdf4)
Full loop (mission done, no fall, no rack contact): 33/40 = 82.5%, Wilson 95% [68.0%, 91.3%]. Median full-loop time
76.7 s, p95 82.2 s. Falls 0. Rack contact in 1 run (7222: 39 ms of target_cart contact in the destination leg; counted as a
failure under the pre-registered definition, and the mission reported done).
Failures (7 runs):
- 7200 S13 approach: stopped outside the approach corridor
- 7205 S13 approach: stopped outside the approach corridor
- 7204 Destination approach: stopped outside the approach corridor
- 7206 Destination approach: stopped outside the approach corridor
- 7226 Destination approach: stopped outside the approach corridor
- 7210 vis_back: move timeout
- 7222 rack contact (target_cart, destination leg, 39 ms)
Adoption rule: Wilson lower bound 68.0% does not exceed 75%, so the flags stay off by default. The comparison with the
15/20 baseline is unpaired (different seeds, and the baseline is historical). The tabulator was changed once during the
panel, before the last seed finished, to count a run with rack contact as a failure; this matches the definition
pre-registered above, and no run was re-scored.
Outputs: /home/r2r/nissan-dev-2rsm0cZs/panel40 (per-seed dirs and lane manifests); tabulation /home/r2r/nav3-tools/panel40_tab.txt.

### Diagnosis of the 7 panel failures (7200-7239, spent for adoption; read-only, truth for evaluation)
Errors are truth minus goal at the stop (goal x, y from s13_goal / dest_goal; yaw is the world yaw).
- Group A, longitudinal backward drift after the brake, 5 runs:
  - 7200 (S13): stopped at t=5.28 s, x_err -0.083 (trips the 0.075 corridor), y -0.002, yaw +0.098. Walking at 0.18 m/s,
    the robot was at x_err -0.02 at t=4.0 s, then drifted back 4 to 5 cm during the brake and settle, with yaw growing from +0.05 to +0.10.
  - 7205 (S13): stopped at 5.34 s, x_err -0.059, y -0.014, yaw +0.157. The yaw tripped the 0.16 rad gate. Yaw drifted
    during the brake with zero yaw command, because the brake hold's yaw deadband (0.16, set by fix 3) equals the corridor limit.
  - 7204, 7206, 7226 (destination): the robot reached x_err -0.02 to -0.03 at about 4.2 s after the leg started, then drifted
    back 7 to 9 cm within about 1 s (x_err -0.09 to -0.10, y within 0.03, yaw 0.05 to 0.12). The hold's x deadband (0.075) engaged only after the
    drift had reached the tolerance edge.
  - Lateral is not the cause: |y_err| at the stop is at most 0.02 in 4 of 5 runs and at most 0.014 in the S13 pair. The
    lateral step-table stall does not apply to these stops.
- Group B, 1 run: 7210 vis_back move timeout. After the turn to yaw +0.05 at 63 s, the robot stood still (x -0.60, y 1.20 stable) while its
  yaw drifted from +0.007 to +0.27 over 66 to 84 s with zero command in the waiting state (no rack-front fit). The rack front fell
  outside the fit window, and the primitive timed out at 84.26 s.
- Group C, 1 run: 7222 target_cart contact, 39 ms. At t=36.93 s the right_hand_index_1_link touched target_row3_shelf and target_cart.
  The pelvis was at x -0.275 (7 cm past the goal at -0.347), y -0.09 (3 cm off), at about 0.19 m/s, and it bounced back after contact. The
  brake was triggered at about 36.3 s (brake_lead 0.06 m), and the robot coasted about 0.06 m before stopping. The planner margin was 0.06 m
  of brake lead, which is short for 0.19 m/s.
Grouping: A 5 (71%), B 1, C 1.

Fixes behind flags (commits d9846099, 1a55e571):
- NAV3_BRAKE_TIGHT=1 (with NAV3_BRAKE_HOLD=1): deadbands 0.02 m x, 0.02 m y, 0.05 rad yaw. Targets group A.
- NAV3_VISBACK_HOLD=1: yaw hold toward the walk-back start heading while waiting for the first fit. Targets group B.
Not yet tested: no runs were made with these flags. Group C has no fix yet (brake lead or coast at 0.19 m/s).

### Destination brake analysis from existing panel logs (7200-7239, no new runs)
Brake trigger = first accepted destination visual frame with range < goal + 0.06 m. Speed is pelvis truth over the 0.2 s before
the trigger. The table covers 40 destination legs with a trigger.
Trigger speed bins (x_err = pelvis x minus goal x, at +1.5 s after trigger):
- v < 0.20 m/s (n=12): mean x_err -0.049; min -0.105; 3 of 12 below the -0.075 corridor edge (7204, 7206, 7226).
- 0.20 to 0.25 (n=5): mean -0.049; min -0.070; none below the edge.
- 0.25 to 0.30 (n=9): mean -0.012; min -0.054; 2 runs peak over +0.03.
- 0.30 to 0.40 (n=12): mean -0.003; min -0.031; 7 runs peak over +0.03 (7222 peaked at +0.072, the contact run).
Reading: the coast after trigger is roughly fixed, so the stop position depends on trigger speed. Slow triggers drift back
(group A). Fast triggers coast past the goal (group C). The current brake lead (0.06 m) and the speed profile
(min(0.32, 0.15 + 0.45 (range - 0.065)) outside the 0.25 m creep zone, creep 0.20 inside) do not hold trigger speed in a
band. The realized trigger speed reached 0.36 m/s, above the 0.32 cap. Candidate for a flagged fix: cap speed near the goal
at about 0.2 m/s so every trigger falls in the 0.20 to 0.25 bin (the least spread), and/or a speed-scaled brake lead.
Not tested: no runs are allowed right now.

## Addendum (19 December 2026, later): unloaded arms V and VT on development seeds 7000-7019 (pre-registered)

Label: development; gate pending. Seeds 7000-7019 were used for the baseline failure table and diagnosis, so they are
development seeds and not held-out. No result here is a held-out claim. Not used: 7200-7239 (spent for adoption),
5000-5899, 3460-3619, 611-615, 641-645, and loaded dev seeds 9206 and up.

### Code and trace check (done)
- Code: commit dfe02e1e (NAV3_APPROACH_VCAP with non-finite fallback). The arms add no code change.
- Trace check, all NAV3_* unset on dfe02e1e: seed 7000 gives trace_sha256 a29b5601... and seed 7008 gives 7191d8a8...,
  both equal to logbase2. The check passes; the arms may run.

### Flag encoding and scope (read from code)
- NAV3_APPROACH_VCAP=0.20: value is the cap in m/s, parsed by `_float_env` (unset, 0, non-finite or unparsable = off).
  Class DestApproach only (S13Approach is not affected). Inside 0.40 m of the goal (VCAP_ZONE_M), the walk speed is
  min(vx, cap). The creep zone (inside 0.25 m) already uses CREEP_VX = 0.20, so the cap is inert there; it acts only on the
  0.25-0.40 m band. The brake lead is also speed-scaled when the cap is on: lead = 0.06 + VCAP_LEAD_K (0.25) x
  max(0, v - VCAP_REF_MS (0.20)), where v is the policy's visual range-rate estimate from the last six accepted frames (no
  truth). Before 0.15 s of history the lead stays 0.06.
- NAV3_BRAKE_HOLD=1: corridor-referenced hold in the brake and settle window. Only the exact string '1' enables it.
- NAV3_BRAKE_TIGHT=1: deadbands 0.04 m x, 0.02 m y, 0.05 rad yaw. Takes effect only with NAV3_BRAKE_HOLD=1.
- NAV3_TRACE and the other NAV3 flags (BACK_SEED, START_CORR, TURN_FIX, VISBACK_HOLD, DEST_REACQUIRE): unset in both arms.

### Arm definitions (exact)
- Profile for all arms: `--solver stick --turn-offset 0.04 --sensor-error --tag-board --start-check-v2`, no extra CLI flags.
- Reference (paired baseline): flag off, all NAV3_* unset. Per-seed outcomes on 7000-7019 are taken from logbase2 (its
  result.json records code_sha256 c3877405...). Its count is 15/20 full loops, which matches the historical 9dd7ebfa
  count. Failing baseline seeds: 7000 (S13 stop), 7001 (destination stop), 7008 (vis_back rack front lost), 7009 (turn move
  timeout), 7016 (start-check correction limit).
- Arm V: `NAV3_APPROACH_VCAP=0.20` only. Seeds 7000-7019 in order.
- Arm VT: `NAV3_APPROACH_VCAP=0.20 NAV3_BRAKE_HOLD=1 NAV3_BRAKE_TIGHT=1`. Seeds 7000-7019 in order.

### Outcomes and decision rules (pre-registered)
- Primary: full loop (mission done, no fall, no rack or invalid contact), k/20 with Wilson 95% CI. Scored with the panel
  tabulator (nav3-tools panel_tab.py), so contact counts as a failure.
- Paired: exact McNemar on the same 20 seeds against the baseline. Reported as measured (the exact two-sided p is
  limited by the 5 baseline failures; the best case of 5 arm-only pairs gives p = 0.0625).
- Mechanism endpoint: realised destination brake-trigger speed and stop x_err relative to the corridor (-0.075 m edge),
  compared with the baseline on the same seeds. Trigger is the actual brake onset from the settle or debug logs, not the
  "range < goal + 0.06" rule, because the arms use a speed-scaled lead. Baseline table is built from logbase2 on 7000-7019.
  Realised speed is the body speed, not the commanded cap.
- Secondary: failure class per run (A drift-back, B vis_back, C overshoot or contact, other) with stop reason and leg;
  any rack or part contact; any fall; loop-time median and p95.
- "Clearly helps" (a basis for a loaded proposal, not adoption): (i) no baseline-passing seed is lost in the arm;
  (ii) arm-only full loops exceed baseline-only full loops; (iii) falls and rack or part contacts are not greater than
  baseline; (iv) the mechanism endpoint moves in the predicted direction (trigger speed in the 0.20-0.25 band and no
  group A drift-back among the baseline-passing seeds); (v) median loop time is not more than 2 s worse.
- Nothing here sets a default. A 20-seed result is development evidence only. Any default change needs a new panel on new
  seeds.
- These rules are fixed. They are not changed after the arms are seen.

### Execution
- Sequential runner per arm (at most 2 lanes). Each run waits until at least 20 GB is available.
- Store: one directory per seed under the development store (outside this repository), with a manifest per arm. Arm
  directories are nav3V19 and nav3VT19. Trace-check directories are nav3trc19a (seed 7000) and nav3trc19b (seed 7008).
  No run directory is overwritten.

### Results: arms V and VT on dev seeds 7000–7019 (19 Dec 2026; development; gate pending)

Tabulated with tab19 (TAB_VCAP=1). The comparison is paired with the flag-off logbase2 baseline on the same seeds (15/20 full loops; failing 7000, 7001, 7008, 7009, 7016). Exact McNemar, two-sided.

| Arm | Full loops | Wilson 95% | Arm only / baseline only | McNemar p | Falls | Runs with contact | Median loop |
|---|---|---|---|---|---|---|---|
| V (VCAP 0.20) | 16/20 | 0.584–0.919 | 2 (7008, 7009) / 1 (7010) | 1.00 | 0 | 0 | 78.7 s |
| VT (VCAP 0.20 + BRAKE_HOLD + BRAKE_TIGHT) | 16/20 | 0.584–0.919 | 3 (7008, 7009, 7016) / 2 (7012, 7019) | 1.00 | 0 | 2 | 79.9 s |

Failures:
- **V:**
  - 7000: S13 approach corridor, stop x_err −0.253, the same as baseline.
  - 7001: destination corridor, −0.082.
  - 7010: destination corridor, −0.072. The trigger speed was 0.268 m/s, a drift-back after a fast trigger.
  - 7016: destination corridor, −0.140. Trigger speed 0.293 m/s.
- **VT:**
  - 7000: S13, −0.262.
  - 7001: destination, −0.079.
  - 7012: observation stance outside the approach, +0.077, with 2 contacts.
  - 7019: destination, +0.098, with 1 contact. A forward overshoot.

Pre-registered verdict:
- **V:** NOT "clearly helps". It lost one baseline-passing seed (7010).
- **VT:** NOT "clearly helps". It lost two baseline-passing seeds (7012, 7019) and added contacts.

Neither arm becomes a default.

Mechanism:
- The realised trigger speed still reached 0.27–0.29 m/s under VCAP 0.20 (7010, 7016), so the cap does not hold the trigger speed in the 0.20–0.25 band as intended.
- The tight braking deadbands turned two drift-backs into forward overshoots with contact.

A loaded test of these flags is not proposed on this evidence.
