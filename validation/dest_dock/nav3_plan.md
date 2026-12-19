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
