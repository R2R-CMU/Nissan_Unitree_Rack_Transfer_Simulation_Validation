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
