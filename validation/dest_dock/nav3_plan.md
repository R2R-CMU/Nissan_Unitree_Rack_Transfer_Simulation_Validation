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
