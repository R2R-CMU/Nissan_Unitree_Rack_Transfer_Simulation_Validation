# Amendment 6: `stock-pathleg-gr` v adopted `stock-posture3-gh` (registered; S11 seeds 501-524, guard seeds 531-542) — 2026-12-04 00:06 EST

**Verdict: NOT PASSED (S11 placed criterion). Not adopted; no orders study.** Protocol and readout checksums verified
(`../PROTOCOL-a6.sha256`); all 168 runs present; both arms interleaved per seed. Rows: `a6.txt`, `a6.json` (`a6.py`).

| Criterion (registered) | gh | gr | bar | met |
|---|---|---|---|---|
| S11 rotation in hand > 45 deg (of 24) | 8 | 0 | <= 6 and >= 6 fewer | yes |
| S11 placed unaided (of 24) | 17 | 19 | >= gh + 6 | **no** |
| Guard placed unaided, pooled (of 60) | 42 | 38 | >= gh - 4 | yes (at the bar) |
| Guard, worst source (gr - gh, of 12) | | S12 -2, S08 -2 | > -5 | yes |
| Stop or fall during the departure | 0 | 0 | 0 | yes |
| Median carry duration S11 / guard | 15.6 / 10.1 s | 16.7 / 10.9 s | <= +3 s | yes |

Per guard source (placed of 12, gh v gr): S01 7 v 7, S12 7 v 5, S08 11 v 9, S04 11 v 10, S15 6 v 7.

What it shows:
- The mechanism is fixed: gr never let the pillar turn past 45 deg in the hand at S11 (max 44 deg; control 8 of 24
  at 73-92 deg, all lost as load_observation_missing). Across the three registered or piloted tests of this family
  the over-45 count was 3 v 10, 5 v 17 (gq) and 0 v 8 (gr).
- The outcome gain is not shown: in this batch the control placed 17 of 24 at S11 (earlier batches on the same
  code and options, checked by hash: 2 of 12, 3 of 8, 7 of 24). Of gr's 5 losses, 4 are at insertion or the
  placement check (placement_unverified_by_camera 3, insert_not_completed 1) and 1 a camera timeout.
- The S11 bar (+6 of 24) assumed a control near the earlier rate; with the control at 71% it needed 23 of 24,
  possible but unrealistic. A design weakness of the bar, recorded here; it does not change the verdict.
- Guard: 4 fewer of 60 pooled, exactly at the bar; carry +0.8-1.1 s.

## Post hoc (after the verdict)
- Paired by seed (`paired.txt`): see that file for both / gh only / gr only / neither per source.
- Why the control placed 17 of 24 (`diag.txt`, `depth-gh.txt`, `depth-gh-old.txt`): work orders and scenes are
  identical across seeds (diffed). The pillar went as deep into the supply rack as in earlier batches (median +70 v
  +69 mm), but turned past 45 deg less often (8 of 24 v 27 of 44). A diagnostic rerun of the adopted controller
  alone (label -diag, interleaved old and new seeds) placed 3 of 12 on the new seeds 501-512 (this batch: 9 of 12)
  and 3 of 12 on old seeds 431-442 (earlier: 3 of 12); the same seed gave the same outcome in only 4-8 of 12. So the
  high control rate belongs to this batch, not to its seeds; single-transfer outcomes are not reproducible run to
  run (GPU physics), and only interleaved comparisons within one batch are valid. The cause of the batch shift is
  not identified.
- Batch comparison on the same seeds 501-512 (`batch.txt`): before the carry the two control batches match (in-hand
  rotation at end of lift 12-23 deg and extract 21-39 deg in both; carry starts at the same time and within about
  4 cm of the same pelvis position). They separate during the carry (rotation past 45 deg in 3 of 12 v 6 of 12) and
  at insertion (the rerun lost 3 more after a clean carry: insert_not_completed). Recorded as unexplained:
  run-to-run divergence from the same start, larger than earlier batches suggested.

**Correction 2026-12-05** (`../unaided-recount.py`, `../unaided-recount.txt`): the readout counted a placement as
unaided with a `help` key that the score files do not have, so placements where the robot requested help or an
operator intervened were counted as unaided. S11 rows are unaffected (no assisted placements). Recounted guard,
placed unaided of 60: gh **35**, gr **37** (not 42 and 38); per source gh v gr S01 6 v 7, S12 5 v 5, S08 11 v 9,
S04 10 v 10, S15 3 v 6; worst source (gr - gh) S08 -2 (S12 is 0, not -2). The guard criterion is met with margin instead of at the bar; the verdict (S11 placed
criterion not met) is unchanged.
