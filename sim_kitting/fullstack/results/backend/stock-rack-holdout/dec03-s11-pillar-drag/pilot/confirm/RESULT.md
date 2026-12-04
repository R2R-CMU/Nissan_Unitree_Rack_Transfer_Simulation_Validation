# Confirmation (Amendment 4): `stock-uniformleg-gq` v `stock-posture3-gh`, S11 single transfers, fresh seeds 431-454 (2026-12-03 22:34 EST)

**Verdict: PASSED all four registered criteria** -> proceed to guard lanes (Amendment 5), then orders.

| Criterion (registered before the runs) | control gh | candidate gq | bar | met |
|---|---|---|---|---|
| 1. rotation in hand > 45 deg at carry end | 17 of 24 | 5 of 24 | <= 6 and >= 6 fewer | yes |
| 2. placed unaided | 7 of 24 | 13 of 24 | >= control + 6 | yes (exactly at the bar) |
| 3a. stop or fall during the departure (carry start to y 1.10) | 0 | 0 | 0 | yes |
| 3b. placed among runs with rotation <= 45 deg | 5 of 7 | 13 of 19 (68%) | >= 50% | yes |
| 4. median carry duration | 17.6 s | 15.4 s | at most +5 s | yes |

All per-run values: `confirm.txt`, `confirm.json` (script `confirm.py`). Both arms interleaved per seed on the
same four GPU leases. GPU physics is not bit-reproducible; seeds fix the scenario only.

Disclosure: the first run of `confirm.py` measured rotation against the wrong body pair (fixed name part_07 and the
wrist link; in single transfers the moved part has another name) and gave 24 of 24 over 45 deg in BOTH arms, which
is impossible for placed runs. It was corrected to the registered trace7 method (site grasp_center, the active
part, end of 'close' to the last carry sample) before the bar was applied; no other change.

Remaining losses in gq: 5 rotations > 45 deg (load_observation_missing), 5 placement_unverified_by_camera, 1
insert_not_completed. Criterion 2 met exactly at the bar, so the size of the gain is uncertain (7 v 13 of 24).
