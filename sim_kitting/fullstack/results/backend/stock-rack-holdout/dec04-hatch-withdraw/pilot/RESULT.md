# Result: `stock-openfollow-gs` v `stock-posture3-gh`, registered pilot (PROTOCOL.md, checksum verified) — NOT PASSED

72 single transfers, S03/S06/S09, seeds 621-632, interleaved; read with `read.sh` (`result.txt`, per-run `*.json`/`*.txt`).

| arm | transfers | placed unaided | reached hand-open | part depth change in 'open', median | outward > 20 mm | hand depth change, median | hand-rack contact, median share of 'open' |
|---|---|---|---|---|---|---|---|
| control `stock-posture3-gh` | 36 | 28 | 35 | +0.8 mm | 12 | -5.0 mm | 12% |
| candidate `stock-openfollow-gs` | 36 | 24 | 33 | +4.4 mm | 1 | +17.3 mm | 31% |

- Primary (candidate median at least 5 mm further in than control): +3.6 mm, **failed**.
- Outward > 20 mm not higher: 1 v 12, passed.
- Placed unaided not lower by more than 2: 24 v 28, **failed**.

**Not adopted.** Post hoc (`posthoc.txt`, not part of the test): the candidate did what it was built for — hatches
pulled outward more than 20 mm fell from 12 to 1 — but did not place more of them. Its 9 hatches lost after release were
mostly not pulled out (part depth change -14 to +14 mm, one -39), while its hand went 17 mm deeper and touched the rack
about two and a half times as much. A likely reading is that the deeper hand disturbs the hatch in another way (tilt
or position), so the camera then fails to confirm it; not measured. 3 candidate transfers ended before release on
camera timeouts / missing load observation (control 1 orientation failure). Paired by seed: both placed 20, control
only 8, candidate only 4, neither 4.
