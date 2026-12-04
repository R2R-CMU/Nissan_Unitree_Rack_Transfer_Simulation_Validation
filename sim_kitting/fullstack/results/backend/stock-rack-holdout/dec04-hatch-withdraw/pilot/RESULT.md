# Result: `stock-openfollow-gs` v `stock-posture3-gh`, registered pilot (PROTOCOL.md, checksum verified) — NOT PASSED

72 single transfers, S03/S06/S09, seeds 621-632, interleaved; read with `read.sh` (`result.txt`, per-run `*.json`/`*.txt`).

| arm | transfers | placed unaided | reached hand-open | part depth change in 'open', median | outward > 20 mm | hand depth change, median | any robot body on the target rack, median share of 'open' |
|---|---|---|---|---|---|---|---|
| control `stock-posture3-gh` | 36 | 28 | 35 | +0.8 mm | 12 | -5.0 mm | 12% |
| candidate `stock-openfollow-gs` | 36 | 24 | 33 | +4.4 mm | 1 | +17.3 mm | 31% |

- Primary (candidate median at least 5 mm further in than control): +3.6 mm, **failed**.
- Outward > 20 mm not higher: 1 v 12, passed.
- Placed unaided not lower by more than 2: 24 v 28, **failed**.

**Not adopted.** No placement gain was shown; harm was not shown either (3 of the candidate's 12 losses ended before
release, where both trees run identical code, and the same control placed 21 of 30 on these sources an hour earlier).
Correction to the protocol's preamble: the S06 development run's rack contact (42%) was above, not within, the control
range then seen (19-33%); the column above counts any robot body, not only the hand.

**Post hoc (`posthoc.txt`, `posthoc2.txt`, `../mechanism/pilotpost.py`; not part of the test):**
- Candidate losses after release: 1 of 9 moved outward > 20 mm during 'open', but
  7 of 9 had moved outward > 20 mm by the end of withdraw, and 8 of 9 were tilted > 10 deg. Control losses: 6 of 7
  pulled out during 'open'. Whether the candidate's fingers still carried those hatches out, or the deeper hand tilted
  them during 'open', was not measured (no contact or tilt read at the last 'open' tick).
- In single transfers a pull-out during 'open' is not always a loss: control placed 6 of 12 (pilot) and 4 of 6 (test
  bed) hatches that moved outward > 20 mm in 'open'.
- Right hand and wrist on the target rack during 'open' (median share of ticks): control placed 17%, lost 0%;
  candidate placed 31%, lost 27%.
- Paired by seed: both placed 20, control only 8, candidate only 4, neither 4.
