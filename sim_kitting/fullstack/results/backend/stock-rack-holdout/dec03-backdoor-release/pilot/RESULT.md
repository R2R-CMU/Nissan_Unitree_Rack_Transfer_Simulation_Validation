# Pilot result: flared back-door V guides (`stock-flarev-gn`) v adopted (`stock-posture3-gh`) - no benefit shown, not adopted
Completed 2026-12-03 ~19:55 EST; 64 single-transfer runs, seeds 301-308, both arms on every seed (`PROTOCOL.md`,
written before the runs).

| pair | adopted: seated | flared: seated | seated doors' angle error, median (adopted / flared) |
|---|---|---|---|
| S01 -> D01 | 5 of 8 | 4 of 8 | 6.3 / 3.1 deg |
| S13 -> D03 | 6 of 8 | 4 of 8 | 4.3 / 2.3 deg |
| S10 -> D05 | 3 of 8 | 1 of 8 | 12.0 / 2.1 deg |
| S07 -> D02 (harm check) | 4 of 8 | 6 of 8 | 3.6 / 4.0 deg |

**Decision rule** (candidate must seat at least 6 more of the 24 on the three worst pairs): 9 v 14 (all four pairs 15 v 18 of 32; a difference this size is within chance, sign of
the effect unknown). **Fails the rule: no benefit shown; not adopted.** The change was not independently reviewed.
Lost flared doors: mostly left tilted in the pocket (`placement_unverified_by_camera` 11 of the 15 lost).

Scorer-side, at hand-open (`atopen.py`, output `atopen.txt`): the flared candidate's lost doors were
mostly released 26-48 mm too deep or too shallow in the pocket, or 85-95 mm up where seated ones were at 64-75 mm;
sideways offsets, which the wider V was built to absorb, were not the main problem in these runs. Post hoc, on the
doors that seated (selected by outcome): those in the flared V finished squarer (2-3 v 4-12 degrees).
The sideways offsets the flare targets were rare in these single transfers, so the flare is **untested rather than
refuted** for the order failure; the tree is kept.

**The test did not reproduce the failure context for two of the three pairs.** As single transfers the adopted
controller seated S01 and S13 11 of 16, against 6 of 32 in its 15-part orders; S10 3 of 8 against 5 of 16 (no gap);
S07 4 of 8 against 11 of 16. In orders the top row fills D2, D4, D5, D1, D3 (parts 3, 6, 9, 12, 15): time
in the order, rack fill (neighbouring doors already placed) and the pocket itself are confounded; which of these
matters is being checked on the recorded orders. Future fixes for these pairs need an orders test, or a lane test that starts from an order-like state.
