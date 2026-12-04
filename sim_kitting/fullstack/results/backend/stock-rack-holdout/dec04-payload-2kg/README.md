# 2 kg payload disclosure (adopted controller, unchanged), started 2026-12-04 00:24 EST

Measurement, not a candidate. Project material mentions a 2 kg payload requirement; the simulated proxy parts weigh
85-99 g. Tree `onboard-frozen-stock-payload2kg-pm` = adopted `stock-posture3-gh` with every proxy part set to 2.0 kg
(`nissan_parts.py` only). Single transfers from S01 (back-door finisher), S02 (B-pillar), S03 (hatch finisher),
seeds 551-556, interleaved per seed with the adopted controller at nominal mass. Readouts: placed unaided, stop,
where in the sequence the part is lost, drops. No pass/fail bar: this reports what happens. The earlier physics-only
controller's one-job sweep (`results/load-sensitivity.json`) failed at 0.5, 1 and 2 kg.

## Result (2026-12-04 00:43 EST; `read.txt`, `read.py`)

**At 2 kg the adopted controller placed 0 of 18 parts (nominal mass, same seeds, interleaved: 11 of 18).** In every
2 kg run the part left the hand (more than 6 cm from the grasp point) before reaching the destination: during the
carry for the back-door finisher (S01, 6 of 6) and B-pillar (S02, 6 of 6), and already while being pulled out of the
pocket for the hatch finisher (S03: extract 4, inspect 1, carry 1). The robot then stops with
`load_observation_missing` (the head camera no longer sees the part in the hand). The pelvis tilted more (median
peak 13-16 deg v 7-8 deg) but no run fell.

| source (part) | nominal: placed | 2 kg: placed | 2 kg: where the part left the hand |
|---|---|---|---|
| S01 back-door finisher | 5 of 6 | 0 of 6 | carry 6 |
| S02 B-pillar | 4 of 6 | 0 of 6 | carry 6 |
| S03 hatch finisher | 2 of 6 | 0 of 6 | extract 4, inspect 1, carry 1 |

What this means: the simulated system as adopted does **not** handle a 2 kg payload; the grasp (proxy grasp feature,
finger force and friction as modelled) does not hold it. This is a statement about the simulation's proxy grasp, not
about the G1 hardware or real parts, whose masses, materials and grasp features are not known here. Nothing
in the controller was tuned for load. Not measured: intermediate masses, grip force limits, arm torque margins.

Scorer's own counts (`onboard-score.json`): part dropped 16 of 18 at 2 kg, 0 of 18 at nominal mass (the remaining two
2 kg parts were left held when the robot stopped).
