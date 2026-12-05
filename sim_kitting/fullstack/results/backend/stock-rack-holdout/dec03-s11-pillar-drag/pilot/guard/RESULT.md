# Guard lanes (Amendment 5): `stock-uniformleg-gq` v `stock-posture3-gh`, sources 1,5,8,12,15 x seeds 461-466 (2026-12-03 22:58 EST)

**Verdict: FAILED (criterion 2). The orders study is not registered.**

| Criterion (registered before the runs) | gh | gq | bar | met |
|---|---|---|---|---|
| 1. placed unaided over the 30 | 22 | 21 | >= control - 3 | yes |
| 2. no source with 3 or more fewer placed | | S01 6 -> 3, S15 5 -> 2 | none | **no** |
| 3. stop or fall during the departure | 0 | 0 | 0 | yes |
| 4. median carry duration | 8.6 s | 10.7 s | at most +3 s | yes |

Per source (placed of 6; rotation > 45 deg): S01 6 v 3 (0, 0); S05 2 v 5 (0, 0); S08 6 v 6 (0, 0); S12 3 v 5 (2, 0);
S15 5 v 2 (0, 1). Per-run rows: `guard.txt`, `guard.json` (`guard.py`).

Correction to Amendment 5: it says "all five rack columns". With column = (source - 1) mod 5, sources 1, 5, 8, 12, 15
are columns 0, 4, 2, 1, 4: column 3 was not tested and column 4 twice (S05 +3, S15 -3; pooled 7 v 7 of 12).
S01 is column 0 like S11, where the option acts most; its three candidate losses (insert_not_completed,
placement_unverified_by_camera x2) all came after carries with 7-23 deg rotation. Being examined (post hoc).

Chain so far for this candidate: pilot missed its bar (by one on rotation and a stop-type criterion); registered
confirmation on fresh seeds passed; this guard failed.

## Post hoc: S01 (column 0) — the option changes what the robot arrives with (22:59)
Sensor replays with the command log (`s01/cmdlog.py`, 12 runs, all replay exactly) and trajectories:
- The robot's own position estimate is as good in both arms at y 1.10, at carry end and at insert start (within
  about 20 mm, `s01/arrive.txt`).
- The carry ends at a different place: target-local lateral -0.19 to -0.22 m in all 6 gq runs v -0.24 to -0.27 m in
  all 6 gh runs (`s01/arrival-pose.txt`); the departure is slower (y 1.10 reached at 6.6-7.7 s v 6.4-6.6 s).
- The integral load trim is larger when the part is placed: at the end of carry x +0.11..+0.125 / y -0.100
  (y at its limit) in gq v +0.04..+0.09 / -0.045..-0.097 in gh, and at the start of insert x +0.058..+0.080 v
  +0.015..+0.042 — no overlap between arms (`s01/trim.txt`).
So the option has a systematic downstream effect at S01 that is not an estimate error: it changes the path and
the trim the robot carries into insertion. This plausibly explains the S01 losses (all at insertion or placement
check) but is not shown to; the candidate is not re-tested as is.
- Where the carry ends relative to the destination cell (`s01/endpose.txt`, truth pelvis at the last carry tick,
  lateral in the dock frame): S11 control -0.026 m v candidate -0.028 m (no shift); S01 control -0.033
  (-0.040..-0.014) v candidate +0.032 (+0.006..+0.037) — opposite sides, 6 of 6 each; S08 and S12 small shifts.
  The dock goal is the same in both arms (target_dock_lateral is a constant), so at S01 the robot stops at a
  different point within the docking tolerance because it arrives from a different direction (it crosses y 1.10
  5-7 cm further out and about 0.8 s later). The redesign must make the route after the gate rejoin the
  control's approach, not narrow the gate (S01 and S11 share column 0 and route). The S05/S15 lateral figures are
  offset by a destination lookup in this script and are not interpretable.
- Paths (`s01/path.txt`, truth): with the option the robot reaches the corner behind the supply rack 2-13 cm further
  out into the aisle (world x -0.47..-0.54 at y 1.10, v -0.39..-0.47; the route's corner is at -0.36). After the
  option stops acting it then takes 3.7-4.5 s from y 1.10 to 1.30 (control 0.8-1.1 s) in 5 of 6 runs, mostly
  stepping sideways back toward the rack, while the sideways load trim runs to its limit (-0.100, `s01/trim.txt`),
  and docks from the side. The failure to rejoin the route at the corner is the thing to fix.

**Correction 2026-12-05** (`../unaided-recount.txt`): one `stock-uniformleg-gq` placement at S01 (seed 464) was
assisted and was counted as unaided (the readout used a `help` key the score files do not have). S01 unaided is
6 v 2, not 6 v 3, and the gq total in criterion 1 is 20, not 21 (still meets its bar of 19). The guard failure stands.
