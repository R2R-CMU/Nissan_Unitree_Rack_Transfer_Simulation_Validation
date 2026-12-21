# Part3 off-shelf grasp: stance and posture search (planner only; development; gate pending)

Script: `validation/december/p3_stance/p3_stance_search.py` on branch dev/p3-stance (6fb823c1). That branch was cut from dev/extract-p23 at c4d253c6 and does not include the unpushed 8292af4f. Results: `p3_stance_results_20261220.json`. The `status` field in that file says which grids are complete.

## What was searched

- Inputs: the 25 generated part3 off-shelf candidates at their own pulls (d1 0.21, 0.25, 0.30 and 0.35 m), each at its bench-settled pulled pose. The S28 poses are the S25 settle translated by dz = -0.086 m.
- Stance grid:
  - base dx -0.10 to +0.10 m (negative steps back from the rack);
  - base dy +0.05 to -0.30 m;
  - yaw -30° to +30°;
  - crouch at the two designed dock heights, 0.6719 and 0.6217 m. 0.6217 is the deepest designed stance and the deepest SONIC has stood in stored runs.
- Waist: yaw, roll and pitch are free IK joints, held 0.05 rad inside their limits. The right arm only.
- Checks:
  - reach filter;
  - grasp IK;
  - 8 cm approach from the pre-grasp, then closing the hand;
  - withdraw with the part attached until it is fully out of the slot (a small lift, then -x);
  - `_Arm.ff` at every knot (contact, lateral support, torque);
  - clearances by inside test (parity-signed PartSDF, not motion.PartNear): open hand to part, rest of robot to part ≥ 10 mm, right side to rack, part to rack, and fore-aft COM.

## Findings (complete at the 0.6217 crouch for both slots)

**S28, deep crouch 0.6217 (5000/5000): no reachable pair.**
- At most stances the grasp IK or the approach IK fails, because the cradle wrist sits about 0.51 m high.
- Where the arm does reach, the hand and wrist hit the robot's own hips (hip roll/yaw links) on the approach or the withdraw.
- At 0.6719 (partial, 1402 rows) there is also no reachable pair.

**S25, deep crouch 0.6217 (5000 base rows plus 1000 extension rows at dx -0.15/-0.20): 108 ok pairs, covering 10 of the 25 candidates.**
- The ok pairs are spread over dx -0.15 to +0.10. They are not only at the grid edge.
- Pairs per candidate (W1 bench passes: hold / withdraw, out of 4 each):

| candidate | d1 (m) | ok pairs | W1 bench |
|---|---|---|---|
| wc37-705 | 0.25 | 51 | 0/4, 1/4 |
| wc37-2256 | 0.25 | 18 | 0/4, 0/4 |
| wc37-1946 | 0.30 | 9 | 0/4, 0/4 |
| wc37-2472 | 0.35 | 8 | 1/4, 1/4 |
| wc37-3642 | 0.21 | 6 | 0/4, 0/4 |
| wc37-1252 | 0.35 | 5 | 0/4, 1/4 |
| wc37-964 | 0.30 | 5 | 0/4, 0/4 |
| wc37-1462 | 0.30 | 3 | 0/4, 0/4 |
| wc37-1511 | 0.30 | 2 | 0/4, 0/4 |
| wc37-3129 | 0.25 | 1 | 0/4, 1/4 |

- **Comfortable posture for wc37-705.** At (dx +0.10, dy 0, yaw 0) the waist is yaw 0.05, roll 0.36, pitch 0.16 rad, and the waist does not move on the approach or the withdraw.
  - The smallest joint margin is 0.16 rad.
  - Clearances: robot to part 16.5 mm, open hand to part 7.7 mm, hand to rack 4.0 mm.
- **Postures across all ok rows.**
  - Waist yaw ranges from -0.82 to 1.98 rad.
  - In 52 of the 108 rows, waist pitch is at its floor (+0.47 rad).
  - 66 rows move the waist on the approach and 65 on the withdraw.
- **Clearances on every ok row.**
  - Part to resting rack is -2.9 to -3.0 mm, which sits at the graze tolerance.
  - Part to the other rack boxes is at least 1.5 mm.
- **wc37-2472 (d1 0.35) is the only reachable candidate with any bench hold pass (1/4).**
  - Its best row is at (+0.05, +0.05, -30).
  - The open hand passes the part at only 1.0 mm, and the smallest joint margin is 0.028 rad.
- **wc37-2415, the bench-passing cradle (3/4 hold, 3/4 withdraw), is unreachable in every one of its 267 S25 rows and at S28.**
  - In 191 of the 267 rows the grasp pose itself solves.
  - In all 191, the approach from the pre-grasp 8 cm below fails: in 57 the arm or hand touches the row-6 shelf, in 35 the hand or wrist hits the robot's hips, and in 63 the IK does not converge.
  - So the blocker is the candidate's approach direction, not the reach to the grasp pose.

**Crouch bound.** `crouch_legs` with the feet held converges at 0.60 m and fails at 0.59 m.

**No overlap with stroke stances.** The stroke-capable part3 stances in NOTES §11 reach 0.35 m only from (-0.05, +0.15, +15) at the S25 crouch. The grasps here need the 0.6217 crouch, and at dy +0.15 they were not searched. A re-stance and a crouch change are needed between the last stroke and the grasp, with the part left on the shelf at the candidate d1.

**Next candidate to try.** wc37-2415 with a different pre-grasp/approach, one that clears the row-6 shelf and the hips: a shorter approach, or one tilted toward -x. Second choice: wc37-2472, but its bench hold is only 1/4 and its open-hand clearance is about 1 mm.

## Open items

- **The 0.60–0.6217 m crouch band is unrated for SONIC and has not been searched.**
  - `crouch_legs` with the feet held converges there, but no SONIC stance has been rated or used in that band.
  - So the search is not exhausted until that band is rated and searched (or ruled out).
- The S25 grid at the 0.6719 crouch is partial, and so is the S28 grid at 0.6719.
- Lateral offsets dy beyond +0.05 were not searched (the stroke stance is at +0.15).
- Dynamics: SONIC balance at these postures, and the crouch change from 0.6719 to 0.6217 while the part rests on the shelf.

## Not checked

- Dynamics, and SONIC balance and tracking at these extreme waist postures.
- The torso move from the dock posture to the grasp posture.
- The closed hand against the part.
- The strokes that bring the part to d1.
- Perception error.
- The NOTES claim "wc37-705 at 1 of 36 S28-posture stances" was not reproduced with the planner's arm-only ik_check (0 of 90; their grid is unknown). With the waist free, this search finds wc37-705 at 51 S25 stances at the S28 crouch depth, which agrees with it qualitatively.

## Approach family for wc37-2415: cone and two-segment pre-grasp (planner only; development; gate pending)

Written before any run of this family. Status: design only at the time of writing.

**Question.** wc37-2415 is the bench-passing cradle (W1 hold 3/4, withdraw 3/4). Its grasp solves at 179 S25 stances at the 0.6217 crouch (the 8 cm straight approach fails at all 179, in approach: 57 touch row-6 shelf, 35 right/left hip links, 63 wrist IK not converging, 24 other). Does a different approach direction or a shorter approach make any of those 179 stances approach- and withdraw-feasible?

**Stances.** The 179 unique (dx, dy, yaw) stances at z = 0.6217 where the 8 cm grasp row reached the approach stage, taken from the frozen snapshot of grid4_S25 plus grid4x_S25. Those include dx -0.15 and -0.20 (outside the -0.10..+0.10 registered grid); they are reported separately. No other stance is run.

**Approach variants (51 per stance; generic option, not candidate-specific).** Let d be the candidate's own unit approach direction (the direction from the grasp pose to its pre-grasp). Variants:
- straight: length L along d, L in {0.02, 0.04, 0.06} m (3);
- tilted, one segment: length L along the direction u(phi) = cos(25 deg) d + sin(25 deg) (cos(phi) b1 + sin(phi) b2), with b1 the unit vector toward world -x projected perpendicular to d, b2 = d x b1, and phi in {0, 45, ..., 315} deg (8 azimuths; phi = 0 is the direction in the cone closest to -x) (24);
- tilted, two segments: first L/2 along u(phi), then L/2 along d (24).
The 8 cm straight pre-grasp is not re-run (already failed at every stance).

**Per stance.** The grasp solutions are the top 3 by widest joint margin (the existing solver output, unchanged). Variants are tried in the order above, and for each variant each of the 3 grasp solutions in order. The first passing (variant, solution) is recorded and the stance is then done. If none passes, the stance is recorded with its failure counts by stage over all tails tried.

**Acceptance (unchanged from the existing check).** A tail is ok only if all of these hold:
- every approach knot passes the planner static check (`_Arm.ff`, rack/self contact and lateral support) with the open hand, and joint steps are at most 0.28 rad;
- the closed hand passes at the grasp;
- the withdraw with the part attached passes unchanged (lift, then -x to 30 mm past the far end; continuity; `_Arm.ff` with the part load);
- clearances at the existing thresholds: robot to part at least 10 mm; open hand to part at least 0; hand to rack at least 0; part to other rack boxes at least 0; part to resting box at least -3 mm (graze tolerance); fore-aft COM margin at least 10 mm.
Joint margins are reported, not gated.

**Failure stages reported.** Per tail: grasp IK, approach IK / discontinuity, approach collision (by named body), close, withdraw, and each clearance; counts per stance. A tail that fails in more than one place is counted at the first failing stage.

**Not done.** No bench trial is run on the new approach; a planner-ok stance here is still only planner-feasible. The search code runs on the trimstack of branch dev/p3-stance (the reach branch lacks shelf_regrasp.PartClearance); the runner pins that tree and is not committed.

**Status at 13:14 (development; planner only; gate pending).** The cone family code and its unit tests are in place (11 tests pass against the pinned tree). The reviewer found no correctness bugs; its fixes are in (failure classes keep the body name; the resume key includes the family). A one-stance smoke run (wc37-2415, dx -0.10, dy -0.05, yaw -30) did not finish in more than 8 minutes, so the run was stopped. No results exist for this family. At that rate the 179-stance grid is not feasible on one lane. A cost reduction (for example fewer grasp solutions or variants) needs a pre-registered amendment before any full run.

### Amendment A1 to the approach family (written 13:15 before any run of the family; development; planner only; gate pending)

Supersedes the grid in the pre-registration above where they differ.
- **Grasp solutions:** SOLS_TOP = 1. Only the best grasp IK solution (widest joint margin) is tried.
- **Azimuths:** 4 (0, 90, 180, 270 deg). Azimuth 0 is the cone direction closest to world -x.
- **Variants (11):** straight at L = 0.02, 0.04, 0.06 m along d (3); tilted by 25 deg, one segment, 4 azimuths at L = 0.04 m (4); tilted, two segments, 4 azimuths at L = 0.04 m (4). The tilted variants use one length so that the count is 3 + 4 + 4 = 11, as the amendment specifies. Keeping 3 lengths for the tilted variants would give 27; that is not run.
- **Segment order (explicit):** outward from the grasp, the two-segment variant goes first L/2 along the candidate axis d, then L/2 along the tilted direction u. The final move into the grasp is therefore along d. (The pre-registration wording "first L/2 along u, then L/2 along d" is superseded.)
- **Stances:** the 179 stances at z = 0.6217 where the grasp solves and the 8 cm approach was reached. These are all inside the registered dx -0.10..+0.10 grid. The 40 rows at dx -0.15/-0.20 all fail at the grasp stage (none reaches approach), so they are not in the set and no secondary set is run. The "139 inside, 40 outside" split in the brief does not match the rows.
- **Acceptance:** unchanged from the pre-registration (approach knots, closed hand, withdraw, clearance thresholds).
- **Timing gate:** one stance is timed first. If it takes more than 3 minutes, the run stops and the per-tail timing breakdown is reported instead of the grid.
- **Execution:** 2 lanes, each on half the grid by shard, with per-row resume.
- **Pinned runner:** the search imports the trimstack tree of the dev/p3-stance branch (the reach branch lacks the shelf-regrasp clearance module). A small runner pins that tree before importing this script. The runner lives outside the repository and is not committed.
- **Tests:** 12 unit tests pass against the pinned tree.

### Amendment A1 run: stopped at the timing gate; partial result (13:28; development; planner only; gate pending)

- One stance timed first: 11 tails in 0.64 s, all rejected at approach. Gate passed, so the grid was launched on 2 lanes.
- Stance stall: after 58 stances (of 179), both lanes stopped progressing. Both processes used about 109% CPU and the next stance ran for more than 3 minutes. Both lanes were stopped by PID.
- Per-tail timing breakdown on the stalled stance (dx -0.05, dy -0.05, yaw 15): tails rejected at approach take about 0 s; tails that reach the clearance check take 17 to 67 s each (signed part distance over the approach knots). A timing run on that stance was stopped at its 300 s timeout after 10 of 11 tails.
- Partial result: 58 of 179 stances completed; 0 ok rows; 638 tails (approach 447, withdraw 191, clearance 0 in the completed stances). Summary: p3_family_2415_partial_summary.json.
- The remaining 121 stances are not run. A full run needs a pre-registered cost change for the clearance stage (for example, a cheaper robot-part bound) before it is resumed. This is not done here.

### Amendment A2: exactness-preserving clearance speedup (13:32, before any code change or run; development; planner only; gate pending)

**Why.** Profiling one stalled tail (dx -0.05, dy -0.05, yaw 15; first variant that reaches clearance; 56.8 s) shows where the time goes:
- the open-hand clearance, `signed_min` with every hand point within the sign range tested by the ray-parity inside test, takes about 54 s (about 5,970 inside calls);
- the robot-part clearance takes about 1.3 s;
so the robot-part bound alone would save about 2 percent. The bound below is applied to the open-hand clearance.

**(a) The bound and why it is conservative.** For a hand point p, the box is the axis-aligned box of all CAD triangles (the min and max of every triangle vertex; not the area-sampled set PartSDF.V, which lies strictly inside the mesh and is not used). The part is a watertight mesh and every triangle lies in that box, so the solid part lies inside the box. Gate: the inside test runs only when p is inside that box. Consequences:
- If p is outside the box, so p is outside the part, so its signed distance is the positive unsigned distance d(p) (the same value min_signed returns for an outside point). The inside test is skipped for it.
- If p is inside the box, the inside test runs exactly as before.
- The skip never changes a returned value, because the original code returns d(p) when the inside test is false, and for an outside point the inside test is false for a watertight mesh. The bound is therefore a lower bound on distance, and the sign decision is taken exactly wherever the box does not decide it.
This does not change the open-hand threshold (HAND_PART_MIN_M = 0): a value is negative only when a point is inside the part, and that is still decided by the exact test.

**What does not change.** Triangle selection, the parity test, the threshold, the failure strings, the 11 variants (A1), SOLS_TOP = 1, and the acceptance rule. Robot-part, hand-rack, part-rack and COM are computed exactly as before.

**Expected effect and check.** The 58 stances already completed (dx, dy, yaw listed in the family output) are rerun with the gated code. Every tail must give the same (ok, failure) as the earlier run. Required: 638 of 638 identical. If any differs, the run stops and the difference is reported; the speedup is then not used.

**Unit tests (CAD).** (1) points outside the triangle box have a False inside test (random points in a 2 cm shell); (2) gated equals ungated on points 0.2 to 1 mm inside real faces, including single points; (3) the gate never changes the sign of a value. Review (reviewer pass) found that the first draft used the vertex-sample box PartSDF.V, which is inside the mesh: the point (-0.241715, -0.121648, -0.001040) read -0.000927 ungated and +0.000927 gated. The gate now uses the triangle box, and that point agrees on both functions.

**Stall rule.** One stance over 5 minutes: both lanes are stopped by PID and the result is reported. Two lanes; each lane's stances are split by shard; resume by row.

### Amendment A2 result (13:46; development; planner only; gate pending)

- **Equivalence (required 638 of 638):** the 58 completed stances were rerun with the triangle-box gate. Every tail gave the same ok and failure string as the earlier run: **638 of 638 identical**, 0 differing. Earlier ok count 0; gated ok count 0.
- **Speed: no gain.** The inside test count fell from 5,968 to 5,479 for the stalled stance. Nearly every near-surface hand point is inside the triangle box, so the box gate cannot skip it. The 58-stance rerun took 42 s total against 30 s ungated; no speedup. The cost is the ray-parity inside test itself, about 8 ms per call, roughly 5,500 calls per tail. Robot-part is about 2 s of a 59 s tail.
- **Remaining 121 stances: not completed.** On 2 lanes, the first remaining stance (dx -0.05, dy -0.05, yaw 15) ran over 5 minutes with no row written. Both lanes were stopped by PID at about 5 min 19 s (stall rule). No row was written for the remaining 121 stances.
- **Final counts:** 58 of 179 stances completed; 0 ok; 638 tails (approach 447, withdraw 191; clearance 0). Unchanged from the partial run. The 121 stances are not run.
- **What would finish the grid:** the exact inside test must be made cheaper with the same outcomes (for example, a vectorised parity over all near points, checked against the ungated result on the 58 stances). That changes the implementation, not the rule, and needs its own amendment before a run. Not done here.

### Amendment A3: exact-outcome speedup of the open-hand inside test (13:50, before any code change or run; development; planner only; gate pending)

**Why.** A2 proved exact but gained nothing: the box gate skips almost no hand point, so the cost is the ray-parity inside test itself. Measured on the same CAD (152,186 triangles): about 10 ms per call, and about 5,500 calls per stalled tail. Each call applies the bounding-box predicate `sel` to all 152,186 triangles for each of the 3 rays, so the cost is mostly that full-length numpy work, not the triangles that survive `sel`. (A profile of one call is the first step of the implementation and is reported with the result.)

**(a) Method (implementation only).** Nothing about the test changes: the same three rays, the same `sel` predicate, the same Moller-Trumbore expressions, the same parity-of-hits vote (2 of 3 rays), the same `t > 1e-9` rule.
- For each ray axis, a spatial index over the triangles: a KD-tree (scipy `cKDTree`, built once per part) on the triangle centroids projected onto the two off-axis coordinates, queried with the Chebyshev radius `H + tol + 1e-9`, where `H` is the largest per-triangle half-extent on those two axes. Any triangle that `sel` accepts for a point lies inside that radius, so the index returns a superset; `sel` is then applied to the candidates exactly as before, so the set of triangles that reach the Moller test is identical to the original.
- Per point, the candidates are processed in sorted triangle-id order. If any candidate's barycentric coordinates or `t` lies within 1e-9 of a decision boundary (`u`, `v`, `1-u-v`, `t`, or `|a|` near 1e-12), that point falls back to `PartSDF.inside` unchanged. The fallback is what keeps the result exact where `BLAS` rounding in `qv @ d` could differ from the original.
- The control flow of `signed_min` is kept: nearest-first order from the same `argsort`, break at `d >= SIGN_M`, the `check` argument, and the `+inf` case. Only the inside callback changes. `signed_min` and `signed_min_gated` (A2) stay in the file as references; the A2 triangle-box gate is applied first, as before.
- Nothing in `trimstack` changes. The change is in `p3_stance_search.py` only.

**(b) Equivalence protocol (required to pass before any run).** Two comparisons, both with fixed seeds.
- **E1, inside booleans:** a sample of 10,000 points, seed 20261221, drawn from four strata of the CAD vertex set `PartSDF.V` (the point plus a random unit offset):
  - S1, 4,000 points, offset 0 to 15 mm (the sign range);
  - S2, 2,000 points, offset 0 to 0.1 mm (the near-surface stratum);
  - S3, 2,000 points, offset 15 to 30 mm (outside the sign range);
  - S4, 2,000 points, uniform in the part box padded by `PRUNE_M`.
  Required: `inside_fast(p) == part.inside(p)` for all 10,000 points.
- **E2, signed distance:** for the same 10,000 points, `signed_min(part, [p])` (original) and `signed_min_fast(part, [p])` (new), both with `check=None`. The magnitude comes from the unchanged KD-tree, so the only quantity that can differ is the sign. Required: `|delta| <= 1e-9 m` for every point, and no sign disagreement at any distance. A point that fails either requirement stops the run. (The fallback in (a) makes this exact by construction; the protocol checks it.)
- **E3, the tail outcomes that exercise the inside test:** the 638 tails of the 58 completed stances never reach the clearance block (447 fail at approach, 191 at withdraw), so their 638/638 identity does not exercise the new code and is not evidence for it. So E3 is: rerun the stalled stance (dx -0.05, dy -0.05, yaw 15) and record, for each hand cloud of each tail that reaches clearance, the original `signed_min_gated` value and the new value. Required: identical `hp` for every tail, and identical per-tail (ok, failure string). That is the first check to pass.
- **E4, the required 638/638:** rerun the 58 completed stances with the new code, written to a fresh output and family-log path (not the resume file). Compare each tail keyed by (stance dx, dy, yaw, candidate, d1, variant), not by line order. Required: 638 of 638 identical (ok and failure string). Reported with the E3 result, but it is not evidence for the inside test (see above).

**(c) Timing.** The stalled stance is timed alone before any lane starts, with the old and new code, on the same tails. The speedup is reported as measured; there is no target. A speedup that changes any E1-E4 result is not used.

**(d) If the equivalence fails.** The run stops and the difference is reported; the speedup is not used.

**(e) Remaining run (after E1-E4 pass).** The 121 stances in the remaining list (not the 58 already done) on 2 lanes, sharded by row, with the per-row resume file. Stall rule: a stance over 5 minutes, both lanes are stopped by PID, and the result is reported. Launch gate: two consecutive `free -g` readings of at least 20 GB available, and at most 3 running python processes whose command line contains `trimstack.engine`, `insert_bench` or `run_pinned` (counted with ps; not pgrep -f), before the two lanes start. Nothing else is killed.

**Acceptance and candidates.** Unchanged from A1 and A2: the 11 variants, SOLS_TOP = 1, the four azimuths, and the thresholds. No candidate ID is hard-coded in the code.

### Amendment A3 addendum: the candidate set (13:56, written before the equivalence run and before any A3 timing of a full cloud; development; planner only; gate pending)

The A3 text (a) said the grid is built on the padded predicate `sel`. Three things were measured on the CAD (152,186 triangles) before the run, and the method is changed as follows. The equivalence protocol (b) is unchanged.
- **Padded grid: no speedup.** On `sel`'s own tol band (10 mm), a query has 14,800 candidates (ray axis 0), 5,900 (axis 1) and 1,850 (axis 2). The batched test over them was 10.5 ms per point, against 9.5 ms for the original.
- **`sel` cannot be dropped.** Dropping it (keeping only the projected box of the point) changed 6 of 300 probe points (inside decision and sign). The rays are skewed (RAYS has 0.013 and 0.007 off-axis), so a Moller hit can lie outside the box of the point's own axis-aligned projection, and the original counts it only if it is inside the tol band. The band is therefore part of the definition and is kept.
- **Final method (used for the run):** a grid per ray on the triangles' projections along the ray direction d itself (basis b1, b2 orthogonal to d, boxes padded by 1 nm). Any triangle that can hit has its projection containing the point's projection, so this is a superset of the hitting set; `sel` and the Moller expressions are then applied to the candidates exactly as in the original. Measured: 0.34 ms per point against 9.45 ms (200 probe points, 0 disagreements).
- **Batching:** the near points of one cloud are tested together. signed_min_fast returns the same value as the sequential loop: -d of the first point, in nearest-first order, among points with d < SIGN_M and inside the triangle box, that the test finds inside; otherwise the unsigned minimum.
- **Fallback:** a point with any (point, candidate) pair within 1e-9 of a decision boundary (u, v, 1-u-v, t), or with |a| within 1e-14 of the near-parallel threshold 1e-12, is answered by PartSDF.inside. Pairs with |a| <= 1e-12 are excluded, as in the original.
- **Gate:** the matched-tail rerun (E3, E4) and the 10,000-point protocol (E1, E2) decide, as stated in (b). The 200-point probe is not evidence.

### Amendment A3 result: equivalence E1-E4 (development; planner only; gate pending)

Code: p3_stance_search.py (InsideIndex, signed_min_fast; _tail uses signed_min_fast). First review found an einsum-versus-matmul expression difference (fixed to the original `qv @ d`) and a missing fallback-rate test (added). Re-review is recorded with the commit.

- **E1 and E2 (10,000 points, seed 20261221; strata 4,000 / 2,000 / 2,000 / 2,000 as specified):** inside decisions disagreeing with PartSDF.inside: **0**. Signed distances: |delta| > 1e-9 m: **0**; sign disagreements at any distance: **0**; max |delta|: 0.0 m. 2,987 of the 10,000 reference values are negative (penetrations), so the sign is exercised. Inside test: 11.0 ms per point before, 0.44 ms per point after.
- **E3 (stalled stance dx -0.05, dy -0.05, yaw 15; candidate wc37-2415 at 0.25 m; cone family, 11 tails):** HEAD code and A3 code, run separately. All 11 tails identical on ok and on the failure string. 8 tails reach the clearance block and fail there (robot-part, 0.1 mm text). The failure strings carry the clearance values to 0.1 mm; exact float equality is shown by E1 and E2. Time for this stance: 392.8 s (HEAD) against 84.2 s (A3), both run at the same time on the workstation.
- **E4 (the 58 completed stances, rerun with the A3 code; candidate wc37-2415 at 0.25 m only, as in the A2 rerun):** 638 of 638 tails identical on (ok, failure string), keyed by stance, candidate, d1, variant and solution. Reference: the A2 rerun output in the store. As noted in A3(b), this set never reaches clearance (447 approach, 191 withdraw), so it does not test the inside test; E1, E2 and E3 do.
- **Gate:** E1, E2, E3 and E4 all pass. The remaining 121 stances may run under section (e).
- **Final code (after the re-review):** the review asked for a widened band on v, `e + 8 eps |qv| |d| / |a|`, because the matmul rounding of v grows as 1/|a|. Added; the pairs that now reach the fallback are those with small |a| and v near 0. Re-run on the final code: E1 and E2 (10,000 points): 0 inside disagreements, 0 sign disagreements, 0 magnitude disagreements above 1e-9 m. E3: 11 of 11 tails identical to HEAD. E4: 638 of 638 identical. Unit tests: 22 pass.

### Amendment A3 run: remaining 121 stances (development; planner only; gate pending)

- Run on 2 lanes (shards 0 and 1 of the remaining list), cone family, candidate wc37-2415 at 0.25 m only. Both lanes finished; no stance over the 5-minute stall rule (longest stance 86 s). Sum of stance times 712 s across the two lanes.
- All 179 stances are now done: 638 tails from the first 58 plus 1,251 from the remaining 121, 1,889 tails in all.
- Tails by stage: approach 1,541; withdraw 274; clearance 66; ok 8.
- **Planner-ok rows: 8 of 179** (all with the straight 2 cm variant, first grasp solution). Their stances and margins are in p3_family_2415_a3_summary.json. Every ok row sits at the registered thresholds: part to resting rack -2.98 to -3.00 mm (graze tolerance -3 mm); hand to part at least 4.9 mm; robot to part at least 11 mm. Stances: (0,0,-30), (0,0,0), (0,0,30), (0.05,0,30), (0.05,0.05,15), (0,0,15), (0.05,0,15), (0.05,0.05,30). No bench trial; planner only.
- Correction to the line above: the smallest hand-to-part value on the ok rows is 4.86 mm (not 4.9 mm). All other figures stand.

### Amendment A4: simulation trial of the 2415 clearance stances, pre-registration (written at the time stamp above, before any run; development trial, no gate; not an extraction claim)

**Status.** Pre-registration only. No run has been started. Section "Path finding" records why no run was made. Anything below that depends on a path is conditional on that path being found and registered.

**Path finding (code read on the extract_p23 branch and this branch, 21 Dec).**
- *W1 window bench* (`window_screen.py bench`, extract_p23). Floating hand from `grasp_bench.Bench`. No robot, no waist, no crouch, no stance input, so three stances would give the same run. Its header says truth feeds the observation stand-in. Label: **diagnostic bench, truth-seeded**. Not used for stances.
- *Engine `--shelf-regrasp`* (dev flag, extract_p23). Full robot, SONIC, sensor-driven. Its stroke constants (STROKES, STEP_BACK_M, FINAL_PULL_M) come from the S07 search. The first stroke delivers 0.085 m at the dock, and the second stroke is refused for self-collision (NOTE §8 of extract_p23). The stance is the policy's own step back. It accepts no (dx, dy, yaw), z, or waist input, and it uses the near-CoM regrasp bank, not the cone approach of this family. Not verified for S25. Closest to the mission among the paths read, but it cannot run a chosen stance or posture.
- *Engine `--slot`, `--seed`*: no stance input. Engine fork (`TRIM_FORK_VARIANT`): forces regrasp variants only.
- *Motion bench* (extract_p23 §35): validation FAIL, frozen. Not used.
- *Insert bench, `--stand` warm start*: a placement harness started from a recorded S15 hold, with the stance taken from a stored json. Not an extraction path.
- Conclusion: no existing path imposes a chosen stance (dx, dy, yaw), crouch z 0.6217 and waist posture on the right-arm extraction of part3. Imposing one requires editing engine or policy code. That is the blocker reported to the lead; no harness is built here.

**Stances to run (rule, fixed before any run).** The 8 planner-ok rows in the A3 summary. Rank by min(hand_part_open_mm, robot_part_mm), largest first. Tie-break: larger robot_part_mm first. Take the top 3. The result is:
1. (dx 0.05, dy 0.05, yaw 15): min 4.95 mm
2. (0, 0, -30): min 4.93 mm, robot 18.7 mm
3. (0, 0, 30): min 4.93 mm, robot 15.83 mm
Excluded: the other five rows, all at min 4.86 to 4.92 mm. The spread across the 8 rows is 0.09 mm, so this rule is effectively a tie-break on the planner's own margins. It is registered as written, not as a clearance judgment. The rows are not ranked by any run result.

**Seeds.** One dev seed per stance, assigned in the order above from 516, 517, 518. Before launch, each seed must be checked against (a) every `--seed` in the store run configs and (b) the NOTES of the worktrees. A seed already used is skipped and the next fresh seed (519, 520 ...) is taken. The assignment and the check output are appended to NOTE.md before the first launch. The grep count of "516" across NOTES in this check is not evidence (the number appears as text in many files), so the store-level check is the one that counts.

**Outcomes (registered; the fields each one reads must be logged by the path used).**
- *grasp closed*: hand closure reached the close target and the closed-hand contact holds the part.
- *lift*: part centre rises at least 50 mm off the resting pose, on truth.
- *withdraw distance*: far end of the part, along -x, from its start, on truth. Reported in mm, with the stage at which the withdraw stops.
- *hold*: part shift (mm) and rotation (deg) from the grasp pose, on truth, over the 7 s hold.
- *lost part*: part leaves the hand (part to hand distance over 20 mm, or over 0.2 rad, as in extract_p23 §7).
- *left-arm contact*: must be **0**. Count of contact pairs with any left-arm or left-hand body, over the whole run.
- *rack collisions*: count of contact pairs between the robot and any rack box, and between the part and any non-resting rack box, over the whole run (contact list from the engine or the bench).
- *Truth* is used for scoring these outcomes only. The policy receives none of it.

**Labels.** Any run that uses the part pose from the generator or the settled pose (not from perception) is labelled **truth-seeded** in the result. A run on the W1 floating hand is labelled **diagnostic bench, truth-seeded**. Neither is labelled "extraction" unless the path is the full robot with perception.

**Skipped by design (listed before any run).** The dock walk and the stance change to z 0.6217 (the crouch change from 0.6719 while the part rests on the shelf); the strokes that bring the part to d1 0.25 m; the torso move from the dock posture to the searched waist; the closed hand against the part (not checked in the planner); perception error; dynamics beyond the trial itself; SONIC balance at these waist postures.

**Launch gate (unchanged from A3(e)).** Two consecutive `free -g` readings of at least 20 GB available; 1-minute load in /proc/loadavg under 28; at most 3 running processes of trimstack.engine, insert_bench, run_pinned or dock_ramp_early (counted with ps). Fresh store from mktemp with no pre-created run folders, one lane. On "Sensor process timed out", keep the folder and rerun once as -r1.

**Verdict rule.** No gate. Development trial only. A result here does not change any gate and does not claim extraction. Results go in a new section with the per-run values, read back from each run's own files.

**Status at this entry.** Launch gate read before writing: 1-minute load 31.76 and 33.13 (limit 28). Nothing started.

### Amendment A4 correction and path check (written after A4 at the time stamp above; before any run; development; no run; gate pending)

A4 was written at 14:45 EST (commit 8bc41cda). Its "time stamp above" referred to a date line that is not in the file; this line records the time.

**Further path check (done before any run).**
- Environment switches for stance, crouch or waist control were searched in the engine, policy, motion, shelf_regrasp and the planner modules of the extract_p23, p3-stance, cradle, pillar, regrasp and reach trees. None sets the stance, crouch or waist of a part3 extraction.
  - `TRIM_FORK_VARIANT` (engine fork): forces a regrasp variant only.
  - `TRIM_SHELF_DIAG`: diagnosis switch, regrasp phase only.
  - `TRIM_CHAR_STAND`: characterisation, stand-still mode, no locomotion.
  - `TRIM_PLACE_WAIST_SEARCH`, `TRIM_PLACE_MEASURED_BASE`: placement (reach tree).
  - `TRIM_CARRY_*`: carry.
- `motion_bench.stance_qpos` takes one of three fixed STANCES on slot S07. Its validation FAILED (extract_p23 §35), so it is not used.
- `stance_probe.py` (extract_p23 §11) is planner-only.
- Conclusion unchanged: no existing path imposes a chosen (dx, dy, yaw), crouch z 0.6217 and waist posture on the part3 extraction. Doing so needs engine or policy code changes. That is the blocker. Nothing was built.

**Lift outcome (replaces the "at least 50 mm" threshold in A4).** Lift is reported as a value against the planned lift, with no threshold. The planned lift is at most WITHDRAW_LIFT_M = 10 mm and is capped by the slot's clearance (lift room 8.7 mm for part3; extract_p23 §7). No pass or fail is set on lift.

**Seeds (replaces 516–518 in A4).** 516 and 519 appear as "seed" values in existing store JSON, and 525 does too, so they are not used. Next, the extract_p23 line used seeds through 515 (its NOTES and handover §45). The check for the replacements was a sweep of the stores' JSON files (383,920 files, 2,885 distinct "seed" values) and a grep of the NOTES for these numbers, with no hit for 517, 518 or 520. Assignment in pick order:
1. (dx 0.05, dy 0.05, yaw 15): seed 517
2. (0, 0, -30): seed 518
3. (0, 0, 30): seed 520
The store-level check is repeated at launch and its output is recorded before the first launch.

**Outcome field logging (not yet verified).** It is not yet verified that the engine's logs carry per-pair contact lists for left-arm bodies or for rack boxes. If they do not, the affected outcome is reported as not scored, not as zero.

**Launch gate readings (this session).** 1-minute load 31.76, 33.13 and 31.39, against the limit under 28. Available memory 35 and 37 GB (`free -g`). The gate fails on load. Nothing was launched.

**Status.** No store created. No run started. No results JSON. Not pushed. Blocked on the path (no stance control for part3 extraction) and, separately, on load.

### Amendment A5: engine path for the A4 trials, build attempt and blocker (written 2026-12-21 14:56 EST; development; no run; no code; gate pending)

**Result.** The path is not built. The blocker is recorded here with the measured gap. Nothing is committed except this note.

**Capability map on dev/insert-reach (HEAD acf15fe7).**
- Rack frame from tags: `start_tag.py` exists (start-check AprilTag path, opt-in).
- Step to an offset stance: `navigation.DestApproach` / `Approach` take the goal from `observe_qpos(root, slot)` only. No (dx, dy, yaw) goal input exists. Adding one is a change to the navigation code, not a re-use, and is untested in sim.
- Crouch: `crouch.crouch_path` exists (dest-dock, opt-in).
- Arm primitives used by the planner (`M._Arm`, `M.dock_qpos`, `M.Unreachable`): present in `motion.py`.
- Planner import: `p3_stance_search.py` imports `trimstack.shelf_regrasp` (PartClearance, PART_CLEAR_M, RACK_REST_M, _box_sdf). That module is absent here, so the planner cannot run in this tree.
- Pulled-part pose estimate: `vision_pulled.py` exists only on dev/p3-stance. It imports only `vision._cad, _inputs, _project, intrinsics`, which exist here. Its prior is the release wrist pose, which A4's skipped strokes never produce.
- Stroke and regrasp stack (`shelf_regrasp.py`, 1363 lines, and `--shelf-regrasp`): absent here. The only extraction path is on extract-p23 and p3-stance.

**Measured gap.** `git merge-base HEAD dev/p3-stance` = 9dd7ebfa. dev/p3-stance has 47 commits not in HEAD. `git diff --stat HEAD dev/p3-stance -- trimstack` = 50 files, +2104 / -8862.

**Plan file.** The A3 summary holds stances, variants and margins only (no waist, crouch or joint values). An export would need the planner to run, which needs the shelf_regrasp import above. The 3 A4 rows are therefore not exported.

**Launch gate.** Read at 2026-12-21 session: 1-minute load 31.47, 35.20 (limit under 28). Available memory 38 and 34 GB. Zero trimstack.engine, insert_bench, run_pinned or dock_ramp_early processes. The load gate fails. No store was created and no run started.

**Baseline (HEAD, trimstack tests only).** 175 tests, 1 failure (test_insert_plan.PartFamilies.test_part1_pieces_unchanged, a pre-existing SHA mismatch), 8 skipped. The validation/december tests were not run.

**Route to unblock (not done).** Bring in `vision_pulled.py` unmodified from dev/p3-stance, with its source commit recorded. Add a goal offset to the navigation approach and a planner export on the pinned tree. Then the A4 stances can be exported and run under a new amendment.

### Amendment A6: reproducibility of the A3 ok rows on the unpinned tree (pre-registration, written 2026-12-21 15:01 EST, before any run on this branch; planner only; development; gate pending)

**Why.** A1-A5 ran through an uncommitted runner that pinned the trimstack tree of dev/p3-stance (c4d253c6 trimstack). This branch (dev/p3-extract, from dev/extract-p23 1728e878) imports `trimstack.shelf_regrasp`, `motion`, `job` and `crouch` from its own tree, and that tree differs from c4d253c6 (trimstack has 12 files changed since c4d253c6, incl. motion.py and shelf_regrasp.py). A6 asks whether the planner outcomes are unchanged on this tree.

**Inputs (identified by SHA-256 prefix, not by path).** Candidates: the window-bank file used by A1-A3, `selected_w1.json` (prefix 40fcce260d7e8b60), with the single candidate part3-wc37-2415 at d1 0.25 m. Settled poses: the S25 settle file used by A1-A3 (prefix 76378f8c18a2bc04), entry `S25/0.250`. Design tree: the default `trimstack.job.ROOT` (scene.json prefix 53c727112e5fa9db). Stance list: the 8 A3 ok rows (prefix 5806b428ecdce6f3 for the list file used to pass them).

**Run.** Planner `p3_stance_search.py`, unpinned (this branch's trimstack), `--slot S25 --z 0.6217 --approach-family cone --only part3-wc37-2415@0.250 --stances <8 stances> --nshards 2`, one shard per process, at most 2 processes. Output JSONL in scratch only (not committed).

**Stances (the 8 A3 ok rows, z 0.6217, straight-2 cm variant as recorded, cone family run as in A3):** (0,0,-30), (0,0,0), (0,0,30), (0.05,0,30), (0.05,0.05,15), (0,0,15), (0.05,0,15), (0.05,0.05,30).

**Reference.** The A3 summary `p3_family_2415_a3_summary.json`: `stance_rows` (ok, failure, tails) and `ok_rows` (variant, sol, margins). The raw A3 JSONL rows for these 8 stances are not in any store this session could find, so the summary is the reference, and the limitation is recorded here before the run.

**Pass rule.** All of the following for each of the 8 stances:
1. ok = true; failure = null; tails = the A3 value; variant and sol equal to the A3 ok row.
2. Logged margins equal to the A3 values: hand_part_open_mm, robot_part_mm, hand_rack_mm, part_rack_resting_mm, part_rack_other_mm, com_foreaft_mm, margin_min_rad. Tolerance 1e-6 m (1e-3 mm) on the mm fields. The planner logs the mm fields rounded to 0.01 mm, so the operative test is equality of the logged values; a difference finer than 0.01 mm cannot be seen in the logs and this is stated, not claimed.
3. The rerun reports no extra ok rows: the 8 stances are the full set of the rerun.

**Outcome of the rule.** Any difference in ok, failure, variant, sol, tails or a logged margin is reported as a difference with the value pair, and it means the unpinned trimstack differs from the pinned tree in a way that affects the planner. No re-pinning and no re-tuning is done to make it pass.

**Status at this entry.** Step 2 unit tests on this branch: 22 tests, all OK (no skips). No A6 run started yet.

### Amendment A6 result (written 2026-12-21 15:04 EST; planner only; development; gate pending)

Run as pre-registered: 8 stances (the A3 ok rows), candidate part3-wc37-2415 at d1 0.25 m, S25, z 0.6217, cone family, 2 shards on the unpinned trimstack of this branch. Rows are in scratch (not committed); the 8 rows were compared with the A3 summary.

- **ok: 8 of 8 identical** (all 8 pass on this tree).
- failure: none in either set. tails (per stance): identical to the A3 stance_rows.
- variant and sol: identical to the A3 ok rows for all 8 (straight 2 cm, first grasp solution).
- Logged margins (hand_part_open_mm, robot_part_mm, hand_rack_mm, part_rack_resting_mm, part_rack_other_mm, com_foreaft_mm, margin_min_rad): identical on all 8 rows at the logged resolution (0.01 mm). Difference count: **0**.
- Resolution limit: the planner logs the mm values rounded to 0.01 mm, so the 1e-6 m tolerance is met only in the sense that the logged values are equal. A finer comparison needs the raw A3 rows, which were not found in any store.
- Per-stance times on this run: 9.9 to 11.8 s.

**Verdict:** no difference on the 8 ok rows. The unpinned trimstack does not change these planner outcomes at logged resolution. The pinned tree differs from this branch's trimstack (12 files), so this is evidence for the rows checked, not proof of identity for the other 171 stances.

### Planner export for the three A4 rows, and scope note for an A4 run on this branch (written 2026-12-21 15:06 EST; planner only; no engine run; development; gate pending)

**Export (new, opt-in).** `p3_stance_search.py --export PATH` (default off; `Checker.keep_paths = False`). When on, each passing tail keeps its joint knots and main() writes a JSON. Command used: the A3 cone family, candidate part3-wc37-2415 at d1 0.25 m, S25, z 0.6217, stances (0.05,0.05,15), (0,0,-30), (0,0,30) (the A4 rows), one process. Output: `p3_export_2415_a4.json` (3 entries). Each entry holds: the stance (dx, dy, yaw, z, extrapolated); the base pose in the world and relative to the source rack origin (translation only, from scene.json); the cone variant (index 0 = straight 2 cm; the A3 ok rows all use it) and grasp solution 0; the approach knots (9, pre-grasp to grasp), the close knot, and the withdraw knots after close (30 for each: 2 lift knots, then the -x run); the joint vectors as named qpos blocks (legs 7:19, waist 19:22, right arm 36:43, right hand 43:50); lift; and the margins. The margins reproduce the A3 values (4.93/18.7, 4.93/15.83, 4.95/39.86 mm).

**What is and is not truth-derived in the export.** The joint knots and the variant come from IK and checks on nominal CAD (`T_part_hand`, `T_part_pregrasp`, the hand open/close vectors) and the rack geometry. The planner also takes a **part pose from the floating-hand bench settle** (the `settled.json` input). That is simulated physics, not CAD and not perception. It is written only under the key `planner_input_not_for_runtime` in each entry, labelled as a planner input. The runtime blocks contain no part pose, no sim state and no truth. A unit test enforces the key set and rejects truth-like key names.

**Tests.** 28 tests pass on this branch (22 from A3 plus 6 export tests: joint blocks, entry shapes and values, no-truth schema with finish_export, default off, strict JSON, None margin).

**Scope note: what an A4 run on this branch needs (no code written here).**
1. *Navigation goal offset.* Needed: a (dx, dy, yaw) goal into the approach. Present: `navigation.DestApproach` sets `self.goal = observe_qpos(root, slot)` (navigation.py:209) and has no offset input. Gap: a goal override in navigation, tested in sim. Effort: about 2 to 3 days including a sim check.
2. *Crouch to z 0.6217.* Present: `crouch.crouch_legs`, `crouch.crouch_path` (opt-in, dest-dock). Gap: wiring the stance height at the chosen offset with the part resting on the shelf. Effort: about 1 to 2 days.
3. *Cone sequence.* Planner only (`p3_stance_search` family variants and knots). The engine has no cone playback: `approach_align._plan` is a straight-line planner. Gap: a joint-space playback of the 9 approach knots, the close, and the withdraw knots through the arm controller, with the waist and legs held as the export gives them. Effort: about 3 to 5 days, and it depends on the balance of SONIC at these waist postures (not checked anywhere).
4. *Part start pose and vision_pulled.* Present: `vision_pulled.estimate_pulled` (perception, with a prior) and `fit_front_end`, `end_in_view`. Gap: its prior is the release wrist pose, which the A4 stances do not produce, because the strokes that bring the part to d1 0.25 m are skipped. Effort: large and unsolved.
5. *Strokes to d1 0.25 m at S25: unsolved.* The engine's shelf-regrasp constants (`shelf_regrasp.STROKES = (0.20, 0.30)`, from the S07 search) were not verified for S25, and the A4 path check records the first stroke as delivering 0.085 m at the dock (quoted from the extract_p23 notes; not re-verified in this session). Nothing on this branch delivers the part to d1 0.25 m at S25.

**Conclusion.** A4 is not an extraction. It is a development trial of the planned pose on the floating bench or in the engine, with the strokes skipped, the crouch and cone not wired, and the part pose taken from the bench settle. Estimated effort (my estimate, not measured) to run A4 in the engine on this branch: about 1.5 to 2.5 weeks, with the stroke problem as the unknown that can block the whole plan.

### Export review and fixes (written 2026-12-21 15:12 EST; planner only; development; gate pending)

Two reviewer passes on the export (opus reviewer, read-only). Fixed: `--export` on the straight family crashed (now refused unless `--approach-family cone`); `--export` refused with `--nshards` other than 1 and with a non-empty `--out` (guards run right after parse_args); the rack lookup runs only with `--export`; the candidate and `planner_input_not_for_runtime` keys are added by `finish_export` and tested; the status text now states the limit below; a test was renamed to what it checks.

**Limit found in review, not fixed in code.** The knots, lift, withdraw length and margins are solved against the bench-settle part pose (`planner_input_not_for_runtime`), so the export is a planned reference, not a runtime command. A runtime use must re-solve from a perceived part pose, using the exported part-relative targets as the basis for that re-solve. Exporting those targets (T_part_hand, T_part_pregrasp, the variant and lift recipe) is the next step and is not done here. The earlier sentence that the knots come from nominal CAD alone was incomplete and is corrected by the status text in the JSON.

**Verdict.** 28 tests pass after the fixes. The A6 result above stands. The export file is regenerated under the final code.
