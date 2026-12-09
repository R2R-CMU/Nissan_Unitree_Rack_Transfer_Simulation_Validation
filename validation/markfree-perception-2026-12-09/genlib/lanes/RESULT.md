# Generated grasp entries in the full pipeline (interleaved lanes, 2026-12-09)
Forks: control `onboard-frozen-stock-genlib-ha` (shipped library; replay gate delta 0.0 on 1373938591 and 4091639023)
vs `genlib-pil1-hb` / `genlib-bd1-hc` (settings `library_override` = generator/out/top_entries.json [0], snapshot in
../top_entries.snapshot.json). Same seeds 601-610, interleaved ctl/gen, single transfers, head-wrist-rgbd.

| family (source) | control accepted | generated accepted | generated drops |
|---|---|---|---|
| pillar (8) | 9/10 | **0/10** | 8 |
| back door (7) | 9/10 | 8/10 | 0 |

Pillar diagnosis (../diag/inhand_track.py, part pose in the grasp_center frame vs the close-end hold): the generated
hold drifts 10-26 mm / 15-27 deg by the end of carry and the part falls out during the in-hand turn (orient_payload)
before any failure handling, or during insert; survivors drift 36-42 mm in insert and land ~55 mm off. Control holds
within ~5-20 mm through insert. The generator's extract-only rig had passed this entry 27/27: extract-only evaluation
does not predict grip security. Back door: no significant difference at n=10.
Next: rig extended through carry + turn + insert, gated against these lanes (generator/README.md).

## Update: back door across sources, override-path control, pipeline screening (2026-12-09 later)
- back_door[0] (generated) across three sources, seeds 601-620: src7 8/10, src4 7/10, src13 8/10 = 23/30, 0 drops;
  shipped control on the same seeds 24/31 (10/11, 7/10, 7/10). Equivalent at this n.
- Override-path control (genlib-bdhm-hd = the hand-made back-door grasp fed through library_override, i.e. aimed by
  the full measured rotation): 7/10 vs shipped 8/10 on seeds 611-620. The override path does not degrade results.
- The CPU rig is not a valid ranker (generator/README v5: CPU replay of the pipeline's own commands reproduces the
  held/drop outcome in about half the runs; rig grasps land 28-38 mm from the pipeline's). Screening is done in the
  pipeline: 6 stage-B survivors per family, chosen for spread over posture and pick offset (not rig score), 3 seeds
  (621-623), forks genlib-<p|b><rank>-scr (../screen_forks.json; pinch thumb_1 clamped to the -1.047 limit).

| entry | posture | pick offset (part frame, mm) | screen | 10+ seeds |
|---|---|---|---|---|
| p1 | flange_wrap | 9,-20,41 | 0/3 (3 drops) | |
| p3 | block_wrap | 8,14,23 | 1/3 | |
| p4 | pinch | 2,-12,21 | 1/3 | |
| p12 | block_wrap | 3,15,38 | 0/3 | |
| **p13** | pinch | -2,8,29 | 3/3 | **src8 10/12, 0 drops (control 10/13 same seeds); median cycle 36 s vs ~40 s** |
| p15 | block_wrap | 14,14,11 | 2/3 | src8 7/12 |
| b2 | pinch | -1,16,19 | 0/3 (insert not completed) | |
| b3 | block_wrap | 19,9,24 | 1/3 (2 timeouts, no lift) | |
| b9 | pinch | 2,-5,34 | 0/3 | |
| b12 | block_wrap | 12,14,34 | 1/3 | |
| b13 | flange_wrap | 9,-4,29 | 0/3 | |
| b14 | pinch | -1,-2,2 | 0/3 (2 drops) | |

Failure modes seen: drop during the in-hand turn, insert not completed (held pose does not fit the destination),
no lift (reach), camera-unverified placement. A pick->CoM-distance rule was considered and rejected (p13 grips 64 mm
from the CoM and works). Conclusion so far: the generator + corridor filter supplies candidates; a short pipeline
screen (~6 candidates x 3 seeds, ~20 min on one GPU lease) finds a working entry for both block-type parts.
- p13 across sources: src14 8/10, 0 drops (control 7/10, 1 drop, same seeds 641-650); src5 0/4: every run stalled
  in 'enter' (the body walk-in never reaches travel > .175 m) until the 120 s timeout, part untouched (control 3/5 on
  the same seeds). Stopped after 4. Entries need a per-cell feasibility check (generator/feasibility.py, in progress)
  and the pipeline a multi-entry library with per-cell selection.

## Multi-entry grasp library with per-cell selection and a blocked-walk-in fallback (fork genlib-multi-hf)
`library_override` takes per family an ordered list of entries, each with optional `cells` (1-based source slots
where it is known feasible). The policy uses the feasible entries in order, the shipped entry always last. If the
body walk-in ('enter') has not reached the grasp after 15 s (shipped entries: <= 4.6 s in 194 lanes), it backs out
from where the hand and body are and walks in with the next entry. Reviewed (Opus; two findings fixed: backout
started from the grasp point, finger gain not reapplied on switch). Replay gate with no override: delta 0.0 on
1373938591 and 4091639023 (../replay_gate_multi2.log). The order's 120 s budget is not reset by a fallback.
Fallback test (genlib-multifb-hg: pillar [p13] without cells, so it stalls at source 5): seeds 641-644 every run
stalled, backed out at 15 s and re-entered with the shipped grasp: 3/4 placed, identical outcomes to the shipped
control on the same seeds (3/4), at a cost of ~21 s per order (cycle 56-68 s).
