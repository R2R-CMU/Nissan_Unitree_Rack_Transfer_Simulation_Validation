# Generated grasp entries in the full pipeline (2026-12-09)
How a grasp entry generated from a part mesh (../generator) is plugged into the pipeline and validated:
- `genlib-ha.patch`: settings key `library_override` (family -> entry {pick_offset, wrist (part frame), hand_shut,
  finger_gain}); an override is aimed by the pose rule (pick = observed origin + R @ pick_offset, wrist = R @ wrist)
  and keeps the family's release/placement behaviour. Hatch overrides are rejected (hatch-only paths still use the
  hand-made flange constants). Base: onboard-frozen-stock-meshpart-gy. Replay gate delta 0.0.
- `genlib-multi-hf.patch` (on top of genlib-ha): ordered multi-entry library, per-cell `cells`, blocked-walk-in
  fallback to the next entry / the shipped entry.
- `lanes/`: interleaved lane scripts (generated vs shipped on the same seeds) and RESULT.md (all numbers).
- `diag/inhand_track.py`: part pose in the grasp frame over a recorded run (where a hold slips / drops).
- `make_forks.py`, `screen_forks.json`: the screened entries.
Main findings: the CPU rig is not a valid ranker (../generator/README.md, v5); pipeline screening (6 candidates x 3
seeds per family) found working generated entries for the back door (23/30 vs shipped 24/31 over 3 sources) and the
pillar (p13: 10/12 and 8/10 at sources 8 and 14, vs shipped 10/13 and 7/10), but p13 cannot be executed at source 5
(walk-in blocked) -> per-cell feasibility (generator/feasibility, in progress) + the multi-entry fallback.
