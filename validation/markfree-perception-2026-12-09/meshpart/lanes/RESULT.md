# Exact mesh copy of the pillar in the pipeline (stock-meshpillar-gz, s11 lanes, seeds 401-412) - 2026-12-09
Dev scaffolding: the copy keeps the pillar's marks (current perception needs them). Not a mark-free result.
- All 12 single transfers ran end to end in the pipeline's MJWarp physics; no load, contact or stepping error.
- Placed 8 of 12 (load_observation_missing 3, placement_unverified_by_camera 1). Box pillar on the same source,
  all 44 adopted-controller lanes: 12 placed (load_observation_missing 26). The difference is NOT interpreted:
  runs are not reproducible tick-for-tick (mesh v box contact computation), the box lanes were run at other times,
  and the dominant box failure is the in-hand camera check, which could also differ through rendering (the mesh
  visual replaces the box solids) rather than physics. Needs an interleaved test before any claim.
- In-hand pose at the end of lift (grasp-site frame, inhand.txt): mesh and box agree within a few mm and degrees on
  the same seeds (e.g. x -36..-38 mm both; yaw -4..-16 deg both): the mesh copy grips like the box part.
Conclusion: the mesh path runs in the pipeline and the copy behaves like the box pillar in the hand.
