# Mark-free perception, placement-failure readout and part-library refactor (2026-12-09)
Work toward the goal "a new Nissan part (STL) -> grasp library -> plugs into the pipeline", under the user's rule
that real parts carry NO marks (current sim perception uses coloured marks on parts). Simulation only; nothing here
was run on a robot. Code and results only: FoundationPose itself (NVIDIA Source Code License, research/evaluation
only), its weights and any credentials are NOT in this folder.

| folder | what | headline |
|---|---|---|
| poseerr/ | every camera part-pose call of the adopted controller, exact sensor replay of 8 orders (VIEWS.md) | estimates good when the marks are seen (1-2 mm); per-call located rates are not per-frame (see correction) |
| placefail/ | where placements fail (PLACEFAIL.md) | 107 of 120 "placement unverified" stops were truly misplaced: the loss is physical placement, not the camera; hatch/back-door mechanisms were already studied 12-04 (dec04-hatch-withdraw) |
| posebench/ | mark-hidden re-renders (source pocket, in hand, placed), masks without simulator segmentation, mesh ICP baselines (RESULTS.md) | ICP: source 3.9 mm median, unreliable tails |
| foundationpose/ | runner, install notes, raw results | source pocket 1.2 mm median, 100% < 10 mm after a mask-size gate, with IDEAL depth and camera pose; in hand / placed 76-94% < 10 mm with an (emulated) prior; realistic-noise rerun pending |
| grasptable/ | stock-grasptable-gv: every per-family constant in one table, behaviour-neutral (exact replay delta 0.0 on 5 orders) | design for STL -> library (DESIGN.md) |
Caveats are in each file. Not established: that mark-free perception matches the marks under real noise and calibration error.

## Added later on 12-09
| folder | what | headline |
|---|---|---|
| posebench/REAL_RESULTS.md | FoundationPose with depth noise and a misregistered empty reference | source pocket 98-99% within 10 mm (robot-relative) with rack-referenced camera registration (2 mm); fails with dead-reckoned registration (10 mm); in hand 61-78%, placed 52-68% |
| meshspike/ | can the pipeline's MJWarp physics run a convex-decomposed mesh part? | yes: the trim (8-32 CoACD hulls) settles cleanly, ~20% step-rate cost; full-size trim (462 mm) does not fit the sim's 367 mm source pocket |
| meshpart/ | stock-meshpart-gy: mesh workpieces in the cell (option mesh_part_override, default off) | gates pass (option off: scene identical, replay delta 0.0; exact pillar mesh copy: same mass/COM/rest pose); 12 pipeline lanes with the copy ran end to end, in-hand pose matches the box pillar |
| generator/ | corridor-constrained grasp generator (CPU hand rig) | corridor filter works; robustness ranking NOT trusted: the rig scores the working hand-made grasps 0 (plant ~14/15); CPU-vs-MJWarp mismatch under test |
