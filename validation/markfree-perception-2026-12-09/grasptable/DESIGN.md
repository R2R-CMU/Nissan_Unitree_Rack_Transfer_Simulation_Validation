# New part from STL -> pipeline: design (draft 2026-12-09)

Goal (user): reliability > speed > generalizability. A new Nissan part (STL, within reach/payload) should get a
robust grasp library and run in the existing pipeline quickly. Constraints (user, 12-09): parts lie loose in a
pigeonhole, seated with modest pose variation; NO marks on parts; mesh-based pose estimation (FoundationPose
suggested; its licence is research/evaluation only).

## Where we are
- `stock-grasptable-gv`: every per-family constant of the onboard controller lives in `part_library.py`; unknown
  families raise. Exact sensor replay of 3 recorded gh orders: command delta 0.0 (behaviour-neutral). Review running.
- Measured current (marker) perception error, robot-relative: median 1.7 mm, p90 5.7, max 12.4; 0.4/2.3/3.6 deg
  (8 orders, 119 observations, exact replay). A mark-free estimator must come close to this.
- Pose benchmark ready (`posebench/`): shape-only meshes of the 3 families, re-rendered head+wrist RGB-D with marks
  hidden, depth-only masks (IoU 0.96 vs truth; noise-free depth).
- Grasp study (`validation/grasp-library-trim-2026-12-09`): GraspGen-X proposes 3-5x better than a uniform sampler;
  library must be built for the support the part sits in; <10 mm pose error; closing posture per entry.
- A CPU hand-only rig does NOT reproduce the pipeline's MJWarp contact outcome (replay diverges at lift even with the
  whole robot kinematic) -> it can only prefilter; entries are validated by single-part lane runs in the pipeline.

## Library entry = what the controller can execute
grasp type (`block_pinch` | `flange`=general pose grasp), pick_offset (part frame), wrist R (part frame), closed
finger posture, finger gain, destination offset, placement attitude, top-row entry lift. Approach is fixed along the
pocket axis from the aisle (reach_pre -215 mm, +48 mm up), no preshape -> generate candidates inside that corridor.
Grasp-type behaviours that stay with `flange`: staged finger-then-thumb closure, still release, flange re-aim.
Hatch-only extras keyed by name (fixtures, top-row source pinch, gaze, thumb recess, score offset) are optional
add-ons a new part simply does not get.

## Missing pieces, in order
1. Mesh parts in the simulated cell: `make_workpiece` builds boxes only (and `saddle_height` /
   `seated_origin_height` parse box sizes). Add a mesh path: convex pieces (colliders.py) + visual mesh, part frame
   and mass/inertia from the STL; pocket heights from the mesh's resting pose instead of box parsing.
2. Mark-free perception: mesh-based 6-DoF estimate (FoundationPose candidate; awaiting the user's OK to download) on
   head/wrist RGB-D with a depth mask from the known empty pigeonhole; benchmark first against the 1.7 / 5.7 mm bar,
   then a perception module behind the same `_observe_source` interface, replay-tested.
3. Generator: mesh -> candidates (GraspGen-X + own sampler) -> filter to the approach corridor and arm reach per row
   -> CPU prefilter -> library entries -> validation by lane runs (single-part orders, both seated pose extremes).
   First targets: regenerate entries for the hatch and back door (they fail most) and compare with the hand-tuned
   ones on the same lane seeds; only then the trim.
4. Placement attitude as a rotation matrix in the entry (today: roll + optional rz(-pi/2)).

## Review of the refactor (2026-12-09): fixed, and what is still hard-coded
Fixed after review: `part_library.py` added to the audit fingerprints (and onboard_isolation's hash list);
`placement_rotation` keeps the old default for non-library families (CompactJob/scorer); the evidence dict order kept;
library arrays read-only. Re-gate by exact replay after these fixes: see replay_gate.log ("v2").
Note: the post-run scorer takes the placement attitude from the same table as the controller, so a wrong entry would
not be caught by the score; a new part's score attitude should come from its drawing/STL independently.
Still keyed by family name (hatch extras unless noted): onboard_recovery thumb-opposition offset and hatch centring;
onboard_top_empty (top-row hatch check, repeats dest offset); onboard_hatch_source (top-row source pinch, boss offset,
FLANGE_WRIST); onboard_hatch_withdrawal; onboard_gaze; onboard_score (+.036); onboard_fixture and
onboard_top_receiver (hatch inserts); onboard_control thumb recess; compact_cell guide height; physics_flange
FlangeServo; onboard_labels; nissan_parts dimensions and `molded_shell` (any unknown key silently gets the back-door
shape: must raise once mesh parts exist).
