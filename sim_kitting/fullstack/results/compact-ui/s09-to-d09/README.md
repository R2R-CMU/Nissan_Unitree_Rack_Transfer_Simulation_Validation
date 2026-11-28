# Upper hatch finisher from S09 to D09

The G1 picked the upper hatch finisher with the right Dex3, walked 1.94 m while loaded and placed it into the matching assembly pocket. The free part settled 23.4 mm from its target with 11.6° orientation error and 1.2° tilt from vertical. The hand was clear after release. The part cleared both apertures and the left hand never contacted any stock.

The run took 36.74 simulated seconds. The 250 Hz MuJoCo Warp 4.0.1 solver ran on an RTX 5090 with all 15 loose workpieces present. The walking controller recorded 12 loaded foot landings per foot and 137 SONIC tracker calls, with Unitree control in the docking zones. The docking camera obtained 238 AprilTag fixes in 239 frames.

The receiving pocket uses a removable molded nose cradle. Wrist-guided seating uses simulated range readings. The four colored dots on the workpiece, part geometry, mass and fixture are prototype assumptions. This run establishes one successful transfer of one hatch, seed 0.

[Raw run](summary.json) · [Independent final-pose check](verified-poses.json) · [Transfer trajectory](trajectory.npz)

The [seven camera views](film-views.json) show the complete 36.74-second physics run at 25 fps. The [Blender EEVEE still](cover.jpg) shows the right hand at 18.5 seconds. In the [camera check](hatch-proof.jpg), the visible hatch silhouette matches an independent MuJoCo render with 98.4–99.4% overlap across six poses. The docking and head camera recordings were regenerated from the original scene and saved poses.
