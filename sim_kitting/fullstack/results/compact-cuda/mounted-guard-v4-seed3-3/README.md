# Mounted camera validation on the RTX 5090

The G1 used its modeled torso and right-wrist cameras for manipulation. Both produced 640×360 RGB and depth images. Four colored dots on each workpiece provide a measurable grasp feature. A visible wrist housing and its mounting bracket add mass and collision geometry. A separate fixed camera on the G1 uses printed AprilTags for navigation.

In one continuous three-part queue, the B-pillar reached D08 with 14 mm position error and 2.4° angular error. The right hand then picked and carried the upper hatch. When the camera could no longer verify a seated pose, the program requested an operator and withheld the opening command. Independent scoring found the hatch 77 mm from the target and rotated 70.6°. The back-door order remained queued. Across this run the two manipulation cameras returned 15 torso and 85 wrist fixes.

This is the full simulated image-and-contact test. The B-pillar and hatch mechanism development runs elsewhere also include a simulated range-query implementation, identified in their individual results.

[Raw 1/3 result](summary.json) · [Independent orientation and support checks](verified-poses.json) · [Full uncut trajectory](trajectory.npz)
