# Can the original-height rack work without its two internal guides?

None of the three physical transfers finished with or without the guides. The hatch briefly touched the bare shelf and then tipped out. These trials establish how the current robot handles three starts. They do not establish whether a different release motion or support could work at the same shelf height.

Each pair started from the source with the same robot pose, 15 part poses, work order and head RGB-D controller. We removed the two angled strips only in the requested destination. After removing those two elements from the original scene, its complete XML matched the test scene, including the 1,181 mm shelf top, floor, back, dividers and all other supports. The installed workpieces and their grasp features are simulated proxies.

| Full work order | Original receiving pocket | Same pocket without guide strips |
| --- | --- | --- |
| Upper hatch S03 → D03 | Touched the guides, then the shelf, and fell. The robot stopped on excessive tilt at 43.98 s. | Touched the shelf at 34.26 s. Finger contact ended at 34.30 s, before commanded opening at 34.50 s. Hit the floor at 34.88 s. The robot requested help at 41.46 s. |
| B-pillar S02 → D02 | Reached insertion. Lost localization at 66.15 s. No scored drop. | Entered the insertion phase 383 mm short and 172 mm off to the side. Never touched the rack, dropped the part at 44.38 s, then stopped on excessive tilt at 86.90 s. |
| Back-door trim S04 → D05 | Reached the insertion phase and dropped the part. Lost localization at 51.95 s. | Retried the source grasp. The head camera could not verify the lift at 28.82 s, so the robot stopped before reaching D05. |

Each fixture had 0/3 unaided placements, 3/3 interventions and 2/3 drops. Only the hatch made contact with the bare receiver. The B-pillar and back-door runs provide no evidence about how their seats would support a released part. There is no pair of successful cycles to compare for speed.

[Watch the D03 right hand before the part slips](http://100.122.29.80:8770/history?run=stock-no-rails-av-64420181-head-rgbd-s03&camera=grip&time=33.5) · [View the receiver and hand side by side](d03-release.jpg) · [Matched scores and scene checks](pairs.json) · [Source-camera replay and physical contact times](sensor-and-contact-checks.json) · [Browser playback checks](playback.json).
