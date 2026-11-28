# Top-rack placement on the RTX 5090

**The original top row has no demonstrated autonomous success in the matched head-camera comparison below.** The operator run and camera-only experiments use different controllers. Each result below identifies its controller and starting point.

## The B-pillar drop a teammate saw

[Operator recording, right hand at the pocket](http://100.122.29.80:8770/api/whole-body/video/303cba33da6f414a8476417ba30c8396/grip#t=31.9) · [Complete run and all views](http://100.122.29.80:8770/history?run=303cba33da6f414a8476417ba30c8396)

The order was S02 → D03 with the original B-pillar saddles. At 32.259 simulated seconds, the hand and part together projected 225.4 mm across a 219 mm opening. The part alone projected 190.2 mm. The part was 42.7° from its target orientation. The first left-divider contact occurred at 32.319 s, and the part also hit the opposite divider at 33.579 s. Both saddles briefly touched the part. The last saddle lost contact at 38.581 s. The part hit the floor at 39.141 s. All dimensions here are from the simulated rack.

At 31.998 s, before the first divider contact, the simulated wrist camera and joint encoders estimated 33.1° of misalignment. The independent physics measurement at that same instant was 33.7°. The part label was hidden in several nearby frames. This explains why relying on a single observation or taking a wrist pose as evidence of a seated part can fail. [Camera measurements](../upper-b-pillar-s02-d03/original/r2r-upper-original-optics.json) · [Geometric measurements](../upper-b-pillar-s02-d03/original/envelope.json) · [Contact times](../upper-b-pillar-s02-d03/original/contacts.json)

## Full transfers from the source rack

At the recorded station snapshot, 132 scored source-to-destination attempts with onboard sensing requested a top-row pocket. One part seated physically and required confirmation. None completed unaided. The 132 include repeated development starts across controller versions. They document the team's test history rather than estimate a single controller's success probability. [Run-by-run count](station-totals.json)

| Controller and test | Requests | Unaided placements | Drops | What happened |
|---|---:|---:|---:|---|
| Original receiver comparison, D01–D05 | 10 | 0 | 7 | Three reached insertion. One commanded release. |
| Ten new D02/D03 orders across four candidate configurations | 10 | 0 | 4 | All required help. Eight stopped when the camera could no longer confirm the load, one lost sight of the source part, and one stopped at the tilt limit. |
| D02 with a new wrist-camera placement check | 1 | 0 | 0 | During insertion the G1 stepped back while five rack markers were still visible. The robot stopped at 52.207 s without releasing. |

The first row pairs the same five starts across head RGB and head RGB-D. Some starts are also repeated across candidate controllers. These rows should be read individually. The ten orders used an RTX 5090 for physics and simulated camera images. The control software ran on the workstation CPU. These orders used zero new human-video or teleoperation training episodes. A cycle time requires an unaided completed transfer. [Matched tests](matched-rows.json) · [Ten full orders with KPIs and recordings](../onboard-top-pockets/checkpoints/ten-full-orders.json) · [D02 at the start of its retreat](http://100.122.29.80:8770/onboard?trial=wrist-paired-ab-4187464910-head-wrist-rgbd-s02&camera=policy-head&time=44.7)

## What changed at the receiving pocket

In a separate D02 test we restarted the same physical simulation just before insertion with the B-pillar held. Moving the feet and turning the torso cut the closest sampled distance to the target from 188 mm to 101 mm. Both controllers still held the part after 30 s. A joint arm-and-waist controller got within 43 mm, but the part rotated out of the grip before the hand opened and hit the floor. The camera correctly withheld confirmation. [Original docking](warp-dock-baseline.json) · [Revised docking](warp-dock-candidate.json) · [Arm and waist](warp-loaded-reach.json)

Adding a release check that required a fresh head-camera part pose stopped the D02 hand from opening in another test from the same starting point. The head camera never got a usable view of the held part during insertion. The part slipped while the commanded grip was closed. [Head-camera branch](warp-part-servo.json)

On the exact S02 → D03 B-pillar route, a closer stance seated the part in 39.60 s in one full native MuJoCo development run. The right index finger pushed on the adjacent divider with a peak force of 170.3 N. The knee and shoulder also hit the rack. The same start on the RTX 5090 Warp backend lost the grasp and dropped the part at 30.865 s, before seating. Two additional native starts also lost the grasp. This simulator-assisted run counts as a contact failure for the demonstration. [Matched baseline](../upper-b-pillar-s02-d03/native/3-baseline/summary.json) · [Closer stance](../upper-b-pillar-s02-d03/native/3-dock/summary.json) · [Same setup in Warp](../upper-b-pillar-s02-d03/warp-pairs/3-dock/summary.json) · [Full recording, both views](http://100.122.29.80:8770/media/top-b-pillar-development.mp4)

On a D02 placement that was already physically correct, a wrist-camera check verified the part after withdrawal. On D03, a separate experiment shortened the guides and added thumb clearance for the hatch. That change produced a correctly seated hatch from a saved approach. Neither experiment establishes rack-to-rack reliability on the original fixture. [D02 camera checks](../onboard-top-pockets/wrist-paired/) · [D03 modified fixture and independent score](../onboard-top-pockets/checkpoints/notched-receiver-score.json)


With the modified D03 hatch receiver, two Warp runs starting at the same saved pre-insertion state completed insertion, release, withdrawal and camera confirmation. The independent scorer measured 16.62 mm / 12.56° and 9.33 mm / 12.82° error. In both runs the part rested in the assigned pocket without the hand. Both fresh orders using the same candidate stopped at the source. [First scored placement](../onboard-top-pockets/checkpoints/integrated-placement-1.json) · [Repeat](../onboard-top-pockets/checkpoints/integrated-placement-2.json) · [Placement recording](http://100.122.29.80:8770/media/top-hatch-placement.mp4)

Open **Results → Top rack · same test setup** to compare D01–D05 within one version of the robot controller and rack. **Compare sensors** matches the same starting poses across camera configurations. **Inspect parts** shows each route and outcome. [Open top-rack results on the team station](http://100.122.29.80:8770/onboard?scope=top&trial=receiver-l-4187464910-head-rgb-s02)
