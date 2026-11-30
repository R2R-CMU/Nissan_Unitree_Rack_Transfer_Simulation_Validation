# Mechanism checks on hatch and back-door placement (scorer-side diagnostics)

Written 2026-11-30 00:50 EST. These scripts read saved plant trajectories and, where noted, replay the controller on
CPU to compare what it believed with the truth. Nothing here is fed to the controller. Runs traced are from the
`nov29-stacked-holdout` candidate arm and from development pilots, so those holdout seeds are now design seeds for any
follow-up protocol: 4260328925 (S04), 147205788 (S07), 2375302795 (S09), 3776221551 (S06), 1870680879 (S03),
102410689 (S01), 2377845990 (S10), 924958522 (S12), 459324714 (S13), 2647096605 (S15).

## In-hand perception is not the problem
`inhand.py`: the controller's camera measurement of the part in the hand matched truth to 0.1-0.3 mm and under 1 deg
(back door S04, hatch S09). Rendering is idealized, so this says nothing about a real camera.

## Back door: the part pivots inside the two-finger pinch
`slip.py`, two holdout runs at finger gain 1.0: 12-13 deg of rotation in the hand during the carry, then 35-45 deg by
the end of insertion, in free air before rack contact. The controller propagates its last camera measurement by
encoders and reports 5-10 deg. Finger PD torque at gain 1.0 was 0.1-0.3 N·m against 1.4 N·m limits (not saturated).
At gain 2.2 (`stock-doorgrip-ca`, 4 pilots) torques rose to 0.3-1.4 N·m with thumb_1 clamped at its limit for the whole
carry; pivot at the end of lowering was 9 deg in the seated S07 run and 35 deg in the unseated S10 run. Mixed: the
stiffer pinch is not yet shown to control the pivot.

## Hatch: released above the open hand, not into the receiver
`release.py`, two seated pilots and two failed holdout runs: the fingers open fully in all four (encoders reach the
open command). In the failed runs the part is not on any rack surface after opening; it rests on the open middle
finger and rides out on the hand during withdrawal. In the seated runs it drops onto the shelf and receiver as the
fingers open. `place2.py`: in the failed runs the part touches one receiver wall from the end of insertion and the
lowering move leaves the hand 35-60 mm above its command. `atterr.py` (S09): the controller's pelvis pitch estimate is
within 1 deg through insertion, then 3-3.5 deg off during lowering as the true pelvis pitches back 2.5 deg, about 27 mm
of hand height at this reach; base position error stays under 16 mm. The hatch also needs the part to pass between
receiver walls that are taller (about 105 mm) than the 80 mm entry lift. An encoder-based hand trim
(`stock-handtrim-cb`) went 0 of 4 on hatch pilots and is dropped.

## Not established
Whether a receiver-aware approach (higher entry, then lower until supported), a wider receiver, or a different grasp
fixes the hatch; whether more pinch stiffness or a different grasp point fixes the back-door pivot.
