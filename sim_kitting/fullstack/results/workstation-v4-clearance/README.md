# B-pillar withdrawal at S08 → D08

The original hand started pulling out while the fingers opened. On seed 1 the B-pillar initially stood only 2.4° from vertical in the correct cradle. The middle and index fingers caught it again during withdrawal and pushed it into the pocket below. The revised motion opens the hand in place, moves it 32 mm sideways and 37 mm upward to clear the flange, then draws it back. All robot and part movement comes from joint torques, contacts and gravity.

Both cohorts used one 15-part compact workcell and the same six seeds on the operator workstation. The RTX 5090 ran MuJoCo Warp 4.0.1 at 250 Hz, with SONIC in the aisle and Unitree control at the rack. One trial was run per profile and seed. GPU contact dynamics vary between fresh runs, so a paired seed does not guarantee identical motion leading up to release.

| Seed | Original | Revised | Revised position error | Revised angular error | Revised cycle |
|---:|---|---|---:|---:|---:|
| 0 | Placed | Placed | 11.9 mm | 1.9° | 36.90 s |
| 1 | Fell to D13 | Placed | 2.1 mm | 2.7° | 35.68 s |
| 2 | Dropped to floor | Placed | 5.8 mm | 18.2° | 37.94 s |
| 3 | 21.1° angular error | Placed | 11.2 mm | 18.7° | 35.00 s |
| 4 | Placed | Placed | 12.1 mm | 2.8° | 36.20 s |
| 5 | Placed with an aperture clearance failure | In D08 at 61.2°, rejected | 31.4 mm | 61.2° | 35.12 s |

The original motion placed three of six correctly, with two also meeting the aperture clearance rule. The revised motion placed five of six, all five meeting that rule. All six revised parts ended supported in D08. Each recorded final pose was checked independently for physical support, hand separation and angle. The per-step contact audit found zero left-hand contact and zero floor contact with the revised motion. Two passing seeds had less than 2° margin to the 20° final-orientation threshold.

[Revised raw results](cohort.json) · [Original raw results](../workstation-v4-s08/cohort.json) · [Frozen trial program](profile/r2r-clear-v4.py) · [Withdrawal motion](profile/release_clearance.py)

The current experiment runner provides the same motion through `--pillar-clearance`. The receiving geometry, apertures, contact material and part mass are proxies awaiting Nissan measurements. These six trials establish the behavior for this one B-pillar slot pair.
