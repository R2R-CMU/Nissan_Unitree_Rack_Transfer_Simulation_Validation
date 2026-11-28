# Upper-hatch fixture test

The upper hatch can reach D09 and still tip as the fingers open. In the [successful nose-cradle transfer](../../compact-ui/s09-to-d09/verified-poses.json), its final tilt from vertical was 1.2°. In [another seed-0 run with the same nominal order and fixture](baseline-tipped/verified-poses.json), the hatch also occupied D09 with both hands clear. Its final tilt was 70.3° and it failed the 15° limit.

Near release in the tipped run, the grasp flange retreated to a depth of about 354 mm. The two front supports began at 367 mm and the curved tip retreated past the rear cradle. In the first half-second after opening, the part rotated rapidly and rebounded. Peak angular velocity across lowering and early opening, estimated between consecutive recorded poses, reached 1,499°/s in the tipped run and 367°/s in the upright run. The model uses rigid prototype parts with compliant contact. The brief rebound warrants scrutiny before using simulated impact speed as a physical prediction.

## Alternative fixture

A forward flange support projected into the G1 hand's swept volume by as much as 44 mm. We tested a separate 68 × 12 × 8 mm padded ledge alongside the curved web of the hatch. Two tabs fasten it to the outer pocket wall, leaving the normal front entry free. The original cradle stays in place. This uses the narrow support and guidance seen in industrial sequencing pockets as a design reference. The simulated insert has rigid geometry and ordinary contact, gravity and friction.

Across the entire 50 Hz pose histories, the proposed shelf cleared both hands, wrists and elbows by at least 40.6 mm on the accepted reference and 34.0 mm on the tipped reference. In the separate guide-equipped, full-robot single-order trial, the nearest gap was 36.7 mm. No guide-to-part contact appeared in the sampled native collision reconstruction of that trial. A sampled sweep cannot establish continuous clearance or resolve every 250 Hz contact. [Clearance measurements](clearance.json) · [Fixture geometry](fixture.py)

## Whole-robot trials

Both orders use a Unitree G1 with fifteen loose workpieces in two racks, MuJoCo Warp 4.0.1 on an RTX 5090, SONIC for the aisle and Unitree docking. Each order starts once. The workcell, gait state and stock persist across every transfer within that order. The same part-position, orientation, support and hand-separation gates apply to the baseline and the candidate.

The standalone guide-equipped run carried the hatch 1.94 m. The part fell as the hand opened at the rack. The order ended at 32.72 simulated seconds with 0 of 1 placed. [Physics result](single-seed0/summary.json) · [Independent pose check](single-seed0/verified-poses.json) · [Guide-contact check](single-seed0/guide-contact-check.json)


The mixed B-pillar, hatch and back-door order ended after 113.464 simulated seconds. The B-pillar and hatch stayed upright in their assigned pockets through the final state. The back-door finisher dropped at the supplier rack after one automated retry. That piece had never reached the carry phase. The successful hatch contacted the guide in the sampled pose reconstruction for roughly 60 ms. The right hand cleared the ledge by at least 45.8 mm during that placement. The standalone failure and the small number of runs preclude attributing a reliability improvement to this insert. [Physics result](mixed-seed0/summary.json) · [Independent final-pose check](mixed-seed0/verified-poses.json) · [Guide contacts](mixed-seed0/guide-contact-check.json)

| Requested unit | Result | Simulated task duration | Distance from assigned target | Orientation error |
|---|---|---:|---:|---:|
| S08 → D08, B-pillar | Seated and released | 35.52 s | 3.16 mm | 3.71° |
| S09 → D09, upper hatch | Seated and released | 48.04 s | 41.60 mm | 16.30° |
| S07 → D07, back-door trim | Dropped during pickup | 25.51 s | — | — |

One part dropped in three attempts. Two of three tasks completed autonomously. The unattended order stopped on the third task, so one task would require human assistance to continue. No operator intervened during the recorded simulation. The durations are individual attempts; the 113.464-second queue clock includes transitions between them. This code-as-policy manipulation trial collected zero task-specific demonstrations and performed no policy training. Locomotion used pre-trained SONIC and Unitree controllers. The RTX 5090 hosted the simulation. The minimum viable on-robot inference device was not measured.
