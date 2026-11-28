# G1 rack trials on the RTX 5090

NVIDIA SONIC supplied leg targets from live walking commands. The code policy drove the arms and fingers. Camera images supplied AprilTag fixes. Every scored transfer ran with a floating G1 and a free workpiece in a single MuJoCo Warp world.

## Revised grip, six distinct orders

| Part | Seed | Slots | Outcome | Time (sim s) | Peak robot–rack normal force (N) |
|---|---:|---|---|---:|---:|
| [air duct](results/sonic-frozen/air0.json) | 0 | 1 → 1 | Lost camera localization | 20.20 | 152.0 |
| [a pillar trim](results/sonic-frozen/pillar1.json) | 1 | 1 → 1 | Released 66 mm from target | 48.72 | 518.7 |
| [sill trim](results/sonic-frozen/sill2.json) | 2 | 1 → 1 | Grasp unconfirmed | 13.38 | 480.2 |
| [air duct](results/sonic-frozen/air3.json) | 3 | 0 → 2 | Dropped part | 45.08 | 0.0 |
| [a pillar trim](results/sonic-frozen/pillar4.json) | 4 | 2 → 0 | Placed, 21 mm error | 44.24 | 23.0 |
| [sill trim](results/sonic-frozen/sill5.json) | 5 | 0 → 1 | Grasp unconfirmed | 14.88 | 11.0 |

1 of 6 orders met the placement check. 0 met it without robot-to-rack contact. Slots are numbered 0 through 2. The force column is the largest **single contact normal** sampled at 50 Hz on the device. These are modeled loads on estimated fixtures.

## Earlier configuration and the film

2 of 5 commissioning orders were placed across 4 distinct input configurations. The earlier air-duct seed 0 was run twice. One run completed in 51.655 simulated seconds with 21 loaded footfalls and a 24.4 mm placement error. The wrist made contact with the source shelf. The run started through the operator console dropped the part. [Filmed physical run](results/sonic-warp/summary.json) · [Repeated operator run](results/development/early-operator-order.json)

The earlier long transfer from slot 0 to slot 2 also placed the part, but the wrist struck a destination divider at 559 N. Keeping the part inside the aperture does not guarantee wrist clearance. [Cross-slot contact evidence](results/sonic-replication/air-cross-slot-seed3.json)

## Repeatability and alternative locomotion

We applied exactly the same open-loop torque sequence twice with the same initial state. Native MuJoCo replayed identically for 1,000 steps. The two CUDA runs differed on the first step and produced different contact sets on step 239. The maximum coordinate difference was 0.000005 in the first 100 ms. Separate closed-loop trials can diverge after a contact. [Paired replay](results/backend/repeatability.json)

One additional CUDA order used Unitree for precision docking and SONIC in the aisle. The air duct was placed 22.3 mm from its target. The robot covered 1.22 m under SONIC alone with opposing grip contacts at all 342 sampled updates. Its hip hit the lower rack at 327 N. [Gait-handoff trial](results/comparisons/hybrid-air0.json)

The machine-readable file includes every input, outcome and evidence path for the two cohorts. Additional marker layouts or safety responses should be scored separately. [Benchmark data](results/sonic-benchmarks.json)
