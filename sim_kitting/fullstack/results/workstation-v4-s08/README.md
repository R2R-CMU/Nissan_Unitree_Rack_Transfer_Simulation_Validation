# Center B-pillar on the RTX 5090 operator stack

We ran the same S08 → D08 order once for each seed from 0 through 5. Each run started with all 15 parts resting in the source cart. The random seed varied their initial position and yaw. The test used the operator workstation's MuJoCo Warp 4.0.1 configuration at 250 Hz, SONIC in the aisle, Unitree docking, and AprilTag navigation. The browser and Blender were closed for these benchmark processes. A separate workstation process could still use the GPU.

| Seed | Outcome | Final position error | Final orientation error | Simulated time |
|---:|---|---:|---:|---:|
| 0 | Upright in D08 | 10 mm | 1.9° | 35.32 s |
| 1 | Fell to D13 during hand withdrawal | 279 mm | 155.3° | 37.16 s |
| 2 | Dropped to floor | 845 mm | 169.4° | 33.28 s |
| 3 | In D08, outside the 20° orientation limit | 26 mm | 21.1° | 35.64 s |
| 4 | Upright in D08 | 10 mm | 1.6° | 39.24 s |
| 5 | Upright in D08, aperture clearance check failed | 7 mm | 1.8° | 33.94 s |

Three of six transfers met the placement criteria. Two met the additional aperture-clearance criteria. The per-step force audit saw zero left-hand contacts with any workpiece across all six runs. Each trajectory was checked again after the run for expected slot, upright orientation, physical support and separation from both hands.

The seed folders contain the model, full trajectory, source manifest, independent pose check and solver results. The aggregate is in [cohort.json](cohort.json). These six trials cover this slot pair and the modeled parts. Nissan dimensions, hardware timing and factory success rates still require measurement.
