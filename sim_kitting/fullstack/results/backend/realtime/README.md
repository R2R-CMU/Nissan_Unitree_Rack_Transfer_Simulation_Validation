# Compact rack simulation speed on the RTX 5090

The workcell contains one free-base G1 and 15 free workpieces. The controller reads rendered AprilTags, drives the legs, commands the right hand and checks the pocket after release. One control frame advances 20 ms of simulated time. The full-order times below include policy inference, cameras, contact checks and recording. They exclude model startup. The desktop camera display has a separate delivery clock.

| Experiment | Sim time | Wall time | Speed | Physical result |
| --- | ---: | ---: | ---: | --- |
| [Single B-pillar, original control queries](../../compact-cuda/idle-stock-250hz-hybrid-seed0-single/summary.json) | 35.90 s | 37.88 s | 0.948× | Accepted |
| [Single B-pillar, updated control queries](../../compact-cuda/realtime-validated-seed0-single/summary.json) | 39.78 s | 37.73 s | 1.054× | Accepted at 6.08 mm with 1.59° final orientation error |
| [15-order batch, earlier hatch pocket](../../compact-cuda/idle-stock-250hz-hybrid-seed0-15/summary.json) | 82.22 s | 126.38 s | — | First piece accepted, second dropped. This development job was deliberately paused during a separate timing comparison. |

Both complete single-order runs use the pinned MuJoCo Warp 3.5.0 solver, NVIDIA's SONIC tracker in the aisle and Unitree's gait at the rack. The right hand holds the workpiece through physical contacts. The 250 Hz configuration uses a 4 ms integration step and a 50 Hz task controller. All bodies remain free. At each step the extra contact filter keeps up to nine distinct, actual points per flat shelf and inactive workpiece: eight outer support directions and the deepest point. Contacts with the selected workpiece, fingers, rack edges and pocket guides use the original full manifolds. A cold start takes extra time to load models and GPU kernels.

## Short approach benchmarks

The following matched windows each cover 2.0 simulated seconds on the same compact rack. Other applications were present on the workstation. The raw files record the GPU process list. Speed varies with load and phase of the task.

| Solver | Mean speed | 95th-percentile control frame |
| --- | ---: | ---: |
| [500 Hz, all contact points](r2r-live-lowload-plain500.json) | 0.743× | 34.88 ms |
| [500 Hz, idle-stock contact filter](r2r-live-lowload-stock500.json) | 0.873× | 27.51 ms |
| [250 Hz, idle-stock filter, smaller reserved buffers](r2r-live-lowload-small250.json) | 1.467× | 17.07 ms |

The measured motor-kernel check against the original torque loop is available in [the two-joint cross-check](r2r-packed-torque-check.json). The independent [part pose and release check](../../compact-cuda/realtime-validated-seed0-single/verified-poses.json) reopens the full-order trajectory and tests the final orientation, physical support and separation from both hands. The complete-order measurement is the appropriate reference for execution speed. Twenty-five or thirty displayed images per second describe the camera feed.
