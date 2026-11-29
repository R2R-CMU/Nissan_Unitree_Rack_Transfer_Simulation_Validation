# Does the G1 follow the same motion when we repeat the same inputs?

Each pair started from identical positions, velocities and motor controls on the same RTX 5090. We replayed five seconds of the original 15-part order’s recorded joint targets and gains through the same torque controller. The G1 and every loose part remained in physical contact simulation. This measures numerical repeatability before comparing sensors or motion code.

| Physics setting | Position trace reproduced exactly | First differing position frame | Wall seconds to advance 5 simulated seconds, runs 1 and 2 |
|---|---|---:|---:|
| Factory physics as deployed | No | 0.02 s | 4.63, 2.00 |
| All reproducibility flags | No | 0.02 s | 83.44, 69.83 |
| All flags, awake stock, one solver island | No | 0.02 s | 61.41, 81.68 |

All six runs had contacts at all 250 control frames. The solver reported zero contact or constraint overflows. The station runs MuJoCo Warp 4.0.1 and Warp 1.19.0. Timing includes stepping the GPU with other station work present. It excludes setup and camera rendering.

MuJoCo Warp documents optional reproducibility flags. This test exercises the station’s split-step torque controller and CUDA graph. The results apply to those specific physics paths, versions, and initial conditions. No run in this diagnostic counted toward Nissan’s transfer KPIs. [MuJoCo Warp determinism](https://mujoco.readthedocs.io/en/latest/mjwarp/#determinism)

[Protocol](protocol.json) · [Awake-stock comparison](awake-protocol.json) · [Motion measurements and input hashes](results.json)

The predeclared full D08 comparison using the all-flags factory solver did not run because the independent repeatability check failed. The original scene, controller, and live station defaults remain in use.
