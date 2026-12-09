# Mesh (convex-hull) part spike: MuJoCo Warp, rack scene part_08

Throwaway spike. Question: can the GPU engine (mujoco_warp 4.0.1, warp-lang 1.19.0; mujoco 4.0.1 on CPU) run a part made of convex-hull mesh geoms instead of boxes, with sane contacts and resting behaviour, and at what cost.

## Setup (what was run)
- Scene: `latency-g7xzu7oS/.../stock-posture3-gh-1373938591-head-wrist-rgbd-shipment/scene.xml` (read only). Model options unchanged (implicitfast, Newton, 35 iterations, elliptic, dt 0.004).
- Start state: trajectory.npz frame 0 (robot and all 15 parts). Robot held by joint PD on those qpos, with gains from onboard_control.py for hands, wrist and waist, and 330/9 for legs and other joints (approximation), plus gravity-comp bias. Robot base z went 0.793 -> 0.791 m over 2 s on both CPU and GPU, so the hold is stable.
- GPU stepping follows warp_cycle.py: step1, PD torque kernel, step2, captured in a CUDA graph, 1 world. nconmax=720 and njmax=1920 are the WarpStepper defaults for 15 workpieces. The factory compact profile uses 384/1536; peaks fit under both: 308 contacts and 1246 nefc for the box control, about 290 and 1178 for mesh variants.
- Duration 2.0 s sim (500 steps). Timing: 3 interleaved repeats per variant, control included, no host readback. The GPU is shared; run-to-run spread is roughly 3-5%.
- Part_08 in mesh variants: all 20 box and marker geoms removed. Hull geoms copy group 3, contype 2, conaffinity 11, friction 1.7 0.015 0.001, condim 4, solref, solimp and priority from the box part. Hull masses are proportional to hull volume and sum to 0.3 kg. The recorded box part is 0.094 kg, not 0.3 kg, so the control is not mass-matched.
- GPU lock /home/r2r/.cache/reel-to-real/onboard-gpu/3 was held (fcntl LOCK_EX) for each GPU run.

## Pocket fit (from the compiled model)
- source_cell08: footprint 0.367 m (x) by 0.304 m (y); shelf top z 0.873; ceiling (underside of the cell03 shelf) z 1.056; height 0.183 m; back wall inner face x 0.640.
- Trim mesh (study/trim_s1.00/visual.stl), 1.0 scale: 0.4622 x 0.1802 x 0.0975 m, volume 298.6 cm3.
- **Full scale does not fit.** Length 0.462 m exceeds the 0.367 m footprint by 0.095 m. Diagonal or rotated placements were not tested.
- Largest scale that clears the long side with 5 mm per end: 0.77 gives 0.356 x 0.139 x 0.075 m. Used for pocket and drop variants. The 0.3 kg mass at 0.77 scale makes the part denser than the real one.
- Full-scale variants were run on the plain floor instead (rack present, part at x 1.5, y -1.5).

## Convex decomposition
Tool: CoACD 1.0.14 (installed with uv into meshspike/_deps; the grasp-lib venv has no CoACD). Requested max_convex_hull 8, 16 and 32 with max_ch_vertex=64. The 64-vertex cap was **not** enforced (max verts per hull 363, 301, 211). The 32 request returned 25 pieces. Collider volume outside the visual mesh is large, so this is a coarse decomposition, and the hulls are much fatter than the 4-5 mm walls of the real shell.

Decomposition statistics (hulls_stats.json; 10k-point Monte Carlo check):

| coacd request | pieces | total verts | max verts/hull | hull volume sum (cm3) | collider outside visual (cm3) | visual not covered (cm3) |
|---|---|---|---|---|---|---|
| 8 | 8 | 1673 | 363 | 1275.8 | 891.7 | 0.0 |
| 16 | 16 | 2472 | 301 | 826.2 | 497.0 | 0.0 |
| 32 | 25 | 3162 | 211 | 707.3 | 416.6 | 0.0 |
{
"shelf_top_m": 0.873,
"ceiling_m": 1.056,
"height_m": 0.183,
"x_range_m": [
0.273,
0.64
],
"length_m": 0.367,
"y_range_m": [
-0.152,
0.152
],
"width_m": 0.304,
"back_wall_inner_x_m": 0.64,
"center_xy": [
0.4565,
0.0
]
}


## Results (GPU unless marked CPU)
Column notes:
- "drift from start" compares against the XML or traj start pose. The mesh parts rolled to a stable tilt of about 13.9 deg within 0.4-0.55 s, so the origin moves down and the angle is large in every mesh variant. The floor and pocket rest tilts agree to within 0.05 deg across hull counts.
- "drift last 1 s" is the real settle check: pose change over the final second.
- "lowest point" is the minimum vertex z of the part minus the shelf top (or floor z = 0). Negative means below the surface, i.e. interpenetration of 0.07-0.09 mm at rest.
- Contacts: the contact list records only the other geom's name, so per-hull counts are not available. All pocket/drop contacts are with `source_cell08_shelf`; floor contacts are with `floor`.

| variant | hulls (pieces / verts total / max per hull) | scale, mass | put_model | rest drift from start (mm / deg) | drift last 1 s (mm / deg) | end lin / ang vel max | time to rest (s) | lowest point vs surface (mm) | part contacts max / last 0.5 s | peak total contacts (nconmax 720) | peak nefc (njmax 1920) | GPU steps/s median (runs) | GPU vs control | CPU steps/s (noisy) | notes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ctrl_box | 0 (box geoms) | 1.0 (box), 0.094 kg | OK | 2.01 / 0.0 | 0.0 / 0.0 | 1e-05 / 0.0 | 0.116 | n/a (box) | 24 / 24-24 | 308 | 1246 | 877.0 (856.4/877.0/904.3) | 0% | 646.4 | recorded scene, part_08 as recorded (mass 0.094 kg) |
| pocket_h8 | 8 / 1673 / 363 | 0.77, 0.3 kg | OK | 6.57 / 13.877 | 0.053 / 0.0 | 5e-05 / 0.00014 | 0.416 | -0.09 (shelf top 873 mm) | 6 / 4-4 | 290 | 1174 | 704.4 (952.8/704.4/657.9) | -19.7% | 830.5 | rests in source_cell08 |
| pocket_h16 | 16 / 2472 / 301 | 0.77, 0.3 kg | OK | 6.56 / 13.872 | 0.024 / 0.0 | 2e-05 / 4e-05 | 0.52 | -0.09 (shelf top 873 mm) | 7 / 4-4 | 291 | 1178 | 675.5 (881.8/653.5/675.5) | -23.0% | 954.9 | rests in source_cell08 |
| pocket_h32 | 25 / 3162 / 211 | 0.77, 0.3 kg | OK | 6.55 / 13.888 | 0.024 / 0.0 | 2e-05 / 4e-05 | 0.408 | -0.08 (shelf top 873 mm) | 8 / 4-4 | 292 | 1178 | 682.2 (901.9/682.2/669.0) | -22.2% | 706.8 | rests in source_cell08 |
| drop_h8 | 8 / 1673 / 363 | 0.77, 0.3 kg | OK | 26.54 / 13.877 | 0.053 / 0.0 | 5e-05 / 0.00014 | 0.456 | -0.09 (shelf top 873 mm) | 6 / 4-4 | 290 | 1174 | 694.8 (950.1/694.8/669.6) | -20.8% | 852.6 | raised 20 mm, dropped onto shelf |
| drop_h16 | 16 / 2472 / 301 | 0.77, 0.3 kg | OK | 26.54 / 13.873 | 0.024 / 0.0 | 2e-05 / 4e-05 | 0.48 | -0.09 (shelf top 873 mm) | 7 / 4-4 | 291 | 1178 | 679.1 (853.8/638.3/679.1) | -22.6% | 750.4 | raised 20 mm, dropped onto shelf |
| drop_h32 | 25 / 3162 / 211 | 0.77, 0.3 kg | OK | 26.54 / 13.888 | 0.024 / 0.0 | 2e-05 / 4e-05 | 0.408 | -0.08 (shelf top 873 mm) | 7 / 4-4 | 291 | 1178 | 682.2 (780.3/682.2/668.5) | -22.2% | 820.9 | raised 20 mm, dropped onto shelf |
| floor_h8 | 8 / 1673 / 363 | 1.0, 0.3 kg | OK | 7.91 / 13.9 | 0.0 / 0.0 | 0.0 / 0.0 | 0.496 | -0.09 (floor z=0) | 6 / 4-4 | 290 | 1174 | 805.7 (818.9/769.8/805.7) | -8.1% | 982.8 | plain floor, full scale, rack present |
| floor_h16 | 16 / 2472 / 301 | 1.0, 0.3 kg | OK | 7.89 / 13.908 | 0.0 / 0.0 | 0.0 / 0.0 | 0.516 | -0.08 (floor z=0) | 7 / 5-5 | 291 | 1178 | 784.5 (784.5/843.7/775.5) | -10.5% | 880.0 | plain floor, full scale, rack present |
| floor_h32 | 25 / 3162 / 211 | 1.0, 0.3 kg | OK | 7.89 / 13.916 | 0.0 / 0.0 | 0.0 / 0.0 | 0.552 | -0.07 (floor z=0) | 6 / 5-5 | 290 | 1174 | 772.4 (835.2/759.3/772.4) | -11.9% | 866.9 | plain floor, full scale, rack present |

## Engine check
- put_model: OK for every variant (no unsupported-feature errors, no mjwarp warnings in the log).
- Settling: all 9 mesh variants come to rest within 0.40-0.55 s (time_to_rest, tolerance 1e-3 m/s and rad/s). Drift in the final second is at most 0.05 mm and 0.0 deg. Peak linear velocity in the final 0.5 s is at most 5e-5 m/s.
- Sink: lowest vertex is 0.07-0.09 mm below the shelf top (pocket) or floor (floor), a soft-contact-level interpenetration that does not grow over the last second.
- Jitter: none measured in the last 1 s (z range 0.0 mm over the last 0.5 s).
- NaN: none (nonfinite_state false everywhere). Overflow flags 0.
- Drop test (raised 20 mm, dropped on shelf): same final pose as the pocket rest, time to rest 0.41-0.48 s.
- CPU MuJoCo and GPU agree on final pose and drift to the printed precision (checked for pocket_h8/16/32, drop_h16, floor_h8/16; differences at most 0.1 mm and 0.01 deg). CPU steps/s is noisy because the CPU is shared, so it is not a benchmark.

## Cost
- Box control: about 880 steps/s in the final run (median of 3 interleaved repeats; an earlier run measured about 1150, so the shared GPU load varies between runs. Compare percentages within a run only).
- Pocket (in rack): 675-705 steps/s median, roughly 20-23% slower than the box control in the same run.
- Floor (full scale, rack present): 770-805 steps/s median, roughly 8-12% slower than the box control in the same run.
- No monotonic trend with hull count: pocket 705 / 676 / 682 steps/s for 8 / 16 / 25 hulls in the final run, within run-to-run noise.

## Caveats and blockers
- Hull vertex cap not enforced: CoACD only applies max_ch_vertex when decimate=True (default False). Not re-run; MuJoCo and mujoco_warp accepted hulls of up to 363 vertices, so no cap was needed for this test.
- CPU steps/s is measured with mj_forward before every mj_step and Python contact loops, so it understates CPU speed. Only the GPU numbers are used for cost.
- Robot hold differs from warp_cycle.py: bias applied to all joints (not only upper body) and no torque clamp. Hold stayed stable; CPU and GPU agree.
- Lowest-vertex check on GPU uses geom poses from the start of the last step (one step stale); CPU and GPU agree at rest.
- Hulls are coarse and overhang the real shell (collider outside visual 417-892 cm3 vs 299 cm3 visual). This is fine for an engine test but not for pinch grasps.
- 25 pieces, not 32, from the 32 request. The 64-vertex cap was not enforced.
- The 13.9 deg rest tilt was not checked against the stable poses of the visual mesh (trimesh stable-pose check timed out).
- Robot leg gains are approximated (330/9) and the hold is a PD approximation of the pipeline controller, not the real contact-guard law.
- Only 2 s of sim; no long-horizon stability or sleeping behaviour was tested.
- Mass is 0.3 kg as requested, which is about 1.0 g/cm3 at 1.0 scale and about 2.2 g/cm3 at 0.77 scale.

## Files
- hulls.py (CoACD decomposition, writes hulls_N8/16/32.json and hulls_stats.json)
- build_variants.py (writes xml/*.xml and variants.json; measures pocket from the model)
- common.py (paths, gains, state helpers, metrics, rest_time)
- run_gpu.py (mujoco_warp engine check, interleaved timing), run_cpu.py (CPU MuJoCo comparison)
- summarize.py (builds the tables above from results/*.json)
- results/gpu_*.json, results/cpu_*.json, hulls.log, gpu_run.log, cpu_run.log
