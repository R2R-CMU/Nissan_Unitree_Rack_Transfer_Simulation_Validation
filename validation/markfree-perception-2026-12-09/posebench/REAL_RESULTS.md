# Realistic mark-free part pose benchmark: FoundationPose (2026-12-09)

Companion to RESULTS.md (noise-free, exact empty reference). Same 8 recorded orders (seeds in data/), same ticks,
modes o / hand / placed, same head (`g1_head_rgb`) and wrist (`grasp_face_depth`) cameras, same mesh models.
Build: `build_real.py` (new). Estimator: FoundationPose via `run_posebench.py` (unchanged), called through
`run_real_fp.py` (new wrapper that runs the unchanged runner and also records each returned pose). Scoring:
`score_real.py` (new). Data: `data_real/<reg|dr>/s<seed>/` (1.1 GB). Per-run rows and poses:
`fpreal_<level>_<mode>.json`, `fpreal_<level>_<mode>_poses.json`; logs `fpreal_<level>_<mode>.log`.

## Settings actually used

Depth noise (applied to the clean render of the TRUE camera, `sense()`):
- per-pixel Gaussian, sigma = 1 mm + 2.5 mm * z^2 (z = clean depth, m)
- 3 % random dropout (depth = 0)
- edge dropout: depth = 0 where the Euclidean norm of the clean depth gradient (np.gradient, m/px) > 0.02 m/px
- added choice: depth >= 3 m set to 0 (no return). Same 3 m cut as build.py's mask.
- RGB is NOT noised.

Misregistered empty reference (the robot's estimate):
- believed camera pose T_est = T_true @ E, E = rigid error in the camera frame, random unit direction for the
  translation and random unit axis for the rotation, fixed magnitudes:
  - `reg` (rack-referenced): 2 mm, 0.2 deg
  - `dr` (dead-reckoned): 10 mm, 0.5 deg
- one independent draw per sample (seed, level, camera, mode, order). RNG = numpy default_rng([seed, level id, camera id, mode id, order, stream]). Errors are not correlated across views or ticks (a real calibration error would be).
- the empty reference is rendered from T_est (parts hidden, robot and rack kept), noise-free (CAD-style render).
- the region (source/destination pocket volume, or 0.35 m around grasp_center for hand) is back-projected from the NOISY depth with T_est. Pocket volumes and the hand grasp site are taken as exact (not perturbed).

Mask:
- |noisy depth - empty_est depth| > 8 mm, AND region, AND noisy depth > 0 and < 3 m, AND empty depth > 0 (invalid pixels excluded, otherwise every dropout would be a mask pixel)
- 3x3 binary opening (numpy, erosion then dilation)
- keep the largest 4-connected component; if it has < 300 px the mask is empty
- the threshold was 8 mm as specified; 5 mm was not tried.

Saved per sample: rgb, depth (noisy, float32, 0 = invalid), mask, K, `T_cam` = BELIEVED (perturbed) camera pose (the runner's `seat` prior reads T_cam, so it uses the believed pose), `T_cam_true`, `T_part` (world, true), `T_part_cam` (true, the runner's scoring truth), part, slot, mode, phase, level, pert_t_mm, pert_r_deg.

Estimator: FoundationPose commit a1b694b (see RESULTS.md / INSTALL_NOTES.md), research/evaluation licence.
- `o`: `--prior seat` (world-level part prior through the believed camera pose)
- `hand`, `placed`: `--prior truth8` (true rotation perturbed by 8 deg, built from truth). **CIRCULAR for verification**: it cannot reveal a tipped or slipped part; to be replaced by the pipeline's logged prior. Kept as in RESULTS.md, flagged.
- `--prior_deg 25`, `--est_refine_iter 5`, `--warmup`, runner defaults otherwise.
- Run under `flock /home/r2r/.cache/reel-to-real/onboard-gpu/1` (blocking), one process per (level, mode), all cameras and seeds.

Build sanity check: rgb from build_real.py equals data/ rgb in all sampled files (three per seed), T_part and T_part_cam equal. Only a few files differ by at most 1 grey level (renderer nondeterminism). The run used is `stock-posture3-gh-<seed>-head-wrist-rgbd-shipment` for every seed (verified by rendering; the -r2 and rack variants share the same trajectory).

## Scoring

- Gate (as RESULTS.md): mask >= 300 px (saved mask, after noise and largest component); hand head views with the mask touching the image border are rejected. Rows with a runner error are not accepted. The gate uses no truth.
- cam-frame error: estimate vs `T_part_cam` (true). Matches the runner's err_mm / err_deg (rotation is the raw angle, no symmetry handling).
- robot-relative error: `T_cam_believed @ pose_est` vs true world `T_part`. This is what the pipeline would act on.
- shares are of accepted views.

## Results (n = accepted views; `views` = all samples in the cell)

| level | mode | camera | views | accepted | cam-frame mm med / p90 / max | cam share <10 mm | cam deg med / p90 | robot-rel mm med / p90 / max | robot share <10 mm | robot deg med / p90 |
|---|---|---|---|---|---|---|---|---|---|---|
| reg | o | head | 118 | 80 | 1.6 / 4.2 / 8.5 | 100% | 0.7 / 2.5 | 3.1 / 5.3 / 10.6 | 98% | 0.7 / 2.6 |
| reg | o | wrist | 118 | 118 | 1.0 / 1.7 / 135.1 | 99% | 1.1 / 2.2 | 2.4 / 3.8 / 135.5 | 99% | 1.1 / 2.2 |
| reg | hand | head | 116 | 49 | 3.2 / 124.8 / 510.3 | 78% | 1.9 / 18.1 | 4.3 / 125.9 / 512.0 | 78% | 1.7 / 18.1 |
| reg | hand | wrist | 116 | 116 | 2.8 / 151.2 / 923.1 | 61% | 3.8 / 40.9 | 3.3 / 151.2 / 923.8 | 61% | 3.7 / 40.9 |
| reg | placed | head | 101 | 90 | 1.6 / 232.0 / 1253.3 | 68% | 1.0 / 29.6 | 4.3 / 231.2 / 1257.6 | 66% | 1.0 / 29.7 |
| reg | placed | wrist | 101 | 58 | 8.8 / 264.0 / 1307.9 | 52% | 6.4 / 45.3 | 7.7 / 262.3 / 1307.1 | 53% | 6.5 / 45.4 |
| dr | o | head | 118 | 84 | 2.3 / 206.2 / 267.1 | 67% | 1.0 / 33.4 | 12.9 / 201.7 / 268.7 | 25% | 1.2 / 33.5 |
| dr | o | wrist | 118 | 118 | 118.7 / 225.2 / 335.6 | 41% | 8.2 / 38.0 | 126.1 / 229.9 / 332.4 | 19% | 8.3 / 38.0 |
| dr | hand | head | 116 | 37 | 13.5 / 448.3 / 874.3 | 49% | 6.4 / 48.6 | 12.5 / 449.5 / 878.4 | 32% | 6.6 / 48.6 |
| dr | hand | wrist | 116 | 116 | 1.9 / 149.4 / 925.1 | 75% | 3.0 / 36.9 | 10.6 / 146.0 / 924.4 | 35% | 3.1 / 36.7 |
| dr | placed | head | 101 | 95 | 35.7 / 277.4 / 1233.4 | 46% | 14.4 / 43.5 | 38.7 / 269.9 / 1218.8 | 21% | 14.3 / 43.6 |
| dr | placed | wrist | 101 | 90 | 168.6 / 309.0 / 1353.7 | 24% | 16.5 / 39.8 | 168.1 / 299.3 / 1350.1 | 11% | 16.7 / 39.7 |

Views not accepted, per camera (mask < 300 px after the largest-component step, or hand-head border rule; no runner errors other than these):
- reg: o head 38 rejected for mask < 300 px (wrist 0); hand head 57 border + 10 mask < 300 px (wrist 0); placed head 11 mask (wrist 43 mask).
- dr: o head 34 mask (wrist 0); hand head 79 border (wrist 0); placed head 6 mask, wrist 11 mask.
The hand-head border rule is the largest loss in hand: 57 of 116 (reg) and 79 of 116 (dr). Numbers above are from score_real.py.

Mask quality against the clean 5 mm masks of data/ (same views, not used by the estimator):

| level | mode | recall of clean mask (median) | precision (median) | noisy mask px median (clean) |
|---|---|---|---|---|
| reg | o | 0.74 | 1.00 (p10 0.99) | 4080 (5983) |
| reg | placed | 0.66 | 1.00 (p10 0.00) | 602 (714) |
| dr | o | 0.64 | 0.29 (p10 0.00) | 5918 (5983) |
| dr | placed | 0.00 | 0.00 | 2010 (714) |
| dr | hand | IoU 0.48 | | 23595 (17087) |

## Reading

- Source pocket (`o`), reg: camera-frame median 1.0 to 1.6 mm, robot-relative 98-99 % within 10 mm for the 80 head and 118 wrist accepted views. Acceptance (80/118 head) is the same as the noise-free RESULTS.md. This is the only cell that stays close to the clean numbers.
- Hand and placed, reg: clearly worse than RESULTS.md. Share under 10 mm, camera-frame: hand head 94% clean to 78% reg, hand wrist 82% to 61%, placed head 91% to 68%, placed wrist 76% to 52%. p90 is 125-264 mm in these cells. These modes stay truth8-primed, so this is not a verified pipeline number.
- Source pocket, dr: 19-25% of accepted views are within 10 mm robot-relative, and the wrist median is 126 mm. Mask precision against the clean mask is 0.29 median. Observed: the mask is largely not the part. Not measured: the cause. A zero-perturbation control was not run, so the mechanism (misregistration vs noise rule) is not attributed.
- Placed, dr: recall of the clean mask is 0 (median). Robot-relative 11-21% within 10 mm. Not usable with this mask rule.
- Hand, dr: camera-frame is better than reg (wrist 1.9 mm, 75% vs 2.8 mm, 61%). This is unexplained. The truth8 prior draws come from a sequential runner RNG, so the level changes which samples draw, which is one candidate, not verified. Robot-relative for dr hand wrist is 10.6 mm median, 35% within 10 mm. The hand-head border rule removes 57/116 (reg) and 79/116 (dr).
- The 8 mm threshold is below the 10 mm dr translation, so the dr level partly fails by construction for the mask rule.

## Caveats (do not overclaim)

- `truth8` for hand and placed uses the true rotation. These numbers are not a verification result. `seat` for `o` assumes the part sits level, as the runner documents.
- One independent perturbation per view, not a persistent calibration offset. Real errors are correlated, so the dr results may differ.
- Pocket volumes, rack and hand grasp site are exact; only the camera pose is perturbed.
- The empty reference is noise-free. A real reference (scan or CAD) would carry its own errors.
- Settings were used as specified, with no sweep. The mask rule is not tuned.
- Edge dropout uses np.gradient (central differences), so a one-pixel step must exceed about 4 cm to exceed the 2 cm/px threshold.
- No photometric change; rgb is clean. Renderer nondeterminism gives up to 1 grey level differences vs data/ for some files.
- Sample size is about 100 views per mode and camera from 8 orders; cells with under 50 accepted views have wide intervals.
- RESULTS.md used 98 placed head views; data/ now holds 101 (checked).
- FoundationPose is research/evaluation licence only.
- Single FoundationPose run per config (set_seed(0)); no repeats.

## Checks done

- All 670 samples in data_real/reg match data/ on part, T_part and T_part_cam. rgb matches data/ up to 1 grey level in some files.
- Camera override verified: restoring the true pose reproduces the render exactly; a 10 mm shift changes depth.
- Reviewer pass (Opus): no bug affecting results. Fixed the latent issues it raised in run_real_fp.py (absolute paths, non-finite pose skipped) and score_real.py (missing poses file). Table unchanged after the fix.

## Files

- build_real.py, run_real_fp.py, score_real.py, REAL_RESULTS.md, data_real/, fpreal_*.json/_poses.json/.log, build_real.log
- run driver: run_real_all.sh (flock on the GPU lock, one process per level and mode)
