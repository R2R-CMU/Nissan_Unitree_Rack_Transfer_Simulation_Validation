# FoundationPose install notes (r2r, RTX 5090 / sm_120)

Licence: NVIDIA Source Code License, research/evaluation only.
Install root: /home/r2r/.local/share/r2r-foundationpose/

## Versions

| Component | Version / commit |
|---|---|
| Python | 3.12.3 (system /usr/bin/python3.12, used by a uv venv) |
| PyTorch | 2.11.0+cu128 (torch.version.cuda 12.8; arch list includes sm_120) |
| torchvision | 0.26.0+cu128 |
| CUDA toolkit (nvcc) | 12.8 (/usr/local/cuda-12.8, V12.8.93) |
| Driver | 590.48.01 |
| pytorch3d | 0.7.9, source main commit 590f1630a5c83e053d7f34af2b2c0b4cb3794282 |
| nvdiffrast | 0.4.0, source main commit 253ac4fcea7de5f396371124af597e6cc957bfae |
| FoundationPose | NVlabs main commit a1b694b83e633c2cb6115b9063d940a687759392 + one patch (below) |
| warp-lang | 1.20.0 (from requirements.txt) |
| numpy | 2.5.4 |
| open3d | 0.20.0 |

## Layout

- `venv/` uv-managed venv (Python 3.12). Not conda; no system Python touched.
- `src_pytorch3d/`, `src_nvdiffrast/` shallow clones used for the source builds.
- `FoundationPose/` upstream clone. `weights/` holds the pretrained networks. `mycpp/build/` is the built mycpp extension.
- `cache/` uv cache, torch extension build dir, warp kernel cache, `nv/` CUDA JIT cache, debug dir, test JSON outputs, patch diff.
- `run_posebench.py` the posebench runner (see below).

## Install steps that worked

```bash
export FP=/home/r2r/.local/share/r2r-foundationpose
export UV_CACHE_DIR=$FP/cache/uv TMPDIR=$FP/cache/tmp XDG_CACHE_HOME=$FP/cache/xdg
export TORCH_EXTENSIONS_DIR=$FP/cache/torch_ext CUDA_HOME=/usr/local/cuda-12.8
export TORCH_CUDA_ARCH_LIST=12.0 MAX_JOBS=4 FORCE_CUDA=1 PATH=/usr/local/cuda-12.8/bin:$PATH

git clone --depth 1 https://github.com/NVlabs/FoundationPose.git $FP/FoundationPose
git clone --depth 1 https://github.com/facebookresearch/pytorch3d.git $FP/src_pytorch3d
git clone --depth 1 https://github.com/NVlabs/nvdiffrast.git $FP/src_nvdiffrast

uv venv --python /usr/bin/python3.12 $FP/venv
uv pip install --python $FP/venv/bin/python --index-url https://download.pytorch.org/whl/cu128 torch==2.11.0 torchvision==0.26.0
uv pip install --python $FP/venv/bin/python ninja setuptools wheel pybind11 numpy gdown

# pytorch3d: source build against the installed torch (about 6.5 min with MAX_JOBS=4)
nice -n 10 uv pip install --python $FP/venv/bin/python --no-build-isolation --no-deps $FP/src_pytorch3d

# nvdiffrast: source build at install time (setup.py CUDAExtension -> _nvdiffrast_c .so).
# First attempt ran without the build env; rebuilt with the full env above after
# `uv cache clean nvdiffrast --cache-dir $UV_CACHE_DIR` so uv did not reuse the cached wheel.
nice -n 10 uv pip install --python $FP/venv/bin/python --no-build-isolation --no-deps --reinstall $FP/src_nvdiffrast

cd $FP/FoundationPose && uv pip install --python $FP/venv/bin/python -r requirements.txt
# torch was still 2.11.0+cu128 after this step

# mycpp only (build_all.sh / build_all_conda.sh were NOT run as-is; see below)
cd $FP/FoundationPose/mycpp && mkdir -p build && cd build
cmake .. -G Ninja -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=$FP/venv/bin/python \
  -Dpybind11_DIR=$($FP/venv/bin/python -c "import pybind11;print(pybind11.get_cmake_dir())")
nice -n 10 cmake --build . -j4
```

Eigen (/usr/include/eigen3) and Boost (/usr/include/boost) come from the system; cmake found them without changes.

Weights (gdown by file ID, listed from the official Drive folder; only the two named subfolders were used, no demo data):

| File | Size |
|---|---|
| weights/2023-10-28-18-33-37/model_best.pth (refiner) | 68,220,109 B (65 MiB) |
| weights/2023-10-28-18-33-37/config.yml | 708 B |
| weights/2024-01-11-20-02-45/model_best.pth (scorer) | 190,229,389 B (181 MiB) |
| weights/2024-01-11-20-02-45/config.yml | 778 B |

Smoke tests passed: torch matmul on the 5090; pytorch3d `so3_exp_map` and a compiled CUDA op `pytorch3d.ops.knn_points` on cuda tensors; nvdiffrast `RasterizeCudaContext` plus one rasterize; `import mycpp` from `mycpp/build`; the full estimator on real samples.

## Patches

1. `FoundationPose/estimater.py` line 69: the mesh export went to a hard-coded `/tmp/<uuid>.obj` and was never deleted. It now uses `$TMPDIR` (which run_posebench.py points at `cache/tmp`). Diff: `cache/patches_FoundationPose.diff`. Original file: `cache/estimater.py.orig`. No other changes. `torch.load` works on torch 2.11 without `weights_only=False`.

`build_all.sh` / `build_all_conda.sh` were not run: the first uses `-j11` and `cd /kaolin`, the second needs a conda prefix. The mycpp step was run by hand instead. kaolin and `bundlesdf/mycuda` (model-free path) were skipped.

## Disk

- venv about 8.9 GB (CUDA/nvidia wheels from the cu128 index)
- cache about 150 MB (includes nvdiffrast torch plugin, warp kernels, uv cache)
- src_pytorch3d 747 MB, src_nvdiffrast 196 MB
- FoundationPose 288 MB, of which weights 247 MB and mycpp build 11 MB
- Total install root: about 11 GB (`du -sh --apparent-size`). Root filesystem free space went from 74 GB to about 64 GB.

## Verification

Samples from `/home/r2r/.local/share/r2r-grasp-lib/posebench/data/s1373938591/`. Final run:

```
venv/bin/python -I run_posebench.py --out cache/verify_final.json --warmup \
  data/s1373938591/o01_head.npz data/s1373938591/o03_head.npz data/s1373938591/o00_wrist.npz
```

| Sample | err_mm | err_deg | runtime_s (register only) | peak torch alloc | process GPU (nvidia-smi, point in time) |
|---|---|---|---|---|---|
| o01_head (part_09, head) | 0.65 | 0.09 | 0.65 (warm, after --warmup) | 2.59 GB | 1976 MiB |
| o03_head (part_05, mask_px 0) | error row "empty mask" | | | | |
| o00_wrist (part_08, wrist) | 1.33 | 1.26 | 0.66 (warm, after --warmup) | 2.59 GB | 2296 MiB |

Cold-call timing: the first `register()` of a process was 1.5 to 2.2 s (`o00_wrist` without warm-up: 2.16 s), which includes nvdiffrast and CUDA setup.

Memory: torch peak allocated 2.59 GB, torch peak reserved about 3.9 GB. The nvdiffrast context and warp memory sit outside torch's allocator, so the nvidia-smi per-process figure (1.98 to 2.30 GB) is the better overall measure. These are point-in-time readings after each call, not a sampled peak. Other users' jobs on the GPU (about 10 GB) are excluded.

Comparison with the benchmark's ICP baseline (`icp_baseline.py`, `icp_0.json`): not like-for-like. The baseline uses a nominal-pose prior with a yaw search, and this estimator uses no pose prior. For o01_head, both give 0.09 deg; the translation errors are 1.2 mm (ICP) and 0.65 mm (FoundationPose). That identical rotation value may be a ground-truth or angle-quantisation floor in the benchmark rather than estimator error. Not investigated further. The ICP baseline also skips masks under 200 px, and this runner does not; the 102 px sample (`data/s805464039/o10_head.npz`) is scored here but not in ICP.

## Runner

`/home/r2r/.local/share/r2r-foundationpose/run_posebench.py`

```
venv/bin/python -I run_posebench.py --out rows.json [--warmup] [--est_refine_iter 5] data/s*/o00_head.npz ...
```

Rows: `{file, part, cam, slot, err_mm, err_deg, runtime_s, peak_gpu_alloc_mb, gpu_proc_mib, error}`. `cam` is inferred from the filename as in `icp_baseline.py`. `err_deg` is the raw rotation angle with no symmetry handling. Error rows (null metrics plus `error`) cover: empty mask, missing mesh, estimator fallback (fewer than 4 valid depth pixels in the mask; `register` then returns identity rotation with a guessed translation), non-finite pose, non-finite ground truth, and any per-sample exception. The rows file is written to a .tmp file and renamed after each sample, so an interrupted run never leaves truncated JSON. The estimator receives rgb, depth, K (float64), and mask only; T_part_cam is used for scoring only.

Caches: the script sets `WARP_CACHE_PATH`, `TORCH_EXTENSIONS_DIR`, `XDG_CACHE_HOME`, `CUDA_CACHE_PATH`, and `TMPDIR` to `cache/` before importing torch.

## Stray writes outside the install root (not cleaned)

These were written before the cache redirects existed or by tools outside the install:
- `~/.cache/uv` (a dry-run `uv pip install` before `UV_CACHE_DIR` was set)
- `~/.cache/warp/1.20.0` (that directory predates this work; the first test run wrote kernels into it)
- `~/.cache/torch/kernels/` (torch JIT entries, arch12.0)
- `~/.nv/ComputeCache/` (CUDA driver JIT cache; the script now redirects via `CUDA_CACHE_PATH`)
- `~/.cache/gdown/cookies.txt` (rewritten by the weights download at 05:12; it holds Google cookies, so treat it as a credential file)

Shared caches were not deleted. FoundationPose still writes one uuid-named mesh export per estimator into `cache/tmp` (inside the install root; the code never deletes it), so clear it when it grows. FoundationPose still writes one uuid-named mesh export per estimator into  (inside the install root, never deleted by the code); clear it when it grows. The `/tmp/<uuid>.obj` files from the first runs were removed.

## Failures and fixes along the way

- gdown: `--folder` with `--remaining-ok` / `--skip-download` is not supported by this gdown version. The Python API `download_folder(..., skip_download=True)` worked. The folder listing had only the four needed files.
- `uv pip install gdown` blocked behind the pytorch3d build (venv lock). Not a real failure.
- First `run_posebench.py` runs failed on a relative path after `chdir` (fixed: paths resolved first), then on K dtype (float32 vs float64 mesh vertices; fixed: K passed as float64).
- nvdiffrast install first ran without the build environment; rebuilt with the full environment (see install steps).
