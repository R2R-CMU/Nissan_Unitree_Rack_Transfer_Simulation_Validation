#!/usr/bin/env python3
"""Run FoundationPose model-based estimation (register) on posebench .npz samples.

Usage:
  run_posebench.py --out rows.json [--warmup] data/s*/o00_head.npz [...]

Each npz holds rgb (H,W,3 uint8), depth (H,W float32 metres), mask (H,W bool), K (3,3) float64,
T_part_cam (4,4, ground truth, used ONLY for scoring), part (name) and slot.
The mesh is meshes/<part>.obj (metres, part body frame).

Output: JSON list of rows {file, part, cam, slot, err_mm, err_deg, runtime_s, peak_gpu_alloc_mb,
gpu_proc_mib, error}.
  err_mm  = translation distance to T_part_cam, mm.
  err_deg = raw rotation angle of R_est^T @ R_gt (no symmetry handling), as in icp_baseline.py.
  runtime_s = wall time of register() only (includes CUDA/JIT warm-up if --warmup was not used).
  gpu_proc_mib = this process's GPU memory from nvidia-smi right after the call (point-in-time, not a peak).
Failed samples get null metrics and a non-null `error` string; the run continues.
"""
import argparse
import glob
import json
import logging
import os
import subprocess
import sys
import time

FP_DIR = '/home/r2r/.local/share/r2r-foundationpose/FoundationPose'
POSEBENCH = '/home/r2r/.local/share/r2r-grasp-lib/posebench'
CACHE_DIR = '/home/r2r/.local/share/r2r-foundationpose/cache'
DEBUG_DIR = os.path.join(CACHE_DIR, 'debug')

# Keep every cache inside the install dir. Plain assignment (not setdefault) so a shell-level setting
# cannot send writes elsewhere. TMPDIR covers estimater.py's /tmp mesh export.
os.environ['WARP_CACHE_PATH'] = os.path.join(CACHE_DIR, 'warp')
os.environ['TORCH_EXTENSIONS_DIR'] = os.path.join(CACHE_DIR, 'torch_ext')
os.environ['XDG_CACHE_HOME'] = os.path.join(CACHE_DIR, 'xdg')
os.environ['CUDA_CACHE_PATH'] = os.path.join(CACHE_DIR, 'nv')
os.environ['TMPDIR'] = os.path.join(CACHE_DIR, 'tmp')
for _d in ('warp', 'torch_ext', 'xdg', 'nv', 'tmp', 'debug'):
    os.makedirs(os.path.join(CACHE_DIR, _d), exist_ok=True)

sys.path.insert(0, FP_DIR)
sys.path.insert(0, os.path.join(FP_DIR, 'mycpp', 'build'))

import numpy as np  # noqa: E402
import trimesh  # noqa: E402
import torch  # noqa: E402


def rot_angle_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def own_gpu_mib():
    """This process's GPU memory from nvidia-smi (None if not visible). Other users' jobs are excluded."""
    try:
        out = subprocess.check_output(
            ['nvidia-smi', '--query-compute-apps=pid,used_memory', '--format=csv,noheader,nounits'],
            text=True, timeout=20)
        for line in out.splitlines():
            pid, mem = [x.strip() for x in line.split(',')[:2]]
            if int(pid) == os.getpid():
                return int(mem)
    except Exception:
        return None
    return None


def load_sample(path):
    z = np.load(path, allow_pickle=True)
    return dict(rgb=z['rgb'], depth=np.nan_to_num(z['depth'].astype(np.float32), nan=0.0, posinf=0.0, neginf=0.0),
                mask=z['mask'].astype(bool), K=np.asarray(z['K'], dtype=np.float64),
                T=np.asarray(z['T_part_cam'], dtype=np.float64), part=str(z['part']), slot=int(z['slot']),
                T_cam=np.asarray(z['T_cam'], dtype=np.float64))


def _rodrigues(w):
    a = np.linalg.norm(w)
    if a < 1e-12:
        return np.eye(3)
    k = w / a; Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * Kx + (1 - np.cos(a)) * Kx @ Kx


def prior_rotation(s, mode, rng):
    """Orientation prior in the camera frame. seat: the part sits level in its pocket (world identity), the real
    prior for source and placed parts on a real cell. truth8: the true rotation perturbed 8 deg about a random axis
    (EMULATES a pipeline prior such as the grasp entry for a held part; uses truth only to build the prior)."""
    if mode == 'seat':
        return s['T_cam'][:3, :3].T
    ax = rng.normal(size=3); ax /= np.linalg.norm(ax)
    return s['T'][:3, :3] @ _rodrigues(np.radians(8) * ax)


def prior_hypotheses(R0, max_deg):
    """Rotation hypotheses within max_deg of the prior: the prior, plus rotations about 26 axis directions at
    max_deg/2 and max_deg (53 poses; FoundationPose's own grid has ~250 over the whole sphere)."""
    dirs = [np.array(v, float) for v in np.ndindex(3, 3, 3) if v != (1, 1, 1)]
    dirs = [(d - 1) / np.linalg.norm(d - 1) for d in dirs]
    out = [R0]
    for d in dirs:
        for f in (.5, 1.):
            out.append(R0 @ _rodrigues(np.radians(max_deg * f) * d))
    H = np.tile(np.eye(4), (len(out), 1, 1)); H[:, :3, :3] = out
    return H


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('npz', nargs='+', help='sample .npz files (globs allowed)')
    ap.add_argument('--out', required=True, help='output JSON path')
    ap.add_argument('--mesh_dir', default=f'{POSEBENCH}/meshes')
    ap.add_argument('--est_refine_iter', type=int, default=5)
    ap.add_argument('--prior', choices=['none', 'seat', 'truth8'], default='none',
                    help='restrict rotation hypotheses to within --prior_deg of a prior (see prior_rotation)')
    ap.add_argument('--prior_deg', type=float, default=25.)
    ap.add_argument('--warmup', action='store_true',
                    help='run one untimed register() on the first usable sample first (absorbs JIT and CUDA init)')
    args = ap.parse_args()

    files = []
    for pat in args.npz:  # resolve to absolute paths before chdir into the code tree
        files.extend(sorted(os.path.abspath(p) for p in (glob.glob(pat) or [pat])))
    args.out = os.path.abspath(args.out)
    args.mesh_dir = os.path.abspath(args.mesh_dir)

    os.chdir(FP_DIR)  # pretrained-model paths are resolved relative to the code tree
    logging.basicConfig(level=logging.WARNING)

    from estimater import FoundationPose, ScorePredictor, PoseRefinePredictor, dr, set_seed
    set_seed(0)

    scorer = ScorePredictor()
    refiner = PoseRefinePredictor()
    glctx = dr.RasterizeCudaContext()
    estimators = {}
    prior_rng = np.random.default_rng(0)

    def get_est(part, mesh):
        if part not in estimators:
            estimators[part] = FoundationPose(
                model_pts=mesh.vertices, model_normals=mesh.vertex_normals, mesh=mesh,
                scorer=scorer, refiner=refiner, debug_dir=DEBUG_DIR, debug=0, glctx=glctx)
        return estimators[part]

    def run_one(s, mesh):
        est = get_est(s['part'], mesh)
        est.poses = None  # estimater sets this only on the full path; None afterwards means fallback
        if args.prior != 'none':
            if not hasattr(est, 'full_rot_grid'):
                est.full_rot_grid = est.rot_grid
            H = prior_hypotheses(prior_rotation(s, args.prior, prior_rng), args.prior_deg)
            est.rot_grid = torch.as_tensor(H, device='cuda', dtype=torch.float)
        t0 = time.perf_counter()
        # Only rgb, depth, K and the mask go to the estimator. T is never passed in.
        pose = est.register(K=s['K'], rgb=s['rgb'], depth=s['depth'], ob_mask=s['mask'],
                            iteration=args.est_refine_iter)
        torch.cuda.synchronize()
        return pose, time.perf_counter() - t0, est.poses is None

    if args.warmup:
        for f in files:
            try:
                s = load_sample(f)
                if s['mask'].sum() == 0:
                    continue
                mesh = trimesh.load(os.path.join(args.mesh_dir, f"{s['part']}.obj"), force='mesh')
                _, _, fallback = run_one(s, mesh)
                if fallback:
                    continue
                print(f'warmup done on {f}', file=sys.stderr)
                break
            except Exception as e:  # warm-up is best effort
                print(f'warmup failed on {f}: {e!r}', file=sys.stderr)

    rows = []
    for f in files:
        cam = 'head' if 'head' in os.path.basename(f) else 'wrist'
        row = dict(file=f, part=None, cam=cam, slot=None, err_mm=None, err_deg=None,
                   runtime_s=None, peak_gpu_alloc_mb=None, gpu_proc_mib=None, error=None)
        try:
            s = load_sample(f)
            row.update(part=s['part'], slot=s['slot'])
            if s['mask'].sum() == 0:
                row['error'] = 'empty mask'
            else:
                mesh_path = os.path.join(args.mesh_dir, f"{s['part']}.obj")
                if not os.path.exists(mesh_path):
                    row['error'] = f'missing mesh {mesh_path}'
                else:
                    mesh = trimesh.load(mesh_path, force='mesh')
                    get_est(s['part'], mesh)  # build before the peak-memory reset so construction is not counted
                    torch.cuda.reset_peak_memory_stats()
                    pose, dt, fallback = run_one(s, mesh)
                    row['runtime_s'] = round(dt, 3)
                    row['peak_gpu_alloc_mb'] = round(torch.cuda.max_memory_allocated() / 2**20, 1)
                    row['gpu_proc_mib'] = own_gpu_mib()
                    pose = np.asarray(pose, dtype=np.float64).reshape(4, 4)
                    if fallback:
                        row['error'] = 'estimator fallback (too few valid depth px in mask)'
                    elif not np.isfinite(pose).all():
                        row['error'] = 'non-finite pose'
                    elif not np.isfinite(s['T']).all():
                        row['error'] = 'non-finite ground-truth T_part_cam'
                    else:
                        T = s['T']
                        row['err_mm'] = round(float(np.linalg.norm(pose[:3, 3] - T[:3, 3]) * 1000), 2)
                        row['err_deg'] = round(rot_angle_deg(pose[:3, :3].T @ T[:3, :3]), 2)
        except Exception as e:  # one bad sample must not lose the rest of the run
            row['error'] = f'{type(e).__name__}: {e}'
        rows.append(row)
        print(json.dumps(row), file=sys.stderr)
        tmp_out = args.out + '.tmp'  # write-then-rename so an interrupted run never leaves truncated JSON
        with open(tmp_out, 'w') as fh:
            json.dump(rows, fh, indent=1, allow_nan=False)
        os.replace(tmp_out, args.out)

    peaks = [r['gpu_proc_mib'] for r in rows if r['gpu_proc_mib'] is not None]
    print(f'wrote {len(rows)} rows to {args.out}; max per-sample process GPU (nvidia-smi) '
          f'{max(peaks) if peaks else None} MiB; torch peak reserved '
          f'{torch.cuda.max_memory_reserved() / 2**20:.0f} MiB', file=sys.stderr)


if __name__ == '__main__':
    main()
