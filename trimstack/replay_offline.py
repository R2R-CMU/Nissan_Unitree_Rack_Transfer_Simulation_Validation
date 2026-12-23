"""Offline replay of recorded runs (development). Outside the web server, one process at a time.

Renders the station camera views from a run's trajectory.npz (the recorded 25 Hz simulator states) into a separate
replay store. The run folder is read only, and the replay root must not be a run store or overlap one.
Output layout mirrors a run's movies: <REPLAY_ROOT>/<run id>/movies/<view>.mp4 and <run id>/movies.json, with
source_folder naming the exact run it was rendered from, so the station never shows it for another copy of the run.

  cd <worktree> && MUJOCO_GL=egl <runtime python> -B -m trimstack.replay_offline --store DIR [--store DIR ...] [--run ID ...] [--all]
"""
import argparse
import fcntl
import json
import os
import shutil
import subprocess
import time
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')   # headless MuJoCo, set before any mujoco import
REPLAY_ROOT = Path(os.environ.get('TRIM_REPLAY_DIR') or Path.home() / 'nissan-dec-replays')
LABEL = 'Replay rendered from the recorded states'
MIN_FREE_BYTES = 20 * 10**9       # render only when at least 20 GB is free on the replay store
WIDTH = 768                       # same frame size and encoder settings as replay.render (25 Hz, libx264 veryfast crf 17)
ACTIVE = ('starting', 'running', 'paused')


def _real(p):
    return Path(p).resolve()


def known_stores(extra=()):
    """Every run store the station reads or writes: the primary store and the development stores from the environment."""
    primary = os.environ.get('TRIM_RUNS') or str(Path.home() / 'nissan-dec-runs')
    dev = [p for p in os.environ.get('TRIM_EXTRA_RUNS', '').split(os.pathsep) if p.strip()]
    return [primary] + dev + list(extra)


def _is_our_replay(folder):
    """A folder we may delete: a replay (movies.json with our label and a source) and no run files."""
    folder = Path(folder)
    if folder.is_symlink() or not folder.is_dir():
        return False
    if any((folder / n).exists() for n in ('state.json', 'config.json', 'trajectory.npz', 'scene.xml')):
        return False
    try:
        meta = json.loads((folder / 'movies.json').read_text())
    except (OSError, ValueError):
        return False
    return isinstance(meta, dict) and meta.get('label') == LABEL and isinstance(meta.get('source_folder'), str)


def check_root(root, stores):
    """Refuse a replay root that is, contains or lies inside any run store (it must never touch a run folder)."""
    r = _real(root)
    for s in stores:
        s = _real(s)
        if r == s or r.is_relative_to(s) or s.is_relative_to(r):
            raise ValueError('replay root must not be a run store or overlap one: ' + str(root))


def done(folder, root=None):
    """True when a replay of exactly this run folder is in the replay store."""
    p = Path(root or REPLAY_ROOT) / Path(folder).name / 'movies.json'
    try:
        return p.is_file() and json.loads(p.read_text()).get('source_folder') == str(_real(folder))
    except (OSError, ValueError, TypeError, AttributeError):
        return False


def _is_our_partial(folder):
    """A stale partial from an earlier render: a folder holding only our movies output, no run files."""
    folder = Path(folder)
    if folder.is_symlink() or not folder.is_dir():
        return False
    if any((folder / n).exists() for n in ('state.json', 'config.json', 'trajectory.npz', 'scene.xml')):
        return False
    return {p.name for p in folder.iterdir()} <= {'movies', 'movies.json'}


def render_run(folder, root=None, width=WIDTH, loss_at_s=None):
    """Render one run folder into root/<run id>. Returns the movies.json dict. Never writes into the run folder."""
    import mujoco as mj
    import numpy as np
    from .engine import model
    from .job import sha
    from .replay import CAMERAS, view
    folder = Path(folder)
    root = Path(root or REPLAY_ROOT)
    check_root(root, known_stores([folder.parent]))
    if done(folder, root):
        return json.loads((root / folder.name / 'movies.json').read_text())
    out = root / folder.name
    if out.exists() or out.is_symlink():
        if not _is_our_replay(out):
            raise ValueError('replay target exists and is not a replay of ours: ' + str(out))
        try:
            other = json.loads((out / 'movies.json').read_text()).get('source_folder')
        except (OSError, ValueError):
            other = None
        if other != str(_real(folder)):
            # One replay per run id: never replace a replay of another copy of the run (refused, reported).
            raise ValueError('a replay of another run with this id exists: ' + str(out))
    if shutil.disk_usage(root if root.exists() else root.parent).free < MIN_FREE_BYTES:
        raise OSError('Less than 20 GB free: not rendering')
    started = time.monotonic()
    m = model((folder / 'scene.xml').read_text())
    d = mj.MjData(m)
    with np.load(folder / 'trajectory.npz', allow_pickle=False) as a:
        q, t, fps = a['qpos'], a['time'], int(a['fps'])
    assert q.shape == (len(t), m.nq) and np.isfinite(q).all()
    assert np.max(np.abs(t - np.arange(len(q)) / fps)) < .001
    h = width * 9 // 16
    partial = root / (folder.name + '.partial')
    if partial.exists() or partial.is_symlink():
        if not _is_our_partial(partial):
            raise ValueError('partial target is not ours: ' + str(partial))
        shutil.rmtree(partial)
    views = tuple(CAMERAS)
    procs = {}
    try:
        movies = partial / 'movies'
        movies.mkdir(parents=True)
        for name in views:
            args = ['ffmpeg', '-loglevel', 'error', '-nostdin', '-y', '-f', 'rawvideo', '-framerate', str(fps),
                    '-pix_fmt', 'rgb24', '-s', f'{width}x{h}', '-i', 'pipe:0', '-an', '-threads', '1', '-c:v', 'libx264',
                    '-preset', 'veryfast', '-crf', '17', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(movies / (name + '.mp4'))]
            procs[name] = subprocess.Popen(args, stdin=subprocess.PIPE)
        with mj.Renderer(m, height=h, width=width, max_geom=max(5200, m.ngeom + 250)) as renderer:
            for i, pose in enumerate(q):
                d.qpos[:] = pose
                d.time = t[i]
                mj.mj_forward(m, d)
                for name, p in procs.items():
                    p.stdin.write(view(renderer, m, d, name).tobytes())
        for p in procs.values():
            p.stdin.close()
        for name, p in procs.items():
            if p.returncode:
                raise ValueError('Encoding failed: ' + name)
            frames = subprocess.check_output(['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries', 'stream=nb_frames',
                                              '-of', 'csv=p=0', str(movies / (name + '.mp4'))])
            if int(frames) != len(q):
                raise ValueError('Truncated video: ' + name)
        stats = dict(fps=fps, frames=len(q), duration=len(q) / fps, width=width, height=h, label=LABEL,
                     source='rendered from trajectory.npz', source_folder=str(_real(folder)), loss_at_s=loss_at_s,
                     encoding_s=round(time.monotonic() - started, 3), trajectory_sha256=sha(folder / 'trajectory.npz'),
                     views={v: sha(movies / (v + '.mp4')) for v in views})
        (partial / 'movies.json').write_text(json.dumps(stats, indent=1, allow_nan=False))
        if out.exists() or out.is_symlink():
            shutil.rmtree(out)   # an old replay of this run only (checked above by _is_our_replay and source_folder)
        partial.rename(out)
        return stats
    except BaseException:
        for p in procs.values():
            try:
                p.stdin.close()
            except (BrokenPipeError, OSError, ValueError):
                pass
            p.wait()
        shutil.rmtree(partial, ignore_errors=True)
        raise


def candidates(stores):
    """Finished run folders with a recorded trajectory and no movies of their own, newest first."""
    found = []
    for store in stores:
        for f in Path(store).glob('*/trajectory.npz'):
            folder = f.parent
            try:
                state = json.loads((folder / 'state.json').read_text())
            except (OSError, ValueError):
                continue
            if state.get('state') in ACTIVE or not (folder / 'scene.xml').is_file() or (folder / 'movies.json').is_file():
                continue
            found.append((state.get('start') or '', folder))
    return [f for _, f in sorted(found, key=lambda x: x[0], reverse=True)]


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument('--store', action='append', default=[])
    p.add_argument('--run', action='append', default=[])
    p.add_argument('--all', action='store_true', help='every new run of the given stores')
    a = p.parse_args(argv)
    from .transfer_view import part_loss
    check_root(REPLAY_ROOT, known_stores(a.store))
    REPLAY_ROOT.mkdir(parents=True, exist_ok=True)
    with (REPLAY_ROOT / '.render.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            raise SystemExit('another replay process holds the replay store lock')
        folders = []
        for run in a.run:
            hit = [Path(s) / run for s in a.store if (Path(s) / run / 'trajectory.npz').is_file()]
            if not hit:
                raise SystemExit('run not found in the given stores: ' + run)
            state = json.loads((hit[0] / 'state.json').read_text())
            if state.get('state') in ACTIVE:
                raise SystemExit('run is not finished: ' + run)
            folders.append(hit[0])
        if a.all:
            folders += [f for f in candidates(a.store) if f not in folders]
        failures = []
        for folder in folders:
            if done(folder):
                print('skip (already rendered)', folder.name, flush=True)
                continue
            try:
                state = json.loads((folder / 'state.json').read_text())
                stats = render_run(folder, loss_at_s=part_loss(folder, state)['lost_at_s'])
                print('rendered', folder.name, stats['frames'], 'frames', stats['encoding_s'], 's', flush=True)
            except Exception as exc:
                print('failed', folder.name, type(exc).__name__, str(exc)[:200], flush=True)
                failures.append(folder.name)
    if failures:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
