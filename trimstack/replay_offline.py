"""Offline replay of recorded runs (development). Outside the web server, one process, sequential.

Renders the station camera views from a run's trajectory.npz (the recorded 25 Hz simulator states, the same
states the run recorded) into a separate replay store. The run folder is read only: nothing is written there.
Output layout mirrors a run's movies: <REPLAY_ROOT>/<run id>/movies/<view>.mp4 and <run id>/movies.json, so the
station player works unchanged. The label says the video is rendered, not recorded.

  <runtime python> -I -m trimstack.replay_offline --store DIR [--store DIR ...] [--run ID ...] [--all]
"""
import argparse, json, os, shutil, subprocess, sys, time
from pathlib import Path

REPLAY_ROOT = Path(os.environ.get('TRIM_REPLAY_DIR') or Path.home() / 'nissan-dec-replays')
LABEL = 'Replay rendered from the recorded states'
MIN_FREE_BYTES = 20 * 10**9       # render only when at least 20 GB is free on the replay store
WIDTH = 768                       # same frame size and encoder settings as replay.render (25 Hz, libx264 veryfast crf 17)


def done(run_id, root=None):
    return (Path(root or REPLAY_ROOT) / run_id / 'movies.json').is_file()


def render_run(folder, root=None, width=WIDTH, loss_at_s=None):
    """Render one run folder into root/<run id>. Returns the movies.json dict. Read only on the run folder."""
    import mujoco as mj
    import numpy as np
    from .engine import model
    from .job import sha
    from .replay import CAMERAS, view
    folder = Path(folder)
    root = Path(root or REPLAY_ROOT)
    out = root / folder.name
    if done(folder.name, root):
        return json.loads((out / 'movies.json').read_text())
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
    partial = out.with_name(out.name + '.partial')
    if partial.exists():
        shutil.rmtree(partial)
    movies = partial / 'movies'
    movies.mkdir(parents=True)
    views = tuple(CAMERAS)
    procs = {}
    try:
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
    finally:
        for p in procs.values():
            try:
                p.stdin.close()
            except BrokenPipeError:
                pass
        for p in procs.values():
            p.wait()
    for name, p in procs.items():
        if p.returncode:
            raise ValueError('Encoding failed: ' + name)
        frames = subprocess.check_output(['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries', 'stream=nb_frames',
                                          '-of', 'csv=p=0', str(movies / (name + '.mp4'))])
        if int(frames) != len(q):
            raise ValueError('Truncated video: ' + name)
    stats = dict(fps=fps, frames=len(q), duration=len(q) / fps, width=width, height=h, label=LABEL, source='rendered from trajectory.npz',
                 loss_at_s=loss_at_s, encoding_s=round(time.monotonic() - started, 3),
                 trajectory_sha256=sha(folder / 'trajectory.npz'), views={v: sha(movies / (v + '.mp4')) for v in views})
    (partial / 'movies.json').write_text(json.dumps(stats, indent=1, allow_nan=False))
    if out.exists():
        shutil.rmtree(out)
    partial.rename(out)
    return stats


def candidates(stores):
    """Run folders of the given stores with a recorded trajectory, finished (not running), newest first."""
    found = []
    for store in stores:
        for f in Path(store).glob('*/trajectory.npz'):
            folder = f.parent
            try:
                state = json.loads((folder / 'state.json').read_text())
            except (OSError, ValueError):
                continue
            if state.get('state') in ('starting', 'running', 'paused') or not (folder / 'scene.xml').is_file():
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
    folders = []
    for run in a.run:
        hit = [Path(s) / run for s in a.store if (Path(s) / run / 'trajectory.npz').is_file()]
        if not hit:
            raise SystemExit('run not found in the given stores: ' + run)
        folders.append(hit[0])
    if a.all:
        folders += [f for f in candidates(a.store) if f not in folders]
    failures = []
    for folder in folders:
        if done(folder.name):
            print('skip (already rendered)', folder.name, flush=True)
            continue
        try:
            state = json.loads((folder / 'state.json').read_text())
            loss = part_loss(folder, state)
            stats = render_run(folder, loss_at_s=loss['lost_at_s'])
            print('rendered', folder.name, stats['frames'], 'frames', stats['encoding_s'], 's', flush=True)
        except Exception as exc:
            print('failed', folder.name, type(exc).__name__, str(exc)[:200], flush=True)
            failures.append(folder.name)
    if failures:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
