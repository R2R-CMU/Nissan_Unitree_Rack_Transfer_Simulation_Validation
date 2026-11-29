"""Run the declared upper-rack starts with the unchanged stock-pilot-am controller."""
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from sim_kitting.fullstack.onboard_campaign import frozen_revision, scene_seed
from sim_kitting.fullstack.onboard_trials import HERE, fingerprints

study = Path(__file__).resolve().parent
protocol = json.loads((study / 'protocol.json').read_text())
archive = HERE / 'results/onboard'
lease = Path.home() / '.cache/reel-to-real/onboard-gpu/1'
interactive = Path.home() / '.cache/reel-to-real/interactive-orders'
os.environ.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MUJOCO_GL='egl')


def team_busy():
    state = json.loads((archive / '.station.json').read_text())
    return state.get('status') in ('queued', 'running', 'rendering') or any(
        time.time() - marker.stat().st_mtime < 120 for marker in interactive.glob('*.live')
    )


audit = json.loads((HERE / 'results/onboard-audit.json').read_text())
assert audit['passed'] and audit['source_hashes'] == fingerprints()
frozen_revision(archive, protocol['cohort'])
for spec in protocol['orders']:
    source, seed = spec['source'], spec['seed']
    assert seed == scene_seed(protocol['seed_block'], source)
    name = f"stock-pilot-am-{seed}-head-rgbd-s{source:02d}"
    folder = archive / name
    if (folder / 'onboard-score.json').exists():
        continue
    while True:
        if not team_busy():
            with lease.open('a') as lock:
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    pass
                else:
                    if not team_busy():
                        print('Starting', name, flush=True)
                        subprocess.run([sys.executable, '-u', '-m',
                            'sim_kitting.fullstack.onboard_trials', str(folder), '--source', str(source),
                            '--seed', str(seed), '--cohort', protocol['cohort'], '--profile', protocol['profile']],
                            check=True, pass_fds=(lock.fileno(),))
                        break
        time.sleep(2)
    print('Scored', name, flush=True)
