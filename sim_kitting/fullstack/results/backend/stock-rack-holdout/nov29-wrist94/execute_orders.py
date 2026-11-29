"""Run only the three new, predeclared wrist cases, yielding the GPU lease to live orders."""
import json
import os
from pathlib import Path
import fcntl
import subprocess
import sys
import time

study = Path(__file__).resolve().parent
spec = json.loads((study / 'protocol.json').read_text())
mount_control = '--mount' in sys.argv
mount = json.loads((study / 'mount-control.json').read_text()) if mount_control else None
base = Path.home() / '.local/share/reel-to-real' / (mount['frozen_tree'] if mount_control else 'onboard-frozen-stock-tags94-ba')
cohort = mount['cohort'] if mount_control else spec['cohort']
runs = base / 'sim_kitting/fullstack/results/onboard'
lease = Path.home() / '.cache/reel-to-real/onboard-gpu/0'
env = {**os.environ, 'PYTHONPATH': str(base), 'MUJOCO_GL': 'egl', 'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}

def run(arguments):
    subprocess.run([str(base / 'venv/bin/python'), '-u', *arguments], cwd=base, env=env, check=True)

def leased(arguments):
    while True:
        with lease.open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                pass
            else:
                if json.loads((runs / '.station.json').read_text())['status'] not in ('queued','running','rendering'):
                    run(arguments)
                    return
        time.sleep(2)

if not (base/'sim_kitting/fullstack/results/onboard-audit.json').is_file():
    leased(['-m', 'sim_kitting.fullstack.onboard_qualification'])
run(['-c',f'from sim_kitting.fullstack.onboard_campaign import frozen_revision;from sim_kitting.fullstack.onboard_trials import HERE;frozen_revision(HERE/"results/onboard",{cohort!r})'])
for source, seed in spec['orders']:
    profile = spec['arms'][0 if mount_control else 1]
    trial = runs / f"{cohort}-{seed}-{profile}-s{source:02d}"
    if not (trial / 'onboard-score.json').exists():
        print('Running', trial.name, flush=True)
        leased(['-m', 'sim_kitting.fullstack.onboard_trials', str(trial), '--source', str(source), '--seed', str(seed), '--profile', profile, '--cohort', cohort])
    if not (trial / 'sensor-replay.json').exists():
        run(['-m', 'sim_kitting.fullstack.onboard_replay', str(trial)])
    replay = json.loads((trial / 'sensor-replay.json').read_text())
    assert replay['passed'] and replay['max_command_delta'] == 0
