"""Local paths for the S0 bench, read from environment variables or from an untracked file.

Lookup order for a key KEY: environment variable S0_KEY, then the JSON file s0_paths.local.json at the repository root
(ignored by git). A sample with placeholders is in s0_paths.sample.json. A missing key raises, so no run starts with a
guessed path. The input files are identified by their sha256 in the registration, not by their location here.
"""
import json
import os
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
LOCAL_FILE = REPO / 's0_paths.local.json'
KEYS = ('ROOT', 'DATA', 'CHAIN', 'START_TRAJ', 'LIBRARY', 'WEIGHTS', 'STILL_ROUTE', 'TIMED_ROUTE', 'RUNTIME_HOME', 'SHARED_HOME')


def get(key):
    if key not in KEYS:
        raise KeyError('unknown S0 path key %r' % key)
    env = os.environ.get('S0_' + key)
    if env:
        return env
    if LOCAL_FILE.exists():
        data = json.loads(LOCAL_FILE.read_text())
        if key in data:
            return data[key]
    raise RuntimeError('S0 path %s is not set: set S0_%s or add it to s0_paths.local.json' % (key, key))
