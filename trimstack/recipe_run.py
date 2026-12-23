"""Launch one run of a versioned recipe (launcher only; the engine is unchanged).

usage: python -B -I trimstack/recipe_run.py RECIPE ARM SEED RUN_ID --libraries DIR --calibration FILE
The environment and the arguments come from the recipe file (recipe.environment, recipe.launch_args). The store is
the TRIM_RUNS already set by the caller (a fresh folder, never reused). TRIM_DEST_LOG is set to the run's own folder.
Writes <RUN_ID>.launch.json next to the run folder (the engine creates the folder itself) with the revision, recipe hash and arm.
"""
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(REPO))
from trimstack import recipe as RC  # noqa: E402


def main(argv):
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('recipe')
    ap.add_argument('arm')
    ap.add_argument('seed', type=int)
    ap.add_argument('run_id')
    ap.add_argument('--libraries', required=True)
    ap.add_argument('--calibration', required=True)
    a = ap.parse_args(argv)
    recipe_path = RC.RECIPES / a.recipe if not Path(a.recipe).exists() else Path(a.recipe)
    recipe = RC.load(recipe_path)
    store = Path(os.environ['TRIM_RUNS']).resolve()
    folder = store / a.run_id
    if folder.exists():
        raise SystemExit('run folder exists; never overwrite: ' + a.run_id)
    env = dict(os.environ)
    env.update(RC.environment(recipe, a.arm))
    env['TRIM_DEST_LOG'] = str(folder / 'dest_log.json')
    args = RC.launch_args(recipe, a.arm) + ['--seed', str(a.seed), '--id', a.run_id, '--inhand-calibration', a.calibration]
    lib_src = Path(a.libraries)
    (store / 'libraries').mkdir(parents=True, exist_ok=True)
    for f in lib_src.glob('*.json'):
        dst = store / 'libraries' / f.name
        if not dst.exists():
            dst.write_bytes(f.read_bytes())
    rev = subprocess.run(['git', '-C', str(REPO), 'rev-parse', 'HEAD'], capture_output=True, text=True).stdout.strip()
    (store / (a.run_id + '.launch.json')).write_text(json.dumps(dict(
        revision=rev, recipe=recipe_path.name, recipe_sha256=hashlib.sha256(recipe_path.read_bytes()).hexdigest(),
        arm=a.arm, seed=a.seed, run_id=a.run_id, args=args, calibration_sha256_prefix=hashlib.sha256(
            Path(a.calibration).read_bytes()).hexdigest()[:20]), indent=1))
    code = ("import sys,runpy;sys.path.insert(0,%r);sys.argv=['trimstack.engine']+sys.argv[1:];"
            "runpy.run_module('trimstack.engine',run_name='__main__',alter_sys=True)") % str(REPO)
    rc = subprocess.run([sys.executable, '-B', '-I', '-c', code] + args, env=env, cwd=str(REPO)).returncode
    print('exit', rc)
    return rc


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
