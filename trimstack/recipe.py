"""Versioned run recipes (record and launch only). A recipe is a JSON file under validation/december/recipes.

environment(recipe, arm, dock_x): the TRIM_* environment of one arm (strings). Unknown arm names are refused.
launch_args(recipe, arm): the engine arguments of one arm, including --left-rest (0.4 or off).
arm_setting(recipe, arm): the left_rest value of an arm (0.4 or None).
"""
import json
from pathlib import Path

RECIPES = Path(__file__).resolve().parent.parent / 'validation' / 'december' / 'recipes'


def load(name_or_path):
    p = Path(name_or_path)
    if not p.is_absolute() and not p.exists():
        p = RECIPES / name_or_path
    return json.loads(p.read_text())


def _arm(recipe, arm):
    arms = recipe['launch']['arms']
    if arm not in arms:
        raise ValueError('unknown arm %r (recipe arms: %s)' % (arm, ', '.join(sorted(arms))))
    return arms[arm]


def environment(recipe, arm, dock_x=None):
    _arm(recipe, arm)
    env = {k: str(v) for k, v in recipe['env'].items()}
    env['TRIM_INSERT_X'] = str(recipe['dock_x']['value'] if dock_x is None else dock_x)
    return env


def arm_setting(recipe, arm):
    """left_rest value of an arm: 0.4 or None (off)."""
    return _arm(recipe, arm)['left_rest']


def launch_args(recipe, arm):
    _arm(recipe, arm)
    return list(recipe['launch']['args']) + list(recipe['launch']['args_by_arm'][arm])


def check_record(recipe, arm, config):
    """Mismatches between a run's recorded config (config.json) and its recipe arm. Empty list = same settings."""
    problems = []
    want = environment(recipe, arm)
    rec_env = config.get('environment')
    if rec_env is None:
        return ['no settings record in config.json']
    for k, v in want.items():
        if k == 'TRIM_INSERT_X' or k in ('MUJOCO_GL', 'OMP_NUM_THREADS'):
            continue
        got = rec_env.get(k, '<absent>')
        if isinstance(got, dict):
            continue                      # path role only (store, root, weights): checked by the launcher
        if str(got) != v:
            problems.append('%s: recipe %s, record %s' % (k, v, got))
    if config.get('left_rest') != arm_setting(recipe, arm):
        problems.append('left_rest: recipe %r, record %r' % (arm_setting(recipe, arm), config.get('left_rest')))
    return problems
