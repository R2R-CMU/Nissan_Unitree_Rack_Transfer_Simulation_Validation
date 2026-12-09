"""Shared paths, family table, entry checks and fork helpers for the newpart workflow.

Run every newpart script as:  /home/r2r/.local/share/r2r-grasp-lib/venv/bin/python -I -B <script>
(-I keeps this directory off sys.path, so nothing here shadows a stdlib module such as `select`.)
Only files under newpart/out/ and newly created fork directories are written. Fork creation is done by
build_library_fork.py and make_screen.py with --create; cleanup is `np_common.py cleanup` (np-dry names only).
"""
import json, os, re, shutil, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
R2R = '/home/r2r/.local/share/r2r-grasp-lib'
GEN = f'{R2R}/generator'
GENLIB = f'{R2R}/genlib'
REEL = '/home/r2r/.local/share/reel-to-real'
RESULTS = f'{REEL}/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
# Pipeline interpreter of the fork tree (has cv2 + mujoco). Used only to import part_library and call set_override.
PIPE_PY = f'{REEL}/latency-g7xzu7oS/venv/bin/python'
CPU_PY = f'{R2R}/venv/bin/python'
OUT = os.path.join(HERE, 'out')
MANIFEST = os.path.join(OUT, 'created_forks.json')
FORK_PREFIX = 'onboard-frozen-stock-genlib-'
BASE_DEFAULT = 'hatch-hj'
SETTINGS_REL = 'sim_kitting/fullstack/onboard-settings.json'
PART_LIB_PKG = 'sim_kitting.fullstack.part_library'

DEX3_THUMB1_MIN = -1.047      # hand_shut[1] lower limit (generator pinch entries carry -1.24)
MAX_PICK_M = 0.06             # set_override: norm(pick_offset) <= .06
SCREEN_SEEDS = (621, 622, 623)
LANE_TAG = 'head-wrist-rgbd-lane'

# family -> generator output, pipeline key, fork-name letter, and feasibility cells (None = no feasibility model)
FAMILIES = {
    'pillar': dict(gen='gen_pillar.json', key='lh_upper_b_pillar', letter='p', cells=[2, 5, 8, 11, 14]),
    'back_door': dict(gen='gen_back_door.json', key='back_door_finisher', letter='b', cells=[1, 4, 7, 10, 13]),
    'hatch': dict(gen='gen_hatch.json', key='upper_hatch_finisher', letter='h', cells=None),
}
# Source cells with a recorded control run (a measured dock) in generator/feasibility/feasibility.py CONTROL_RUNS.
DOCK_CELLS = {'pillar': [5, 8, 14], 'back_door': [4, 7, 13]}


NAME_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9._-]*$')


def check_name(name):
    """Fork suffixes are plain names: no slashes, no '..', so a fork can only be created under reel-to-real."""
    if not NAME_RE.match(name) or '..' in name:
        raise SystemExit(f'bad fork name {name!r}: use letters, digits, dot, underscore, dash')
    return name


def log(msg):
    print(msg, flush=True)


def load_json(path):
    with open(path) as f:
        return json.load(f)


def write_json(path, obj):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        json.dump(obj, f, indent=1)
    return path


def check_entry(e):
    """Pure-python subset of part_library.set_override checks. Returns a list of violations (empty = ok)."""
    import numpy as np
    bad = []
    try:
        p = np.asarray(e['pick_offset'], float); W = np.asarray(e['wrist'], float); hs = np.asarray(e['hand_shut'], float)
    except (KeyError, TypeError, ValueError) as ex:
        return [f'missing or non-numeric field: {ex}']
    if p.shape != (3,) or W.shape != (3, 3) or hs.shape != (7,):
        bad.append('wrong shapes')
        return bad
    if not (np.isfinite(p).all() and np.isfinite(W).all() and np.isfinite(hs).all()):
        bad.append('not finite')
    if np.abs(W.T @ W - np.eye(3)).max() > 1e-3 or np.linalg.det(W) <= 0:
        bad.append('wrist is not a rotation')
    if np.linalg.norm(p) > MAX_PICK_M:
        bad.append(f'pick_offset norm {np.linalg.norm(p):.4f} > {MAX_PICK_M}')
    fg = e.get('finger_gain', None)
    if fg is not None and not (type(fg) in (int, float) and 0 < fg < 5):
        bad.append(f'finger_gain {fg} not in (0,5)')
    return bad


def clamp_entry(e):
    """Return (entry, clamped_flag). Clamps only hand_shut[1] (Dex3 thumb_1) to its lower limit."""
    e = dict(e)
    hs = [float(x) for x in e['hand_shut']]
    clamped = hs[1] < DEX3_THUMB1_MIN
    hs[1] = max(hs[1], DEX3_THUMB1_MIN)
    e['hand_shut'] = hs
    e['pick_offset'] = [float(x) for x in e['pick_offset']]
    e['wrist'] = [[float(x) for x in row] for row in e['wrist']]
    return e, clamped


def override_check(snippet, fork_root):
    """Call the real part_library.set_override of the fork at fork_root in a subprocess (pipeline venv, -I -B).
    Nothing is written: -B stops bytecode caches, and the subprocess only reads the fork's code."""
    code = ("import sys, json, importlib\n"
            "sys.path.insert(0, sys.argv[1])\n"
            f"pl = importlib.import_module('{PART_LIB_PKG}')\n"
            "pl.set_override(json.loads(sys.stdin.read()))\n"
            "print('OK', {k: len(v) for k, v in pl.OVERRIDE.items()})\n")
    r = subprocess.run(['nice', '-n', '10', PIPE_PY, '-I', '-B', '-c', code, fork_root], input=json.dumps(snippet),
                       capture_output=True, text=True)
    if r.returncode != 0:
        raise ValueError('set_override rejected the snippet: ' + (r.stderr.strip().splitlines() or ['?'])[-1])
    return r.stdout.strip()


VERIFY_CODE = """import sys, json, importlib
sys.path.insert(0, sys.argv[1])
pl = importlib.import_module('%s')
s = json.load(open(sys.argv[2]))
pl.set_override(s.get('library_override') or {})
out = {'override_keys': {k: len(v) for k, v in pl.OVERRIDE.items()}, 'entries': {}}
for fam in sorted(pl.LIBRARY):
    for slot in range(1, 16):
        out['entries'].setdefault(fam, {})[slot] = [
            dict(cells=None if e.get('cells') is None else list(e['cells']),
                 pick_offset_mm=[round(1000 * float(x), 1) for x in e['pick_offset']],
                 finger_gain=e.get('finger_gain'), pose_entry=bool(e.get('pose_entry', False)))
            for e in pl.entries(fam, slot)]
print(json.dumps(out))
""" % PART_LIB_PKG


def verify_fork(root):
    """Read the fork's onboard-settings.json FROM DISK, call its own part_library.set_override, and return
    {'override_keys', 'entries': {family: {slot: [entry...]}}} (entries includes the shipped fallback last)."""
    settings = os.path.join(root, SETTINGS_REL)
    r = subprocess.run(['nice', '-n', '10', PIPE_PY, '-I', '-B', '-c', VERIFY_CODE, root, settings],
                       capture_output=True, text=True)
    if r.returncode != 0:
        raise ValueError('set_override of ' + root + ' rejected the settings on disk: '
                         + (r.stderr.strip().splitlines() or ['?'])[-1])
    return json.loads(r.stdout)


def fork_root(name):
    return os.path.join(REEL, FORK_PREFIX + name)


def base_root(base):
    return fork_root(base)


def fork_entries(name, key):
    """Entries in a fork's onboard-settings.json library_override[key] (dict or list) as a list."""
    s = load_json(os.path.join(fork_root(name), SETTINGS_REL))
    lo = s.get('library_override') or {}
    v = lo.get(key)
    if v is None:
        return []
    return v if isinstance(v, list) else [v]


def manifest_add(path, created_by):
    m = load_json(MANIFEST) if os.path.exists(MANIFEST) else []
    m.append(dict(path=path, created_by=created_by, time=time.strftime('%Y-%m-%d %H:%M:%S')))
    write_json(MANIFEST, m)


def cleanup(manifest=MANIFEST):
    """Delete only fork directories listed in the manifest whose names contain np-dry. Nothing else is touched."""
    if not os.path.exists(manifest):
        log('no manifest, nothing to delete'); return
    keep = []
    for rec in load_json(manifest):
        p = os.path.realpath(rec['path'])
        base = os.path.basename(p)
        ok = (os.path.dirname(p) == os.path.realpath(REEL) and base.startswith(FORK_PREFIX + 'np-dry-'))
        if not ok:
            log(f'refusing to delete (not an np-dry fork under reel-to-real): {rec["path"]}')
            keep.append(rec); continue
        if os.path.isdir(p):
            shutil.rmtree(p)
            log(f'deleted {p}')
        else:
            log(f'already gone: {p}')
    write_json(manifest, keep)


if __name__ == '__main__':
    if len(sys.argv) == 2 and sys.argv[1] == 'cleanup':
        cleanup()
    elif len(sys.argv) == 3 and sys.argv[1] == 'verify':
        print(json.dumps(verify_fork(fork_root(sys.argv[2])), indent=1))
    else:
        print('usage: np_common.py cleanup                 (deletes np-dry forks listed in out/created_forks.json)\n'
              '       np_common.py verify <fork-suffix>    (set_override of the fork read from its settings on disk)')
