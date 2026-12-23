"""Settings record for engine runs (record only: nothing here feeds the simulation).

environment(): every TRIM_* variable that is set, sorted by name. A value that looks like a path is replaced by a role
(the variable name) so two stores compare equal; a name with KEY, TOKEN, SECRET or PASS in it is redacted.
dest_effective(dest, nav): the destination settings as the live objects hold them after setup (window, band, retries,
gains, experiment flags), read back from the objects, not re-parsed from the environment.
compare(a, b): two records are the same only when both exist and every key matches. A missing record is unknown.
"""
import os

SECRET_WORDS = ('KEY', 'TOKEN', 'SECRET', 'PASS')
EXTRA_NAMES = ('MUJOCO_GL', 'OMP_NUM_THREADS')
PREFIXES = ('TRIM_', 'NAV3_')
# Variables whose value is a path even when it is a bare name (job.py resolves relative paths).
PATH_NAMES = ('TRIM_RUNS', 'TRIM_ROOT', 'TRIM_MODELS', 'TRIM_HOLD_RUN', 'TRIM_CANDIDATE_LIB', 'TRIM_TEST_LIB',
              'TRIM_TEST_LIBRARY', 'TRIM_INSERT_LIB', 'TRIM_CHAR', 'TRIM_BLENDER')
MISSING = object()
ABSENT = '<absent>'
# Path values whose CONTENT is digested (weights, libraries, model files). A store folder is never digested (it differs per run).
DIGEST_NAMES = ('TRIM_MODELS', 'TRIM_CANDIDATE_LIB', 'TRIM_TEST_LIB', 'TRIM_TEST_LIBRARY', 'TRIM_INSERT_LIB', 'TRIM_HOLD_RUN', 'TRIM_BLENDER')
DIGEST_FILE_MAX = 64 * 1024 * 1024
IGNORE_CONFIG = ('seed', 'label', 'revision', 'source', 'order', 'store')


def _is_number(value):
    try:
        float(value)
        return True
    except ValueError:
        return False


def _is_path(name, value):
    if name in PATH_NAMES or name.endswith('_LOG') or name.endswith('_LIB'):
        return True
    if _is_number(value) or value in ('0', '1', ''):
        return False
    return '/' in value or value in ('.', '..') or value.startswith(('./', '../', '~'))


def environment(env=None):
    env = os.environ if env is None else env
    out = {}
    for name in sorted(env):
        if not (name.startswith(PREFIXES) or name in EXTRA_NAMES):
            continue
        value = env[name]
        if any(word in name.upper() for word in SECRET_WORDS):
            out[name] = '<redacted>'
        elif _is_path(name, value):
            out[name] = {'path': name}           # role only: no value, no store name
            if name in DIGEST_NAMES:
                out[name]['sha256'] = content_digest(value)
        else:
            out[name] = value
    return out


def content_digest(path):
    """sha256 of a file, or of a folder's sorted (relative name, file sha256) list. Missing path -> 'missing'.
    A file above DIGEST_FILE_MAX is recorded by size and marked, so it can still be compared (as a size, not as content)."""
    import hashlib
    from pathlib import Path
    p = Path(path)
    if not p.exists():
        return 'missing'
    def one(f):
        if f.stat().st_size > DIGEST_FILE_MAX:
            return 'size:%d' % f.stat().st_size
        return hashlib.sha256(f.read_bytes()).hexdigest()
    if p.is_file():
        return one(p)
    h = hashlib.sha256()
    for f in sorted(x for x in p.rglob('*') if x.is_file()):
        h.update(str(f.relative_to(p)).encode() + b'\0' + one(f).encode() + b'\n')
    return h.hexdigest()


def dest_effective(dest, nav):
    """Effective destination settings read back from the live objects (call after the destination is configured)."""
    keys = ('window', 'MAX_RETRIES', 'RETRY_TIMEOUT_S', 'LAT_GAIN', 'LAT_CLIP', 'LAT_MIN', 'FWD_MIN', 'TWF', 'TWF_DIR',
            'TWF_FORCE_LAT', 'TWF_BACK_W', 'TWF_CL', 'STATION', 'TWF_COMP', 'PP', 'PULSE', 'PULSE_MAX', 'brake_hold',
            'brake_lead', 'CREEP_VX', 'range_tol', 'retry_ex_m', 'retry_yaw_rad', 'band', 'STEER', 'goal', 'reacquire')
    out = {}
    for k in keys:
        out[k] = _value(getattr(dest, k, MISSING))
    for k in ('DEST_WINDOW_BAND', 'BRAKE_HOLD_X_M', 'BRAKE_HOLD_VX', 'ABOVE_ON', 'SEQ_ON', 'RAMP_IN_HOLD', 'RANGE_BACK_ON',
              'LAT_PULSE_ON', 'LAT_FLOOR_V', 'BRAKE_LAT_FLOOR'):
        out['nav.' + k] = _value(getattr(nav, k, MISSING))
    return out


def _value(v):
    # A missing attribute is recorded as absent, so a renamed one shows as a difference.
    if v is MISSING:
        return ABSENT
    if isinstance(v, tuple):
        return [_value(x) for x in v]
    if hasattr(v, 'tolist'):
        return v.tolist()
    return v


def compare(a, b):
    """(same, differing keys). A record that is None (missing) is unknown, and unknown is never the same."""
    if a is None or b is None:
        return False, ['unknown: record missing']
    diffs = sorted(k for k in set(a) | set(b) if a.get(k, MISSING) != b.get(k, MISSING))
    return not diffs, diffs


def record_of(folder):
    """The settings record of a run folder, or None when a part is missing (older runs have no record).
    The destination events come from the periodic retry file when present, else from audit.json (written at the end)."""
    import json
    from pathlib import Path
    folder = Path(folder)
    try:
        cfg = json.loads((folder / 'config.json').read_text())
    except (OSError, ValueError):
        return None
    env = cfg.get('environment')
    events = None
    try:
        events = json.loads((folder / 'dest_log.json.retry.json').read_text())['retry']
    except (OSError, ValueError, KeyError):
        try:
            events = json.loads((folder / 'audit.json').read_text())['carry']['carry_end']['dest_retries']
        except (OSError, ValueError, KeyError, TypeError):
            events = None
    effective = [e.get('effective') for e in (events or []) if e.get('event') == 'settings']
    if env is None or len(effective) != 1:
        return None
    config = {k: v for k, v in cfg.items() if k not in IGNORE_CONFIG and k != 'environment'}
    return {'environment': env, 'effective': effective[0], 'config': config}


def compare_folders(a, b):
    ra, rb = record_of(a), record_of(b)
    if ra is None or rb is None:
        return False, ['unknown: record missing in %s' % ('first' if ra is None else 'second')]
    same_env, d_env = compare(ra['environment'], rb['environment'])
    same_eff, d_eff = compare(ra['effective'], rb['effective'])
    same_cfg, d_cfg = compare(ra['config'], rb['config'])
    diffs = ['env:' + k for k in d_env] + ['effective:' + k for k in d_eff] + ['config:' + k for k in d_cfg]
    return same_env and same_eff and same_cfg, diffs


if __name__ == '__main__':
    import sys
    same, diffs = compare_folders(sys.argv[1], sys.argv[2])
    print('same TRIM_*, destination and config settings' if same else 'NOT the same settings')
    for line in diffs:
        print('  differs:', line)
    sys.exit(0 if same else 1)
