"""Shared paths, family registry, entry checks and fork helpers for the newpart workflow.

Run every newpart script as:  /home/r2r/.local/share/r2r-grasp-lib/venv/bin/python -I -B <script>
(-I keeps this directory off sys.path, so nothing here shadows a stdlib module such as `select`.)
Only files under newpart/out/ and newly created fork directories are written. Fork creation is done by
build_library_fork.py and make_screen.py with --create; cleanup is `np_common.py cleanup` (np-dry names only).

Families come from families.json (the registry, see its _doc) plus any --family-spec PATH given on the command line.
A new part is registered as data there; the scripts are not edited. See README.md, "Registering a new part".
"""
import glob, hashlib, json, os, re, shutil, subprocess, sys, time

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
FAMILIES_JSON = os.path.join(HERE, 'families.json')
FORK_PREFIX = 'onboard-frozen-stock-genlib-'
FORK_FULL_PREFIX = 'onboard-frozen-'          # a base given as a full fork name (e.g. onboard-frozen-stock-newpart-ib)
BASE_DEFAULT = 'hatch-hj'
SETTINGS_REL = 'sim_kitting/fullstack/onboard-settings.json'
MESH_REL = 'sim_kitting/fullstack'            # mesh_part_override values are relative to this folder
PART_LIB_PKG = 'sim_kitting.fullstack.part_library'

DEX3_THUMB1_MIN = -1.047      # hand_shut[1] lower limit (generator pinch entries carry -1.24)
MAX_PICK_M = 0.06             # set_override default: norm(pick_offset) <= .06 (families may set pick_offset_max_m)
PICK_OFFSET_CEIL_M = 0.25     # part_library.PICK_OFFSET_HARD_M; the per-part cap (0.5 x longest dimension) is enforced by the fork's set_override
SCREEN_SEEDS = (621, 622, 623)
LANE_TAG = 'head-wrist-rgbd-lane'
SLOTS = range(1, 16)

NAME_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9._-]*$')
FAMILY_FIELDS = {'letter', 'pipeline_key', 'cells', 'gen', 'generator_family', 'feasibility', 'dock_cells', 'replaces',
                 'new_family', 'base_fork', 'mesh_source_fork', 'mesh_dir', 'pick_offset_max_m', 'seat',
                 'hand_relative_inspect'}


def load_json(path):
    with open(path) as f:
        return json.load(f)


def write_json(path, obj):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        json.dump(obj, f, indent=1)
    return path


def _normalise(name, raw, src, fams):
    """One registry entry -> the dict the scripts use. Raises SystemExit with the file and the field on any problem."""
    where = f'{src}: family {name!r}'
    if not isinstance(raw, dict):
        raise SystemExit(f'{where}: entry must be an object')
    unknown = set(raw) - FAMILY_FIELDS
    if unknown:
        raise SystemExit(f'{where}: unknown fields {sorted(unknown)}')
    for k in ('letter', 'pipeline_key', 'gen', 'feasibility'):
        if k not in raw:
            raise SystemExit(f'{where}: missing {k}')
    letter = raw['letter']
    if not (isinstance(letter, str) and re.fullmatch(r'[a-z]', letter)):
        raise SystemExit(f'{where}: letter must be one lowercase letter')
    if any(f['letter'] == letter for f in fams.values()):
        raise SystemExit(f'{where}: letter {letter!r} is already used')
    cells = raw.get('cells')
    if cells is not None:
        if not (isinstance(cells, list) and cells and all(type(c) is int and c in SLOTS for c in cells)
                and len(set(cells)) == len(cells)):
            raise SystemExit(f'{where}: cells must be distinct source slots 1-15, or null')
        cells = sorted(cells)
    gen = raw['gen']
    if not (isinstance(gen, str) and gen.endswith('.json') and '/' not in gen):
        raise SystemExit(f'{where}: gen must be a file name in generator/out, e.g. gen_trim.json')
    feas = raw['feasibility']
    if feas not in ('box', 'none'):
        raise SystemExit(f'{where}: feasibility must be "box" or "none"')
    dock = raw.get('dock_cells', [])
    if feas == 'box':
        if cells is None:
            raise SystemExit(f'{where}: a box feasibility model needs cells')
        if not set(dock) <= set(cells):
            raise SystemExit(f'{where}: dock_cells {dock} are not cells {cells}')
    elif dock:
        raise SystemExit(f'{where}: dock_cells only apply to feasibility "box"')
    key = raw['pipeline_key']
    if not isinstance(key, str) or not key:
        raise SystemExit(f'{where}: pipeline_key must be a string')
    replaces = raw.get('replaces')
    if replaces is not None:
        if replaces not in fams:
            raise SystemExit(f'{where}: replaces {replaces!r}, which is not a registered family above it')
        old = fams[replaces]
        if old['key'] != key or old['cells'] != cells:
            raise SystemExit(f'{where}: replaces {replaces!r} but pipeline_key or cells differ from it')
    for other in fams.values():
        if other['key'] == key and other['name'] != replaces and other['replaces'] != name:
            raise SystemExit(f'{where}: pipeline_key {key} is already used by {other["name"]} (use replaces to take it over)')
    new = raw.get('new_family', False)
    if type(new) is not bool:
        raise SystemExit(f'{where}: new_family must be true or false')
    base = raw.get('base_fork')
    pick = raw.get('pick_offset_max_m', MAX_PICK_M)
    if not (type(pick) in (int, float) and 0 < pick <= PICK_OFFSET_CEIL_M):
        raise SystemExit(f'{where}: pick_offset_max_m must be in (0, {PICK_OFFSET_CEIL_M}]')
    mesh_src, mesh_dir = raw.get('mesh_source_fork'), raw.get('mesh_dir')
    if (mesh_src is None) != (mesh_dir is None):
        raise SystemExit(f'{where}: mesh_source_fork and mesh_dir go together')
    if mesh_dir is not None and (not isinstance(mesh_dir, str) or os.path.isabs(mesh_dir) or '..' in mesh_dir.split('/')):
        raise SystemExit(f'{where}: mesh_dir must be relative to {MESH_REL} without ..')
    if mesh_src is not None and not (isinstance(mesh_src, str) and NAME_RE.match(mesh_src) and '..' not in mesh_src):
        raise SystemExit(f'{where}: bad mesh_source_fork {mesh_src!r}')
    if new:
        if not base:
            raise SystemExit(f'{where}: a new family needs base_fork (e.g. onboard-frozen-stock-newpart-ib)')
        if 'pick_offset_max_m' not in raw:
            raise SystemExit(f'{where}: a new family needs pick_offset_max_m')
        if cells is None:
            raise SystemExit(f'{where}: a new family needs cells (its validated source slots)')
        if mesh_dir is not None and feas == 'box':
            raise SystemExit(f'{where}: a new family with a mesh_dir needs feasibility "none": the box model would test '
                             f'the wrong geometry')
    elif base is not None:
        raise SystemExit(f'{where}: base_fork is for new families only (built-ins fork {BASE_DEFAULT})')
    if base is not None and not (NAME_RE.match(base) and '..' not in base):
        raise SystemExit(f'{where}: bad base_fork {base!r}')
    seat = raw.get('seat')
    if seat is not None:
        seat = seat if os.path.isabs(seat) else os.path.join(HERE, seat)
    hand_rel = raw.get('hand_relative_inspect', False)
    if type(hand_rel) is not bool:
        raise SystemExit(f'{where}: hand_relative_inspect must be true or false')
    if hand_rel and not new:
        raise SystemExit(f'{where}: hand_relative_inspect is for new families only')
    return dict(name=name, letter=letter, key=key, cells=cells, gen=gen, generator_family=raw.get('generator_family', name),
                feas=feas == 'box', feasibility=feas, dock_cells=sorted(dock), replaces=replaces, new_family=new,
                base_fork=base, mesh_source_fork=mesh_src, mesh_dir=mesh_dir, pick_max=float(pick), seat=seat,
                hand_relative=hand_rel, src=src)


def load_families(spec_paths=()):
    """Registry: families.json first, then each --family-spec file. Names, letters and pipeline keys must not clash
    (a replacing family is the only way to reuse a key). Returns {name: dict} in registration order."""
    fams = {}
    for path in [FAMILIES_JSON] + [os.path.abspath(p) for p in spec_paths]:
        doc = load_json(path)
        if not isinstance(doc, dict) or set(doc) - {'_doc', 'families'} or not isinstance(doc.get('families'), dict):
            raise SystemExit(f'{path}: expected an object with a "families" object')
        for name, raw in doc['families'].items():
            if not NAME_RE.match(name) or '..' in name:
                raise SystemExit(f'{path}: bad family name {name!r}')
            if name in fams:
                raise SystemExit(f'{path}: family {name!r} is already registered (by {fams[name]["src"]})')
            fams[name] = _normalise(name, raw, path, fams)
    return fams


def _argv_family_specs(argv):
    out = []
    for i, a in enumerate(argv):
        if a == '--family-spec' and i + 1 < len(argv):
            out.append(argv[i + 1])
        elif a.startswith('--family-spec='):
            out.append(a.split('=', 1)[1])
    return out


# Read at import, so argparse `choices` see the extra families. Each script also declares --family-spec.
FAMILIES = load_families(_argv_family_specs(sys.argv))
# Source cells with a recorded control run (a measured dock) in generator/feasibility/feasibility.py CONTROL_RUNS.
DOCK_CELLS = {n: f['dock_cells'] for n, f in FAMILIES.items()}


def add_family_spec_arg(ap):
    ap.add_argument('--family-spec', action='append', default=[], metavar='PATH',
                    help='extra family registry file (same schema as families.json); repeatable')


def check_name(name):
    """Fork suffixes are plain names: no slashes, no '..', so a fork can only be created under reel-to-real."""
    if not NAME_RE.match(name) or '..' in name:
        raise SystemExit(f'bad fork name {name!r}: use letters, digits, dot, underscore, dash')
    return name


def base_for(family, override=None):
    """Base fork of a family's library or screen forks: the registry base_fork (new families) or hatch-hj."""
    if override:
        return override
    return FAMILIES[family]['base_fork'] or BASE_DEFAULT


def gen_file(family):
    """generator/out file of a family, or a clear stop when the generator has not written it yet."""
    p = os.path.join(GEN, 'out', FAMILIES[family]['gen'])
    if not os.path.exists(p):
        raise SystemExit(f'{family}: {p} does not exist (generator output not made yet)')
    return p


def gen_path(family, override=None):
    """Generator output a selection reads: the registry file (default), or --gen FILE (a path, or a name under generator/out)."""
    if override is None:
        return gen_file(family)
    p = override if os.path.isabs(override) else os.path.join(GEN, 'out', override)
    if not os.path.exists(p):
        raise SystemExit(f'--gen {p}: no such generator output')
    return p


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def log(msg):
    print(msg, flush=True)


RIG_RULE_UNSCREENED = 'unscreened by rig rule'   # label prefix of a select.py --screen-anyway candidate (rig rule not applied)
HARD_PASS_MIN = 0.9   # select.py hard-pass rule: lifted, extracted, not dropped in >= this share of the B trials (its default)


def screen_paths(family):
    """Screen records of a family: out/screen_<family>_*.json (written by make_screen.py --create)."""
    return sorted(glob.glob(os.path.join(OUT, f'screen_{family}_*.json')))


def find_screen_record(fork, family, explicit=None):
    """(path, record, fork record) of the screen record that created this fork, or None. An explicit path must name the
    fork. Two records naming the same fork are refused (give the path with --screen-record)."""
    paths = [explicit] if explicit else screen_paths(family)
    hits = []
    for p in paths:
        rec = load_json(p)
        if rec.get('family') != family:
            if explicit:
                raise SystemExit(f'{p}: screen record is for {rec.get("family")!r}, not {family!r}')
            continue
        for f in rec.get('forks', []):
            if f.get('name') == fork:
                hits.append((p, rec, f))
    if explicit and not hits:
        raise SystemExit(f'{explicit}: names no fork {fork!r}')
    if len(hits) > 1:
        raise SystemExit(f'fork {fork}: more than one screen record names it ({[h[0] for h in hits]}); '
                         f'pass --screen-record PATH')
    return hits[0] if hits else None


def has_link(p):
    """True if p, or any directory above it, is a symbolic link (trailing separators do not hide one)."""
    cur = os.path.abspath(p)
    while True:
        if os.path.islink(cur):
            return True
        par = os.path.dirname(cur)
        if par == cur:
            return False
        cur = par


def screen_record_forks():
    """{fork name: [record path, ...]} over every screen record in out/ and out/retired/ (any family): a fork name
    once written into a record is not reused, since fork directories are shared across families."""
    names = {}
    for p in sorted(glob.glob(os.path.join(OUT, 'screen_*.json')) + glob.glob(os.path.join(OUT, 'retired', 'screen_*.json'))):
        for f in load_json(p).get('forks', []):
            names.setdefault(f.get('name'), []).append(p)
    return names


def tree_digest(root):
    """{relative path: sha256} of every file under root, plus a '<dir>/' key for every directory. A symlinked root is
    refused (os.walk would read through it)."""
    if has_link(root):
        raise SystemExit(f'{root} is or lies under a symlink: refusing to digest it')
    out = {}
    for dp, dns, fns in os.walk(root):
        for d in dns:
            p = os.path.join(dp, d)
            rel = os.path.relpath(p, root)
            out[rel + '/'] = ('link:' + os.readlink(p)) if os.path.islink(p) else None   # symlinked dirs are not walked
        for fn in fns:
            p = os.path.join(dp, fn)
            out[os.path.relpath(p, root)] = ('link:' + os.readlink(p)) if os.path.islink(p) else sha256_file(p)
    return out


def same_tree(a, b):
    """True if two folders hold the same files with the same bytes (and the same directories)."""
    return tree_digest(a) == tree_digest(b)


def same_entry(a, b):
    """Two entries (pick_offset, wrist, hand_shut, finger_gain) are the same within 1e-6."""
    import numpy as np
    if not (np.allclose(a['pick_offset'], b['pick_offset'], atol=1e-6) and np.allclose(a['wrist'], b['wrist'], atol=1e-6)
            and np.allclose(a['hand_shut'], b['hand_shut'], atol=1e-6)):
        return False
    return float(a.get('finger_gain') or 0) == float(b.get('finger_gain') or 0)


def check_entry(e, max_pick=MAX_PICK_M):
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
    if np.linalg.norm(p) > max_pick:
        bad.append(f'pick_offset norm {np.linalg.norm(p):.4f} > {max_pick}')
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


def override_check(snippet, fork_root, family_options=None, mesh_parts=None):
    """Call the real part_library.set_override of the fork at fork_root in a subprocess (pipeline venv, -I -B).
    family_options is passed only when given (hatch-hj's set_override takes no such argument). mesh_parts (family -> mesh
    folder, absolute here so a folder not yet copied into the base can be read) gives a mesh part's extent for the pick bound.
    Nothing is written: -B stops bytecode caches, and the subprocess only reads the fork's code."""
    code = ("import sys, json, importlib\n"
            "sys.path.insert(0, sys.argv[1])\n"
            f"pl = importlib.import_module('{PART_LIB_PKG}')\n"
            "d = json.loads(sys.stdin.read())\n"
            "kw = {} if d.get('family_options') is None else {'family_options': d['family_options']}\n"
            "import inspect\n"
            "if d.get('mesh_parts') is not None and 'mesh_parts' in inspect.signature(pl.set_override).parameters:\n"
            "    kw['mesh_parts'] = d['mesh_parts']\n"
            "pl.set_override(d['library_override'], **kw)\n"
            "print('OK', {k: len(v) for k, v in pl.OVERRIDE.items()})\n")
    payload = {'library_override': snippet, 'family_options': family_options, 'mesh_parts': mesh_parts}
    r = subprocess.run(['nice', '-n', '10', PIPE_PY, '-I', '-B', '-c', code, fork_root], input=json.dumps(payload),
                       capture_output=True, text=True)
    if r.returncode != 0:
        raise ValueError('set_override rejected the snippet: ' + (r.stderr.strip().splitlines() or ['?'])[-1])
    return r.stdout.strip()


VERIFY_CODE = """import sys, json, importlib
sys.path.insert(0, sys.argv[1])
pl = importlib.import_module('%s')
s = json.load(open(sys.argv[2]))
kw = {'family_options': s['family_options']} if 'family_options' in s else {}
import inspect
if s.get('mesh_part_override') and 'mesh_parts' in inspect.signature(pl.set_override).parameters:
    kw['mesh_parts'] = s['mesh_part_override']
pl.set_override(s.get('library_override') or {}, **kw)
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
    {'override_keys', 'entries': {family: {slot: [entry...]}}} (entries includes the shipped fallback last).
    Also checks that every mesh_part_override folder exists in the fork."""
    settings = os.path.join(root, SETTINGS_REL)
    r = subprocess.run(['nice', '-n', '10', PIPE_PY, '-I', '-B', '-c', VERIFY_CODE, root, settings],
                       capture_output=True, text=True)
    if r.returncode != 0:
        raise ValueError('set_override of ' + root + ' rejected the settings on disk: '
                         + (r.stderr.strip().splitlines() or ['?'])[-1])
    out = json.loads(r.stdout)
    mesh = load_json(settings).get('mesh_part_override') or {}
    for fam, rel in mesh.items():
        d = os.path.join(root, MESH_REL, rel)
        if not (os.path.isdir(d) and os.path.exists(os.path.join(d, 'mass.json'))):
            raise ValueError(f'mesh_part_override {fam} -> {rel}: no mesh folder with mass.json in {root}')
    if mesh:
        out['mesh_part_override'] = mesh
    return out


def fork_root(name):
    return os.path.join(REEL, FORK_PREFIX + name)


def base_root(base):
    """Directory of a base fork: a suffix after genlib- (hatch-hj) or a full onboard-frozen-* name (newpart-ib)."""
    if base.startswith(FORK_FULL_PREFIX):
        return os.path.join(REEL, base)
    return fork_root(base)


def fork_entries(name, key):
    """Entries in a fork's onboard-settings.json library_override[key] (dict or list) as a list."""
    s = load_json(os.path.join(fork_root(name), SETTINGS_REL))
    lo = s.get('library_override') or {}
    v = lo.get(key)
    if v is None:
        return []
    return v if isinstance(v, list) else [v]


def load_seat(path, key):
    """Seat JSON from mesh_parts/settle_seat.py ({'family_options': {key: {'seat': {...}}}}), or a bare seat dict.
    Returns {'rotation', 'origin_height'}; set_override validates the values themselves."""
    d = load_json(path)
    if 'family_options' in d:
        fo = d['family_options']
        if list(fo) != [key]:
            raise SystemExit(f'seat file {path}: family_options must name exactly {key!r}, found {list(fo)}')
        d = fo[key]
    seat = d.get('seat', d)
    if set(seat) != {'rotation', 'origin_height'}:
        raise SystemExit(f'seat file {path}: needs rotation and origin_height, found {sorted(seat)}')
    return {'rotation': seat['rotation'], 'origin_height': seat['origin_height']}


def registry_seat(family):
    """The registry seat of a family as {'rotation', 'origin_height'} (read from its seat JSON), or None (box rule)."""
    spec = FAMILIES[family]
    return load_seat(spec['seat'], spec['key']) if spec['seat'] else None


def seat_matches(recorded, expected):
    """Two seats (None = no seat, or {'rotation', 'origin_height'}) are the same within 1e-9. A recorded 'none' is None."""
    if recorded == 'none':
        recorded = None
    if recorded is None or expected is None:
        return recorded is None and expected is None
    import numpy as np
    try:
        return bool(np.allclose(np.asarray(recorded['rotation'], float), np.asarray(expected['rotation'], float),
                                atol=1e-9, rtol=0)
                    and abs(float(recorded['origin_height']) - float(expected['origin_height'])) <= 1e-9)
    except (KeyError, TypeError, ValueError):
        return False


def registry_options(family):
    """The family_options entry the registry implies for a new family: no_shipped, pick_offset_max_m, seat (if any),
    hand_relative_inspect (only when the registry sets it true, so other families' entries are unchanged)."""
    spec = FAMILIES[family]
    opts = {'no_shipped': True, 'pick_offset_max_m': spec['pick_max']}
    seat = registry_seat(family)
    if seat is not None:
        opts['seat'] = seat
    if spec.get('hand_relative'):
        opts['hand_relative_inspect'] = True
    return opts


def recipe_problems(fo, mesh, family):
    """Differences between a recorded recipe and the registry: fo = family_options[key] and mesh = mesh_part_override[key],
    read from a run's provenance.policy_options or from a fork's onboard-settings.json. [] = the registry's recipe."""
    spec = FAMILIES[family]
    if not isinstance(fo, dict):
        return [f'no family_options entry for {spec["key"]}']
    want = registry_options(family)
    bad = []
    if mesh != spec['mesh_dir']:
        bad.append(f'mesh_part_override {mesh!r}, registry {spec["mesh_dir"]!r}')
    if fo.get('no_shipped') is not True:
        bad.append(f'no_shipped {fo.get("no_shipped")!r}, registry True')
    p = fo.get('pick_offset_max_m')
    if not (type(p) in (int, float) and abs(p - want['pick_offset_max_m']) < 1e-12):
        bad.append(f'pick_offset_max_m {p!r}, registry {want["pick_offset_max_m"]!r}')
    if not seat_matches(fo.get('seat'), want.get('seat')):
        bad.append(f'seat {fo.get("seat")!r} differs from the registry seat '
                   f'({"none" if want.get("seat") is None else "set"})')
    if bool(fo.get('hand_relative_inspect', False)) != bool(spec.get('hand_relative')):
        bad.append(f'hand_relative_inspect {fo.get("hand_relative_inspect")!r}, registry {bool(spec.get("hand_relative"))}')
    extra = set(fo) - {'no_shipped', 'pick_offset_max_m', 'seat', 'hand_relative_inspect'}
    if extra:
        bad.append(f'unexpected family options {sorted(extra)}')
    return bad


def check_mesh_source(family):
    """The new family's mesh folder in its source fork must exist (mass.json and hull_*.obj). Returns its path, or None."""
    spec = FAMILIES[family]
    if not spec['mesh_dir']:
        return None
    src = os.path.join(REEL, spec['mesh_source_fork'], MESH_REL, spec['mesh_dir'])
    if not (os.path.isdir(src) and os.path.exists(os.path.join(src, 'mass.json'))
            and glob.glob(os.path.join(src, 'hull_*.obj'))):
        raise SystemExit(f'{family}: mesh folder {src} is missing mass.json or hull_*.obj (mesh_source_fork '
                         f'{spec["mesh_source_fork"]}, mesh_dir {spec["mesh_dir"]})')
    return src


def mesh_check_for(family):
    """{pipeline key: absolute source mesh folder} for override_check, or None for a box family."""
    src = check_mesh_source(family)
    return None if src is None else {FAMILIES[family]['key']: src}


def family_recipe(family, library_override, allow_no_seat=False):
    """What a family's fork carries beyond the base: (library_override, family_options or None, mesh_part_override or
    None). Built-in families return the library unchanged (no extra keys). A new family gets no_shipped, its
    pick_offset_max_m, the seat from the registry (refused when absent unless allow_no_seat), and its mesh folder
    (checked to exist in its source fork now, so plan mode catches it too)."""
    spec = FAMILIES[family]
    if not spec['new_family']:
        return library_override, None, None
    if not spec['seat'] and not allow_no_seat:
        raise SystemExit(f'{family}: no seat recorded (registry seat is null). A mesh part without its seat would be placed '
                         f'by the box rule. Run settle_seat.py, set "seat" in families.json, or pass --allow-no-seat.')
    check_mesh_source(family)
    mesh = {spec['key']: spec['mesh_dir']} if spec['mesh_dir'] else None
    return library_override, {spec['key']: registry_options(family)}, mesh


def manifest_add(path, created_by):
    m = load_json(MANIFEST) if os.path.exists(MANIFEST) else []
    m.append(dict(path=path, created_by=created_by, time=time.strftime('%Y-%m-%d %H:%M:%S')))
    write_json(MANIFEST, m)


def manifest_remove(path):
    """Drop the last manifest record for path (used when a create failed and its partial fork was removed)."""
    if not os.path.exists(MANIFEST):
        return
    m = load_json(MANIFEST)
    for i in range(len(m) - 1, -1, -1):
        if m[i]['path'] == path:
            del m[i]
            break
    write_json(MANIFEST, m)


def create_fork(base, name, library_override, family_options=None, mesh=None, created_by='np_common'):
    """Copy the base fork to genlib-<name> (never overwrites), write library_override, and family_options and
    mesh_part_override when given, then verify the new fork from disk. mesh = {'source': fork, 'dir': rel} copies the
    mesh folder into the new fork at the same relative place. Every check that can fail runs before the copy; a failure
    after the copy removes the partial fork (and its manifest record)."""
    dst = fork_root(name)
    if os.path.lexists(dst):
        raise SystemExit(f'refusing to overwrite existing {dst}')
    if not os.path.isdir(base_root(base)):
        raise SystemExit(f'base fork missing: {base_root(base)}')
    mesh_src = None
    if mesh:
        check_name(mesh['source'])
        mesh_src = os.path.join(REEL, mesh['source'], MESH_REL, mesh['dir'])
        if not (os.path.isdir(mesh_src) and os.path.exists(os.path.join(mesh_src, 'mass.json'))
                and glob.glob(os.path.join(mesh_src, 'hull_*.obj'))):
            raise SystemExit(f'mesh folder missing or incomplete (needs mass.json and hull_*.obj): {mesh_src}')
        if has_link(mesh_src):
            raise SystemExit(f'mesh folder {mesh_src} is or lies under a symlink: refusing to copy it (nothing created)')
        # the base may already carry this folder (copied with it): it must then be identical to the source
        base_mesh = os.path.join(base_root(base), MESH_REL, mesh['dir'])
        if has_link(base_mesh):
            raise SystemExit(f'base {base} has a symlink on the way to {base_mesh}: refusing to create {dst} (nothing created)')
        if os.path.lexists(base_mesh) and not same_tree(base_mesh, mesh_src):
            raise SystemExit(f'base {base} already has {base_mesh}, and it differs from the source {mesh_src}; '
                             f'refusing to create {dst} (nothing created)')
    manifest_add(dst, created_by=created_by)    # listed before the copy, so a partial copy can be cleaned up
    done = False
    try:
        os.mkdir(dst)                           # claim the name (a racing creator then fails here, not in copytree)
        shutil.copytree(base_root(base), dst, symlinks=True, ignore=shutil.ignore_patterns('__pycache__'),
                        dirs_exist_ok=True)
        if mesh_src:
            target = os.path.join(dst, MESH_REL, mesh['dir'])
            if os.path.lexists(target):         # came with the base copy above; checked identical before the copy
                if has_link(target):
                    raise ValueError(f'{target} is or lies under a symlink')
                if not same_tree(target, mesh_src):
                    raise ValueError(f'{target} differs from the source {mesh_src}')
                log(f'  mesh folder {mesh["dir"]} is already in base {base} and identical to {mesh_src}: not copied again')
            else:
                shutil.copytree(mesh_src, target)
        settings_path = os.path.join(dst, SETTINGS_REL)
        s = load_json(settings_path)
        s['library_override'] = library_override
        if family_options is not None:
            s['family_options'] = family_options
        if mesh:
            s['mesh_part_override'] = {k: mesh['dir'] for k in family_options}
        write_json(settings_path, s)
        v = verify_fork(dst)                    # the new fork's own part_library.set_override, read from disk
        log(f'  verified from disk: {v["override_keys"]}' + (f' mesh {v["mesh_part_override"]}' if mesh else ''))
        done = True
    finally:
        if not done:
            if os.path.isdir(dst) and not os.path.islink(dst):
                shutil.rmtree(dst)
            elif os.path.lexists(dst):
                os.remove(dst)
            manifest_remove(dst)
            bj = os.path.join(OUT, f'build_{name}.json')
            if os.path.exists(bj):
                os.remove(bj)
            log(f'  create failed: partial fork removed: {dst}')
    return dst


def mark_catch_all(out, name):
    """Verify output of a fork built by build_library_fork.py for a new family: the catch-all copy (the slots the family
    never occupies, see out/build_<name>.json) is marked 'catch_all': true in its entries and the slots are listed.
    The marking lives in the verify output only; the fork's settings do not carry it (set_override validates fields)."""
    p = os.path.join(OUT, f'build_{name}.json')
    if not os.path.exists(p):
        return out
    b = load_json(p)
    slots = sorted(b.get('catch_all_slots') or [])
    key = b['pipeline_key']
    # only a fork that really carries the new family's no_shipped recipe (a stale build json must not mark a built-in)
    s = load_json(os.path.join(fork_root(name), SETTINGS_REL))
    if not ((s.get('family_options') or {}).get(key) or {}).get('no_shipped') is True:
        return out
    for entries in out['entries'].get(key, {}).values():
        for e in entries:
            if slots and e.get('cells') == slots:
                e['catch_all'] = True
    out['catch_all_slots'] = slots
    out['catch_all_note'] = b.get('stock_layout_assumption', '')
    return out


def retire_screen_records():
    """Move each screen record (out/screen_*.json) whose forks are all gone to out/retired/. Nothing is overwritten."""
    for p in sorted(glob.glob(os.path.join(OUT, 'screen_*.json'))):
        names = [f.get('name') for f in load_json(p).get('forks', []) if f.get('name')]
        if not names or any(os.path.lexists(fork_root(n)) for n in names):
            continue
        rdir = os.path.join(OUT, 'retired')
        dst = os.path.join(rdir, os.path.basename(p))
        if os.path.lexists(dst):
            raise SystemExit(f'{dst} already exists; not retiring {p}')
        os.makedirs(rdir, exist_ok=True)
        os.rename(p, dst)
        log(f'retired screen record {p} -> {dst} (its forks are gone: {names})')


def cleanup(manifest=MANIFEST):
    """Delete only fork directories listed in the manifest whose names contain np-dry, then retire the screen records
    whose forks are all gone. Nothing else is touched."""
    if not os.path.exists(manifest):
        log('no manifest, nothing to delete')
        retire_screen_records()
        return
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
        bj = os.path.join(OUT, f'build_{os.path.basename(p)[len(FORK_PREFIX):]}.json')
        if os.path.exists(bj):
            os.remove(bj)
            log(f'removed {bj}')
    write_json(manifest, keep)
    retire_screen_records()


def show_families():
    for n, f in FAMILIES.items():
        extra = '' if not f['new_family'] else f' NEW (replaces {f["replaces"]}, base {f["base_fork"]}, mesh {f["mesh_dir"]}, seat {f["seat"]})'
        log(f'{n:10s} letter {f["letter"]} key {f["key"]} cells {f["cells"]} gen {f["gen"]} '
            f'feasibility {f["feasibility"]} pick_max {f["pick_max"]}{extra}  [{f["src"]}]')


if __name__ == '__main__':
    if len(sys.argv) == 2 and sys.argv[1] == 'cleanup':
        cleanup()
    elif len(sys.argv) == 3 and sys.argv[1] == 'verify':
        print(json.dumps(mark_catch_all(verify_fork(fork_root(sys.argv[2])), sys.argv[2]), indent=1))
    elif len(sys.argv) >= 2 and sys.argv[1] == 'families':
        show_families()
    else:
        print('usage: np_common.py cleanup                 (deletes np-dry forks listed in out/created_forks.json)\n'
              '       np_common.py verify <fork-suffix>    (set_override of the fork read from its settings on disk)\n'
              '       np_common.py families [--family-spec PATH]   (the registry)')
