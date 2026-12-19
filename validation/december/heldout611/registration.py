"""Held-out registrations known to the driver and to analyze.py (dev tooling, simulation only).

A registration is a JSON file that fixes every input of a one-shot held-out test: engine seeds, slots, redraws, palm
threshold and frame count, solver, in-hand selection and path, the gate-1 configuration (relook, relook_max,
index_clear), the frozen draw list (path + sha) and the commits HEAD must contain. Each known registration is pinned
here by sha, so an edited file is refused. Every known registration's engine seeds and draw list are reserved: runs
without --heldout refuse them, also for registrations that are spent.
"""
import hashlib, json
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
KNOWN = {   # name: (repo-relative path, sha256 of the registration file)
    'heldout611': ('validation/december/heldout611/registration.json',
                   '0315bb13b6ce95249f98044b6ec31aedf843c12bfe4e5ed744c5e8ea164ec4f7'),
    'heldout_v2': ('validation/december/heldout_v2/registration.json',
                   '42b24f3d68523e467b6e79b63e299436a1ae0691e681321c42cfc78ece857c3c'),
}
# Registrations whose test has run. Registration files are immutable once frozen (their sha stays pinned above, so an
# analysis keeps matching it); a test is marked spent HERE, never by editing its file. The driver refuses spent names.
SPENT = frozenset({'heldout611', 'heldout_v2'})
FIELDS = ('name', 'status', 'engine_seeds', 'slots', 'n_runs', 'redraws', 'block', 'threshold_mm', 'palm_n_frames', 'solver',
          'inhand_select', 'inhand_wrist', 'in_hand_cam', 'stock', 'relook', 'relook_max', 'index_clear', 'draws_file',
          'draws_sha', 'required_ancestors')


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def load(path_or_name):
    """Loads a known registration (by name or path), verifies its pinned sha and its draw list sha. Raises SystemExit."""
    p = str(path_or_name)
    if p in KNOWN:
        path = REPO / KNOWN[p][0]
    else:
        path = Path(p).resolve()
    names = [n for n, (rel, _) in KNOWN.items() if (REPO / rel).resolve() == path]
    if not names:
        raise SystemExit(f'{p}: not a known registration ({", ".join(KNOWN)})')
    name = names[0]
    got = sha(path)
    if got != KNOWN[name][1]:
        raise SystemExit(f'registration {name} differs from the pinned file (sha {got[:12]})')
    reg = json.loads(path.read_text())
    missing = [k for k in FIELDS if k not in reg]
    if missing or reg['name'] != name:
        raise SystemExit(f'registration {name}: missing fields {missing} or wrong name')
    dpath = REPO / reg['draws_file']
    if sha(dpath) != reg['draws_sha']:
        raise SystemExit(f'registration {name}: {reg["draws_file"]} differs from the frozen list')
    draws = json.loads(dpath.read_text())['draws']
    if len(draws) < reg['block'] * reg['n_runs'] or reg['n_runs'] != len(reg['engine_seeds']) * len(reg['slots']):
        raise SystemExit(f'registration {name}: inconsistent n_runs / draw list length')
    if reg['block'] != reg['redraws'] + 1:
        raise SystemExit(f'registration {name}: block must be redraws + 1')
    return dict(reg, _path=str(path), _sha=got, _draws=draws, _spent=name in SPENT or reg['status'] == 'spent')


def blob_checks(reg, rev='HEAD'):
    """{path: True if the file at rev has the registration's pinned git blob sha} (empty if none pinned)."""
    import subprocess
    out = {}
    for path, want in (reg.get('pinned_blobs') or {}).items():
        got = subprocess.run(['git', 'rev-parse', f'{rev}:{path}'], cwd=REPO, capture_output=True, text=True)
        out[path] = got.returncode == 0 and got.stdout.strip() == want
    return out


def ancestry_checks(reg, rev='HEAD'):
    """{commit: True if commit is an ancestor of rev} for the registration's required_ancestors."""
    import subprocess
    return {c: subprocess.run(['git', 'merge-base', '--is-ancestor', c, rev], cwd=REPO, capture_output=True).returncode == 0
            for c in reg['required_ancestors']}


def all_known():
    return {n: load(n) for n in KNOWN}
