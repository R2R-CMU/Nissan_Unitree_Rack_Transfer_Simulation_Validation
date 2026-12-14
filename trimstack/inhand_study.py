"""Amendment 4 driver: the in-hand estimate matrix. Engineering and evaluation only.

Each trial is a new unique run ID. Failed trials are kept. Solvers and cameras are summarised
separately and never pooled. The evaluator error comes from audit files written by the engine.
Usage:
  python -m trimstack.inhand_study NAME SET --cams A D --solvers release stick --jobs 6
"""
import argparse, json, os, re, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from .job import STORE, ROOT, save, sha, utc, read, revision
from .sensor_variants import build, look_at_axes

# Wrist camera mount for configuration D, chosen offline on dev seed 0 (S13) by visible part pixels.
WRIST_POS = [0.046, 0., 0.]
WRIST_TARGET = [0.35, 0.09, -0.06]

SETS = {
    'dev': dict(seeds=[0, 1, 2, 3, 4], slots=[f'S{i}' for i in range(13, 25)]),
}
CAMS = {'A': 'g1_head_rgb', 'D': 'wrist_cam'}
GATE_MM, GATE_DEG = 5., 3.


def tasks(name, setname, cams, solvers, seeds=None, slots=None):
    spec = SETS[setname]
    seeds = spec['seeds'] if seeds is None else seeds
    slots = spec['slots'] if slots is None else slots
    out = {}
    for c in cams:
        for sv in solvers:
            for slot in slots:
                for seed in seeds:
                    run = f'{name}-{c}-{sv}-{slot}-{seed}'
                    cmd = ['-m', 'trimstack.engine', '--id', run, '--slot', slot, '--seed', str(seed),
                           '--stock', '--solver', sv, '--in-hand-cam', CAMS[c]]
                    out[run] = dict(cmd=cmd, cam=c, solver=sv, slot=slot, seed=seed)
    return out


def build_wrist_root(out):
    """Scene variant with wrist_cam only. Robot and part meshes are hard-linked, not symlinked,
    so sensor_contract.design_tree accepts the variant root. Release files are untouched."""
    root = Path(ROOT).resolve()
    out = Path(out)
    axes = look_at_axes(WRIST_POS, WRIST_TARGET)
    build(root, out, body_cams=[('wrist_cam', 'right_wrist_yaw_link', WRIST_POS, axes)])
    for name in ('robot', 'parts'):
        (out / name).unlink()
        shutil.copytree(root / name, out / name, copy_function=os.link)
    return out


def summarise(path, prefix):
    """Read audit files of one study only. Returns per (camera, solver) counts and the pass decision."""
    rows = {}
    for run in sorted(p for p in path.iterdir() if p.is_dir() and p.name.startswith(prefix) and (p / 'audit.json').exists()):
        a = read(run / 'audit.json')
        cfg = read(run / 'config.json')
        c = [k for k, v in CAMS.items() if v == cfg.get('in_hand_cam', 'g1_head_rgb')][0]
        key = (c, cfg['solver'] if 'solver' in cfg else 'release')
        r = rows.setdefault(key, dict(trials=0, hold_reached=0, frames=0, accepted=0, in_gate=0, out_gate=0,
                                      refused={}, screen_pass=0, worst_mm=0., worst_deg=0.))
        r['trials'] += 1
        ih = a.get('in_hand')
        if ih:
            r['hold_reached'] += 1
            r['frames'] += ih['frames']
            r['accepted'] += ih['accepted']
            r['in_gate'] += ih['accepted_in_gate']
            r['out_gate'] += ih['accepted_out_gate']
            for k, v in ih['refused_by_reason'].items():
                if k != 'registered':
                    r['refused'][k] = r['refused'].get(k, 0) + v
            if ih['worst_accepted_err_mm'] is not None:
                r['worst_mm'] = max(r['worst_mm'], ih['worst_accepted_err_mm'])
                r['worst_deg'] = max(r['worst_deg'], ih['worst_accepted_err_deg'])
        r['screen_pass'] += int(bool(a.get('retention_screen')))
    out = {}
    for key, r in rows.items():
        frac = r['in_gate'] / r['accepted'] if r['accepted'] else None
        r['in_gate_fraction'] = frac
        r['pass_rule'] = bool(frac is not None and frac >= .95 and r['out_gate'] == 0)
        out['|'.join(key)] = r
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument('name')
    p.add_argument('set', choices=sorted(SETS))
    p.add_argument('--cams', nargs='+', choices=sorted(CAMS), default=['A'])
    p.add_argument('--solvers', nargs='+', choices=['release', 'stick'], default=['release'])
    p.add_argument('--seeds', nargs='+', type=int, default=None)
    p.add_argument('--slots', nargs='+', default=None)
    p.add_argument('--jobs', type=int, default=6)
    a = p.parse_args()
    if not re.fullmatch('[A-Za-z0-9_-]{1,30}', a.name):
        p.error('bad name')
    if a.jobs > 6:
        p.error('at most 6 CPU jobs')
    plan = tasks(a.name, a.set, a.cams, a.solvers, a.seeds, a.slots)
    path = STORE / 'studies' / a.name
    path.mkdir(parents=True, exist_ok=False)
    wrist_root = build_wrist_root(path / 'wrist_root') if 'D' in a.cams else None
    save(path / 'plan.json', dict(start=utc(), set=a.set, cams=a.cams, solvers=a.solvers,
         wrist_mount=dict(pos_m=WRIST_POS, target_m=WRIST_TARGET, body='right_wrist_yaw_link'),
         wrist_root_approach_sha=sha(wrist_root / 'approach.xml') if wrist_root else None,
         revision=revision(), code={p.name: sha(p) for p in Path(__file__).parent.glob('*.py')},
         tasks={k: v['cmd'] for k, v in plan.items()}))

    def one(item):
        run, info = item
        env = dict(os.environ)
        if info['cam'] == 'D':
            env['TRIM_ROOT'] = str(wrist_root.resolve())
        with (path / (run + '.log')).open('x') as f:
            rc = subprocess.call([sys.executable, '-B', *info['cmd']], stdout=f, stderr=f, env=env,
                                 cwd=str(Path(__file__).parent.parent))
        print(run, rc, flush=True)
        return run, rc

    with ThreadPoolExecutor(a.jobs) as pool:
        status = dict(pool.map(one, plan.items()))
    save(path / 'status.json', dict(end=utc(), subprocess_exit=status))
    save(path / 'summary.json', summarise(STORE, a.name + '-'))
    if any(status.values()):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
