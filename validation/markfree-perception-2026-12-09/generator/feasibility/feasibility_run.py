"""Driver for feasibility.py: calibration on control runs, per-run validation, and the per-cell table.

Usage:
  python -I -B feasibility_run.py calib     # derived dock offsets + control-cell perturbation fractions (no p13/b3 data used)
  python -I -B feasibility_run.py runs      # per-run prediction at the run's own part pose vs observed walk-in
  python -I -B feasibility_run.py cells     # every entry x every cell of its family -> out/feasibility_cells.json
Outputs go to generator/out/ (never /tmp, never the reel-to-real tree).
"""
import os, sys, json, glob, re, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np
import feasibility as F
from replay_contacts import load

GEN = F.GEN
OUT = F.OUT
GENLIB = os.path.join(GEN, '..', 'genlib')


def shipped_entry(family):
    return None


def screen_entries():
    s = json.load(open(os.path.join(GENLIB, 'screen_forks.json')))
    out = {}
    for e in s:
        ent = e['entry'][list(e['entry'].keys())[0]]
        fam = list(e['entry'].keys())[0]
        out[e['fork']] = dict(family=fam, kind='generated', entry=ent, posture=e['posture'])
    t = json.load(open(os.path.join(GEN, 'out', 'top_entries.json')))
    b = t['back_door'][0]
    out['bd1-hc'] = dict(family='back_door_finisher', kind='generated', entry=b, posture=b.get('posture', 'n/a'))
    return out


def observed_walk_in(run_dir):
    _, tr = load(os.path.join(F.RUNS, run_dir))
    ph = set(str(p) for p in np.unique(tr['phase']))
    return dict(reached_reach='reach' in ph, phases=sorted(ph)[:20])


def run_entry_key(run_name):
    m = re.match(r'stock-genlib-([a-z0-9-]+?)-s(\d+)lane-(\d+)', run_name)
    tag = m.group(1)
    return tag, int(m.group(2)), int(m.group(3))


def cmd_calib(model):
    der = F.derived_offsets(model)
    print(json.dumps(dict(derived=dict(bx=der['bx'], dx=der['dx'], dy=der['dy'], bz=der['bz'], yaw=der['yaw'],
                                       spread_dy=der['spread_dy']), rows=der['rows']), indent=1, default=float))
    shipped = dict(family='lh_upper_b_pillar')
    res = {}
    for n, run in F.CONTROL_RUNS.items():
        fam = [k for k, v in F.FAMILY_CELLS.items() if n in v][0]
        r = F.evaluate_cell(model, None, 'shipped_block', n, der)
        r['family'] = fam
        res[n] = r
        print('ctrl cell', n, fam, r['walk_frac'], r['verdict'], r['walk_limiting'][:1], flush=True)
    return dict(derived=der, control_cells=res)


def cmd_tau(model):
    """Walk-in tolerance from executed ha and bd1 runs only (recorded pose): TAU = max x-facing depth + 0.5 mm."""
    depths = []
    rows = []
    for rd in sorted(os.path.basename(p) for p in glob.glob(os.path.join(F.RUNS, 'stock-genlib-*lane-[0-9]*'))):
        if not os.path.isdir(os.path.join(F.RUNS, rd)):
            continue
        tag, n, seed = run_entry_key(rd)
        if not (tag == 'ha' or tag == 'bd1-hc'):
            continue
        if not observed_walk_in(rd)['reached_reach']:
            continue
        _, tr = load(os.path.join(F.RUNS, rd))
        idx = np.where(tr['phase'] == 'enter')[0]
        part = str(tr['active_part'][idx[0]])
        if tag == 'ha':
            kind, entry = 'shipped_block', None
            if n not in [c for v in F.FAMILY_CELLS.values() for c in v]:
                continue
        else:
            kind, entry = 'generated', screen_entries()['bd1-hc']['entry']
            if n not in F.FAMILY_CELLS['back_door_finisher']:
                continue
        r = F.run_path(model, tr['qpos'][idx[0]].copy(), part, entry, kind, None)
        depths.append(-r['xdepth_mm'])
        rows.append(dict(run=rd, tag=tag, cell=n, xdepth_mm=r['xdepth_mm'], xwhy=r['xwhy']))
    tau = max(0.5, max(depths) + 0.5)
    return dict(tau_mm=tau, n_runs=len(depths), max_xdepth_mm=-max(depths), rows=rows)


def cmd_runs(model, tags=None):
    """Per run: the entry's check at the run's own recorded part pose and dock (no perturbation), vs observed walk-in."""
    entries = screen_entries()
    rows = []
    run_dirs = sorted(os.path.basename(p) for p in glob.glob(os.path.join(F.RUNS, 'stock-genlib-*lane-[0-9]*')))
    for rd in run_dirs:
        if not os.path.isdir(os.path.join(F.RUNS, rd)) or not os.path.exists(os.path.join(F.RUNS, rd, 'trajectory.npz')):
            continue
        tag, n, seed = run_entry_key(rd)
        if tags and tag not in tags:
            continue
        if tag == 'ha':
            kind, entry, family = 'shipped_block', None, None
            family = [k for k, v in F.FAMILY_CELLS.items() if n in v]
            if not family:
                continue
        elif tag in entries:
            kind, entry, family = 'generated', entries[tag]['entry'], entries[tag]['family']
            if n not in F.FAMILY_CELLS.get(family, []):
                continue
        else:
            continue
        _, tr = load(os.path.join(F.RUNS, rd))
        idx = np.where(tr['phase'] == 'enter')[0]
        if len(idx) == 0:
            continue
        part = str(tr['active_part'][idx[0]])
        q0 = tr['qpos'][idx[0]].copy()
        t0 = time.time()
        r = F.run_path(model, q0, part, entry, kind, None)
        rows.append(dict(run=rd, tag=tag, cell=n, part=part, predicted_ok=r['walk_ok'], full_ok=r['ok'], why=r['why'],
                         xdepth_mm=round(r['xdepth_mm'], 2), walk_depth_mm=r['walk_depth_mm'],
                         walk_nx=None if r['walk_nx'] is None else round(r['walk_nx'], 2), xwhy=r['xwhy'],
                         late_ok=r['late_ok'], late_why=r['late_why'], ik_max_mm=r['ik_max_mm'],
                         observed_reached_reach=observed_walk_in(rd)['reached_reach'], s=round(time.time() - t0, 1)))
        print(json.dumps(rows[-1]), flush=True)
    return rows


if __name__ == '__main__':
    mode = sys.argv[1] if len(sys.argv) > 1 else 'calib'
    model = F.Model()
    if mode == 'tau':
        out = cmd_tau(model)
        print(json.dumps({k: v for k, v in out.items() if k != 'rows'}, default=float))
        os.makedirs(OUT, exist_ok=True)
        json.dump(out, open(os.path.join(OUT, 'feasibility_tau.json'), 'w'), indent=1, default=float)
        raise SystemExit(0)
    if mode == 'calib':
        out = cmd_calib(model)
        os.makedirs(OUT, exist_ok=True)
        json.dump(out, open(os.path.join(OUT, 'feasibility_calib.json'), 'w'), indent=1, default=float)
    elif mode == 'runs':
        rows = cmd_runs(model)
        os.makedirs(OUT, exist_ok=True)
        json.dump(rows, open(os.path.join(OUT, 'feasibility_runs.json'), 'w'), indent=1, default=float)
    else:
        raise SystemExit('mode calib|runs|cells (cells added after validation)')
